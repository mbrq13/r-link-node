"""Restricted robot-language validation, preflight, and cancellable execution."""

from __future__ import annotations

import ast
import asyncio
import hashlib
import time
import uuid
from collections.abc import Awaitable, Callable
from dataclasses import dataclass

import numpy as np

from r_link.config import AppConfig
from r_link.cube.calibration import CalibrationProfile
from r_link.cube.gateway import GatewayConfig, SafetyGateway
from r_link.cube.models import CubeRobotState
from r_link.cube.robots import SimRobot
from r_link.cube.session import SessionManager


class ProgramValidationError(ValueError):
    def __init__(self, message: str, line: int | None = None) -> None:
        self.line = line
        super().__init__(message)


@dataclass(frozen=True)
class ProgramCommand:
    operation: str
    arguments: tuple[float | int, ...]
    line: int


@dataclass(frozen=True)
class ValidatedProgram:
    source: str
    commands: tuple[ProgramCommand, ...]
    estimated_runtime_s: float
    digest: str

    def as_dict(self) -> dict[str, object]:
        return {
            "valid": True,
            "commands": len(self.commands),
            "estimated_runtime_s": self.estimated_runtime_s,
            "digest": self.digest,
        }


def _number(node: ast.AST, line: int) -> float:
    if (
        not isinstance(node, ast.Constant)
        or isinstance(node.value, bool)
        or not isinstance(node.value, (int, float))
    ):
        raise ProgramValidationError("arguments must be numeric literals", line)
    return float(node.value)


class RestrictedProgramValidator:
    """Parse a tiny declarative language without evaluating arbitrary Python."""

    def __init__(
        self,
        calibration: CalibrationProfile,
        gateway_config: GatewayConfig,
        *,
        home_joint_positions_deg: tuple[float, ...] | None = None,
        max_commands: int = 100,
        max_runtime_s: float = 60.0,
    ) -> None:
        self.calibration = calibration
        self.gateway_config = gateway_config
        self.home_joint_positions_deg = home_joint_positions_deg
        self.max_commands = max_commands
        self.max_runtime_s = max_runtime_s

    def validate(
        self, source: str, current_state: CubeRobotState | None = None
    ) -> ValidatedProgram:
        try:
            module = ast.parse(source, mode="exec")
        except SyntaxError as exc:
            raise ProgramValidationError(exc.msg, exc.lineno) from exc
        commands: list[ProgramCommand] = []
        expected = None if current_state is None else current_state.joint_positions_deg.copy()
        total_sleep = 0.0
        for statement in module.body:
            if not isinstance(statement, ast.Expr) or not isinstance(statement.value, ast.Call):
                raise ProgramValidationError(
                    "only standalone robot commands and sleep(seconds) are allowed",
                    getattr(statement, "lineno", None),
                )
            call = statement.value
            line = statement.lineno
            command = self._call_to_command(call, line)
            if command.operation == "move_joint":
                joint, target = int(command.arguments[0]), float(command.arguments[1])
                try:
                    profile = self.calibration.joint(joint)
                except KeyError as exc:
                    raise ProgramValidationError(str(exc), line) from exc
                if not profile.safe_min_deg <= target <= profile.safe_max_deg:
                    raise ProgramValidationError(
                        f"joint {joint} target {target:g}° exceeds safe range "
                        f"[{profile.safe_min_deg:g}, {profile.safe_max_deg:g}]°",
                        line,
                    )
                if expected is not None:
                    delta = target - expected[joint - 1]
                    if abs(delta) > self.gateway_config.max_command_delta_deg:
                        raise ProgramValidationError(
                            f"joint {joint} delta {delta:+.2f}° exceeds "
                            f"{self.gateway_config.max_command_delta_deg:g}°",
                            line,
                        )
                    expected[joint - 1] = target
            elif command.operation == "home" and self.home_joint_positions_deg is not None:
                expected = np.asarray(self.home_joint_positions_deg, dtype=float).copy()
            elif command.operation == "sleep":
                total_sleep += float(command.arguments[0])
            commands.append(command)
            if len(commands) > self.max_commands:
                raise ProgramValidationError(f"program exceeds {self.max_commands} commands", line)
        estimated = total_sleep + 0.1 * sum(command.operation != "sleep" for command in commands)
        if estimated > self.max_runtime_s:
            raise ProgramValidationError(
                f"estimated runtime {estimated:.1f}s exceeds {self.max_runtime_s:g}s"
            )
        return ValidatedProgram(
            source=source,
            commands=tuple(commands),
            estimated_runtime_s=estimated,
            digest=hashlib.sha256(source.encode("utf-8")).hexdigest(),
        )

    def _call_to_command(self, call: ast.Call, line: int) -> ProgramCommand:
        if call.keywords:
            raise ProgramValidationError("keyword arguments are not allowed", line)
        if isinstance(call.func, ast.Name) and call.func.id == "sleep":
            if len(call.args) != 1:
                raise ProgramValidationError("sleep(seconds) requires one argument", line)
            duration = _number(call.args[0], line)
            if not 0 <= duration <= 10:
                raise ProgramValidationError("sleep must be between 0 and 10 seconds", line)
            return ProgramCommand("sleep", (duration,), line)
        if not (
            isinstance(call.func, ast.Attribute)
            and isinstance(call.func.value, ast.Name)
            and call.func.value.id == "robot"
        ):
            raise ProgramValidationError("only robot.<allowed_operation>(...) is allowed", line)
        operation = call.func.attr
        no_argument_operations = {"home", "open_gripper", "close_gripper"}
        if operation in no_argument_operations:
            if call.args:
                raise ProgramValidationError(f"robot.{operation}() takes no arguments", line)
            return ProgramCommand(operation, (), line)
        if operation == "move_joint":
            if len(call.args) != 2:
                raise ProgramValidationError(
                    "robot.move_joint(joint, value) requires two arguments", line
                )
            joint_value = _number(call.args[0], line)
            if not joint_value.is_integer():
                raise ProgramValidationError("joint must be an integer literal", line)
            return ProgramCommand(
                "move_joint", (int(joint_value), _number(call.args[1], line)), line
            )
        raise ProgramValidationError(f"robot.{operation} is forbidden", line)


RunEventCallback = Callable[[dict[str, object]], Awaitable[None] | None]


class SafeCodeRunner:
    """Execute validated commands exclusively through SafetyGateway."""

    def __init__(
        self, gateway: SafetyGateway, event_callback: RunEventCallback | None = None
    ) -> None:
        self.gateway = gateway
        self.event_callback = event_callback
        self._cancelled = False

    def cancel(self) -> None:
        self._cancelled = True

    async def _emit(self, event_type: str, **fields: object) -> None:
        if self.event_callback is None:
            return
        value = {"type": event_type, **fields}
        result = self.event_callback(value)
        if result is not None:
            await result

    async def run(self, program: ValidatedProgram, session_id: str, token: str) -> CubeRobotState:
        await self._emit("run_started", commands=len(program.commands))
        try:
            for command in program.commands:
                if self._cancelled:
                    raise asyncio.CancelledError
                await self._emit("command_started", line=command.line, operation=command.operation)
                if command.operation == "move_joint":
                    state = self.gateway.move_joint(
                        session_id,
                        token,
                        int(command.arguments[0]),
                        float(command.arguments[1]),
                        source="code",
                    )
                elif command.operation == "home":
                    state = self.gateway.home(session_id, token)
                elif command.operation == "open_gripper":
                    state = self.gateway.open_gripper(session_id, token)
                elif command.operation == "close_gripper":
                    state = self.gateway.close_gripper(session_id, token)
                elif command.operation == "sleep":
                    await self._sleep_interruptibly(float(command.arguments[0]))
                    state = self.gateway.state()
                else:  # defensive: a validator bug must not become motion
                    raise RuntimeError(f"unsupported validated command {command.operation}")
                await self._emit("command_completed", line=command.line, state=state.as_dict())
            await self._emit("run_completed", state=self.gateway.state().as_dict())
            return self.gateway.state()
        except asyncio.CancelledError:
            await self._emit("run_cancelled")
            raise
        except Exception as exc:  # command errors are reported before propagating to the caller
            await self._emit("run_failed", error=str(exc))
            raise

    async def _sleep_interruptibly(self, seconds: float) -> None:
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if self._cancelled:
                raise asyncio.CancelledError
            await asyncio.sleep(min(0.05, deadline - time.monotonic()))


@dataclass(frozen=True)
class PreflightResult:
    preflight_id: str
    program_digest: str
    final_state: dict[str, object]
    events: tuple[dict[str, object], ...]


async def preflight_in_sim(
    program: ValidatedProgram,
    *,
    app_config: AppConfig,
    calibration: CalibrationProfile,
    gateway_config: GatewayConfig,
) -> PreflightResult:
    """Run an isolated copy of the exact command policy against SimRobot."""

    robot = SimRobot(app_config)
    robot.connect()
    sessions = SessionManager()
    session = sessions.start()
    gateway = SafetyGateway(robot, calibration, sessions, lambda: True, gateway_config)
    events: list[dict[str, object]] = []

    async def collect(event: dict[str, object]) -> None:
        events.append(event)

    try:
        runner = SafeCodeRunner(gateway, collect)
        state = await runner.run(program, session.session_id, session.token)
        return PreflightResult(
            preflight_id=uuid.uuid4().hex,
            program_digest=program.digest,
            final_state=state.as_dict(),
            events=tuple(events),
        )
    finally:
        robot.disconnect()

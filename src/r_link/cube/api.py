"""FastAPI control plane for Cube #001.

Routes translate HTTP/WebSocket messages into intents. They never own a serial
port; all motion travels through ``SafetyGateway``.
"""

from __future__ import annotations

import argparse
import asyncio
import contextlib
import logging
from collections.abc import AsyncIterator
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse
from pydantic import BaseModel, Field

from r_link.config import AppConfig, load_config
from r_link.cube.calibration import CalibrationProfile
from r_link.cube.camera import CameraService
from r_link.cube.code import (
    PreflightResult,
    ProgramValidationError,
    RestrictedProgramValidator,
    SafeCodeRunner,
    preflight_in_sim,
)
from r_link.cube.gateway import GatewayConfig, SafetyGateway, SafetyViolation
from r_link.cube.robots import MockRobot, RobotInterface, SimRobot, SOARMRobot
from r_link.cube.session import SessionError, SessionManager
from r_link.cube.settings import CubeSettings
from r_link.cube.teleop import CartesianWebTeleop, TeleopController
from r_link.cube.watchdog import Watchdog

log = logging.getLogger("r_link.cube")
PACKAGE_ROOT = Path(__file__).resolve().parents[3]
VISUAL_HOME_STEP_INTERVAL_S = 0.20
# The physically aligned visual reference is repeatable within a few degrees
# under the arm's static load. Requiring encoder-perfect convergence causes a
# harmless home pose to be commanded forever, especially at elbow_flex.
VISUAL_HOME_TOLERANCE_DEG = 3.0
VISUAL_HOME_TIMEOUT_S = 45.0


class AuthBody(BaseModel):
    session_id: str
    token: str


class CodeBody(AuthBody):
    source: str = Field(min_length=1, max_length=20_000)


class RunCodeBody(CodeBody):
    preflight_id: str | None = None
    run_on_real: bool = False


@dataclass
class StoredPreflight:
    session_id: str
    digest: str
    result: PreflightResult


@dataclass
class CubeRuntime:
    settings: CubeSettings
    app_config: AppConfig
    robot: RobotInterface
    calibration: CalibrationProfile | None
    sessions: SessionManager = field(default_factory=SessionManager)
    readiness_reason: str | None = None
    gateway: SafetyGateway | None = None
    watchdog: Watchdog | None = None
    camera: CameraService | None = None
    teleop: TeleopController | None = None
    cartesian_teleop: CartesianWebTeleop | None = None
    active_runner: SafeCodeRunner | None = None
    active_task: asyncio.Task[None] | None = None
    recovery_task: asyncio.Task[None] | None = None
    preflights: dict[str, StoredPreflight] = field(default_factory=dict)
    sockets: dict[str, set[WebSocket]] = field(default_factory=dict)

    @property
    def ready(self) -> bool:
        return (
            self.readiness_reason is None
            and (
                self.calibration is not None
                or (
                    self.settings.robot_backend == "soarm"
                    and self.settings.cartesian_teleop_enabled
                )
            )
            and self.gateway is not None
            and self.watchdog is not None
            and self.robot.is_connected()
        )

    def node_status(self) -> dict[str, object]:
        state = None
        if self.robot.is_connected():
            with contextlib.suppress(Exception):
                state = self.robot.get_state().as_dict()
        return {
            "node_id": self.settings.node_id,
            "node_name": self.settings.node_name,
            "status": "AVAILABLE"
            if self.ready and self.sessions.state.value == "AVAILABLE"
            else (self.sessions.state.value if self.ready else "NOT_READY"),
            "reason": self.readiness_reason,
            "robot_backend": self.settings.robot_backend,
            "sim_viewer": self.robot.viewer_active if isinstance(self.robot, SimRobot) else False,
            "product": {
                "robot_id": self.settings.node_id,
                "robot_name": "SO-ARM",
                "location": self.settings.robot_location,
                "hourly_rate": self.settings.hourly_rate,
                "currency": self.settings.currency,
                "request_demo_url": self.settings.request_demo_url,
                "capabilities": [
                    "Teleoperate",
                    "Run restricted code",
                    "Simulation preflight",
                    "Live camera",
                    "Safety gateway",
                ],
            },
            "robot_connected": self.robot.is_connected(),
            "cartesian_teleop": {
                "enabled": self.cartesian_teleop is not None,
                "step_m": None
                if self.cartesian_teleop is None
                else self.cartesian_teleop.step_m,
            },
            "calibration_loaded": self.calibration is not None,
            "calibration_profile": None
            if self.calibration is None
            else self.calibration.profile_id,
            "direct_joint_and_code_enabled": self.calibration is not None,
            "watchdog": {
                "active": self.watchdog is not None,
                "healthy": self.watchdog is not None and self.watchdog.healthy,
                "timeout_ms": self.settings.watchdog_timeout_s * 1000,
                "return_visual_home": self.settings.watchdog_return_visual_home,
            },
            "camera": (self.camera or CameraService(False, None)).as_dict(),
            "robot_state": state,
        }

    async def publish(self, session_id: str, event: dict[str, object]) -> None:
        stale: list[WebSocket] = []
        for socket in self.sockets.get(session_id, set()).copy():
            try:
                await socket.send_json(event)
            except RuntimeError:
                stale.append(socket)
        for socket in stale:
            self.sockets.get(session_id, set()).discard(socket)

    def _watchdog_timeout(self, session_id: str) -> None:
        log.warning("WATCHDOG TIMEOUT session=%s", session_id)
        if self.active_runner is not None:
            self.active_runner.cancel()
        if self.active_task is not None:
            self.active_task.cancel()
        can_park = (
            self.settings.watchdog_return_visual_home
            and self.gateway is not None
            and self.cartesian_teleop is not None
            and self.robot.is_connected()
            and (self.active_task is None or self.active_task.done())
        )
        if can_park:
            self.recovery_task = asyncio.get_running_loop().create_task(
                self._return_visual_home_after_watchdog(session_id)
            )
            return
        if self.gateway is not None:
            with contextlib.suppress(Exception):
                self.gateway.emergency_stop("watchdog timeout")

    async def _return_visual_home_after_watchdog(self, session_id: str) -> None:
        """Locally park after browser loss, then apply the normal torque-off stop."""

        assert self.gateway is not None
        assert self.cartesian_teleop is not None
        gateway = self.gateway
        target_rad = self.app_config.robot.visual_home_q_rad.copy()
        target_deg = np.rad2deg(target_rad)
        try:
            initial = gateway.state()
            contacts = self.cartesian_teleop.ik.path_contacts(
                np.deg2rad(initial.joint_positions_deg), target_rad
            )
            if contacts:
                raise SafetyViolation(f"watchdog home path contacts model bodies: {sorted(contacts)!r}")
            deadline = asyncio.get_running_loop().time() + VISUAL_HOME_TIMEOUT_S
            log.warning("WATCHDOG VISUAL HOME START session=%s", session_id)
            while True:
                state = gateway.state()
                remaining = target_deg - state.joint_positions_deg
                maximum_remaining = float(np.max(np.abs(remaining)))
                if maximum_remaining <= VISUAL_HOME_TOLERANCE_DEG:
                    log.warning(
                        "WATCHDOG VISUAL HOME COMPLETE session=%s remaining_deg=%.2f",
                        session_id,
                        maximum_remaining,
                    )
                    return
                if asyncio.get_running_loop().time() >= deadline:
                    raise SafetyViolation("watchdog visual home timed out")
                gateway.system_move_joint_targets(target_deg, source="watchdog-visual-home")
                await asyncio.sleep(VISUAL_HOME_STEP_INTERVAL_S)
        except (ConnectionError, RuntimeError, SafetyViolation, ValueError) as exc:
            log.warning("WATCHDOG VISUAL HOME FAILED session=%s error=%s", session_id, exc)
        finally:
            # The normal stop is deliberately retained. The only difference is
            # that a healthy local servo bus gets a bounded opportunity to park
            # before torque is released.
            with contextlib.suppress(Exception):
                gateway.emergency_stop("watchdog timeout after visual home")
            if self.recovery_task is asyncio.current_task():
                self.recovery_task = None

    async def start(self) -> None:
        try:
            if self.settings.robot_backend == "soarm" and self.settings.soarm_config_path is None:
                raise RuntimeError("SOARM_CONFIG_PATH is required for ROBOT_BACKEND=soarm")
            cartesian_only_physical = (
                self.settings.robot_backend == "soarm"
                and self.settings.cartesian_teleop_enabled
                and self.calibration is None
            )
            if self.calibration is None and not cartesian_only_physical:
                raise RuntimeError("a valid calibration profile is required")
            log.info("ROBOT BACKEND %s", self.settings.robot_backend.upper())
            self.robot.connect()
            if self.settings.sim_viewer_enabled and isinstance(self.robot, SimRobot):
                self.robot.launch_viewer()
                log.info("SIM VIEWER ACTIVE")
            if self.calibration is not None:
                log.info("CALIBRATION LOADED profile=%s", self.calibration.profile_id)
            else:
                log.warning(
                    "PHYSICAL CARTESIAN-WEB-ONLY MODE: direct joints and code are disabled; "
                    "URDF IK, workspace, and driver horizon remain active"
                )
            self.watchdog = Watchdog(self.settings.watchdog_timeout_s, self._watchdog_timeout)
            log.info("WATCHDOG ACTIVE timeout_ms=%s", self.settings.watchdog_timeout_s * 1000)
            self.gateway = SafetyGateway(
                self.robot,
                self.calibration,
                self.sessions,
                lambda: self.watchdog is not None and self.watchdog.healthy,
                GatewayConfig(
                    teleop_step_deg=self.settings.teleop_step_deg,
                    max_command_delta_deg=self.settings.max_command_delta_deg,
                ),
            )
            self.teleop = TeleopController(self.gateway)
            if self.settings.cartesian_teleop_enabled:
                self.cartesian_teleop = CartesianWebTeleop(
                    self.gateway,
                    self.app_config,
                    step_m=self.settings.cartesian_step_m,
                )
                log.info("CARTESIAN WEB TELEOP ENABLED step_mm=%.1f", self.settings.cartesian_step_m * 1000)
            self.camera = CameraService(self.settings.camera_enabled, self.settings.camera_url)
            self.camera.start()
            log.info("CAMERA %s", self.camera.status)
            self.readiness_reason = None
            log.info(
                "NODE READY backend=%s calibration=%s",
                self.settings.robot_backend,
                None if self.calibration is None else self.calibration.profile_id,
            )
        except Exception as exc:
            self.readiness_reason = f"{type(exc).__name__}: {exc}"
            log.exception("NODE NOT READY: %s", self.readiness_reason)

    async def close(self) -> None:
        if self.recovery_task is not None and not self.recovery_task.done():
            self.recovery_task.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await self.recovery_task
        await self.cancel_code()
        with contextlib.suppress(Exception):
            if self.gateway is not None and self.robot.is_connected():
                self.gateway.system_stop("node shutdown")
        self.robot.disconnect()

    async def cancel_code(self) -> None:
        if self.active_runner is not None:
            self.active_runner.cancel()
        if self.active_task is not None and not self.active_task.done():
            self.active_task.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await self.active_task
        self.active_task = None
        self.active_runner = None

    async def start_visual_home(self, session_id: str, token: str) -> dict[str, object]:
        """Return to the measured visual reference through bounded joint goals."""

        if self.gateway is None or self.cartesian_teleop is None:
            raise SafetyViolation("visual home is available only with Cartesian web teleop")
        self.sessions.authenticate(session_id, token)
        if self.active_task is not None and not self.active_task.done():
            raise SafetyViolation("another robot motion is already active; use STOP before starting home")

        target_rad = self.app_config.robot.visual_home_q_rad.copy()
        target_deg = np.rad2deg(target_rad)
        state = self.gateway.state()
        current_rad = np.deg2rad(state.joint_positions_deg)
        ik = self.cartesian_teleop.ik
        if np.any(target_rad < ik.lower) or np.any(target_rad > ik.upper):
            raise SafetyViolation("visual home is outside the URDF joint limits")
        contacts = ik.path_contacts(current_rad, target_rad)
        if contacts:
            raise SafetyViolation(f"visual home path contacts model bodies: {sorted(contacts)!r}")

        # Future Cartesian steps must initialize from the final measured home pose.
        self.cartesian_teleop.release_session(session_id)

        async def execute() -> None:
            try:
                deadline = asyncio.get_running_loop().time() + VISUAL_HOME_TIMEOUT_S
                while True:
                    current = self.gateway.state()
                    remaining = target_deg - current.joint_positions_deg
                    maximum_remaining = float(np.max(np.abs(remaining)))
                    if maximum_remaining <= VISUAL_HOME_TOLERANCE_DEG:
                        await self.publish(
                            session_id,
                            {
                                "type": "visual_home_complete",
                                "state": current.as_dict(),
                                "remaining_deg": maximum_remaining,
                            },
                        )
                        log.info("VISUAL HOME COMPLETE session=%s", session_id)
                        return
                    if asyncio.get_running_loop().time() >= deadline:
                        raise SafetyViolation("visual home timed out; motion stopped")
                    next_state = self.gateway.move_joint_targets(
                        session_id, token, target_deg, source="visual-home"
                    )
                    await self.publish(
                        session_id,
                        {
                            "type": "visual_home_progress",
                            "state": next_state.as_dict(),
                            "remaining_deg": maximum_remaining,
                        },
                    )
                    await asyncio.sleep(VISUAL_HOME_STEP_INTERVAL_S)
            except asyncio.CancelledError:
                with contextlib.suppress(Exception):
                    self.gateway.stop_session_motion(session_id, token)
                with contextlib.suppress(Exception):
                    await self.publish(session_id, {"type": "visual_home_cancelled"})
                raise
            except (ConnectionError, RuntimeError, SafetyViolation, SessionError, ValueError) as exc:
                log.warning("VISUAL HOME FAILED session=%s error=%s", session_id, exc)
                with contextlib.suppress(Exception):
                    self.gateway.stop_session_motion(session_id, token)
                with contextlib.suppress(Exception):
                    await self.publish(session_id, {"type": "visual_home_error", "error": str(exc)})
            finally:
                if self.active_task is asyncio.current_task():
                    self.active_task = None

        self.active_task = asyncio.create_task(execute())
        log.info("VISUAL HOME STARTED session=%s target_deg=%s", session_id, np.round(target_deg, 3))
        return {
            "type": "visual_home_started",
            "target_deg": [float(value) for value in target_deg],
            "state": state.as_dict(),
        }


def _make_runtime(settings: CubeSettings) -> CubeRuntime:
    app_config = load_config(settings.teleop_config_path)
    calibration: CalibrationProfile | None
    if settings.robot_backend in {"sim", "mock"}:
        calibration = CalibrationProfile.for_sim(app_config)
    elif settings.robot_profile_path is None:
        calibration = None
    else:
        calibration = CalibrationProfile.load(settings.robot_profile_path)
    if settings.robot_backend == "sim":
        robot: RobotInterface = SimRobot(app_config)
    elif settings.robot_backend == "mock":
        robot = MockRobot(app_config.robot.arm_joints)
    else:
        robot = SOARMRobot(app_config, settings.soarm_config_path)
    return CubeRuntime(settings, app_config, robot, calibration)


def _http_error(exc: Exception) -> HTTPException:
    if isinstance(exc, (SessionError, SafetyViolation)):
        return HTTPException(status_code=403, detail=str(exc))
    if isinstance(exc, ProgramValidationError):
        return HTTPException(status_code=422, detail={"error": str(exc), "line": exc.line})
    return HTTPException(status_code=400, detail=str(exc))


def create_app(settings: CubeSettings | None = None) -> FastAPI:
    runtime = _make_runtime(settings or CubeSettings.from_env())

    @contextlib.asynccontextmanager
    async def lifespan(_: FastAPI) -> AsyncIterator[None]:
        log.info("NODE STARTING id=%s", runtime.settings.node_id)
        await runtime.start()
        watchdog_task = asyncio.create_task(_watchdog_loop(runtime))
        try:
            yield
        finally:
            watchdog_task.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await watchdog_task
            await runtime.close()

    app = FastAPI(title="R//LINK Cube #001", version="0.1.0", lifespan=lifespan)
    app.state.runtime = runtime
    app.add_middleware(
        CORSMiddleware,
        allow_origins=list(runtime.settings.allowed_origins),
        allow_credentials=True,
        allow_methods=["GET", "POST"],
        allow_headers=["Content-Type"],
    )

    @app.get("/health")
    async def health() -> dict[str, object]:
        return {"ok": runtime.ready, **runtime.node_status()}

    @app.get("/api/node/status")
    async def node_status() -> dict[str, object]:
        return runtime.node_status()

    @app.get("/api/robot")
    async def robot_status() -> dict[str, object]:
        if not runtime.robot.is_connected():
            raise HTTPException(status_code=503, detail="robot is disconnected")
        return runtime.robot.get_state().as_dict()

    @app.get("/docs/cube")
    async def cube_documentation() -> FileResponse:
        return FileResponse(PACKAGE_ROOT / "docs" / "CUBE_001.md", media_type="text/markdown")

    @app.post("/api/session/start")
    async def start_session() -> dict[str, object]:
        if not runtime.ready or runtime.gateway is None or runtime.watchdog is None:
            raise HTTPException(
                status_code=503, detail=runtime.readiness_reason or "node is not ready"
            )
        try:
            runtime.gateway.rearm_for_new_session()
            session = runtime.sessions.start()
            runtime.watchdog.begin(session.session_id)
            log.info("SESSION STARTED session=%s", session.session_id)
            return {
                "session_id": session.session_id,
                "token": session.token,
                "heartbeat_interval_ms": runtime.settings.heartbeat_interval_s * 1000,
            }
        except Exception as exc:
            raise _http_error(exc) from exc

    @app.post("/api/session/end")
    async def end_session(body: AuthBody) -> dict[str, object]:
        try:
            runtime.sessions.authenticate(body.session_id, body.token)
            await runtime.cancel_code()
            if runtime.teleop is not None:
                runtime.teleop.release_session(body.session_id, body.token)
            if runtime.cartesian_teleop is not None:
                runtime.cartesian_teleop.release_session(body.session_id)
            if runtime.gateway is not None and runtime.robot.is_connected():
                runtime.gateway.stop_session_motion(body.session_id, body.token)
            runtime.sessions.end(body.session_id, body.token)
            if runtime.watchdog is not None:
                runtime.watchdog.clear()
            log.info("SESSION ENDED session=%s", body.session_id)
            return {"ok": True}
        except Exception as exc:
            raise _http_error(exc) from exc

    @app.post("/api/robot/stop")
    async def stop_robot(body: AuthBody) -> dict[str, object]:
        try:
            runtime.sessions.authenticate(body.session_id, body.token)
            await runtime.cancel_code()
            if runtime.gateway is None:
                raise RuntimeError("gateway unavailable")
            state = runtime.gateway.emergency_stop("operator stop")
            await runtime.publish(body.session_id, {"type": "stop", "state": state.as_dict()})
            log.warning("STOP REQUESTED session=%s", body.session_id)
            return {"ok": True, "state": state.as_dict()}
        except Exception as exc:
            raise _http_error(exc) from exc

    @app.post("/api/code/validate")
    async def validate_code(body: CodeBody) -> dict[str, object]:
        try:
            _require_gateway(runtime, body.session_id, body.token)
            validator = _validator(runtime)
            return validator.validate(body.source, runtime.robot.get_state()).as_dict()
        except Exception as exc:
            raise _http_error(exc) from exc

    @app.post("/api/code/run")
    async def run_code(body: RunCodeBody) -> dict[str, object]:
        try:
            gateway = _require_gateway(runtime, body.session_id, body.token)
            program = _validator(runtime).validate(body.source, runtime.robot.get_state())
            if not body.run_on_real:
                result = await preflight_in_sim(
                    program,
                    app_config=runtime.app_config,
                    calibration=runtime.calibration,
                    gateway_config=gateway.config,
                )
                runtime.preflights[result.preflight_id] = StoredPreflight(
                    body.session_id, result.program_digest, result
                )
                log.info("CODE PREFLIGHT PASSED session=%s", body.session_id)
                if runtime.active_task is not None and not runtime.active_task.done():
                    raise SafetyViolation("another code run is already active")

                async def publish(event: dict[str, object]) -> None:
                    await runtime.publish(body.session_id, event)

                runner = SafeCodeRunner(gateway, publish)
                runtime.active_runner = runner

                async def execute_simulation() -> None:
                    try:
                        log.info("SIMULATION EXECUTION STARTED session=%s", body.session_id)
                        await runner.run(program, body.session_id, body.token)
                    finally:
                        runtime.active_runner = None

                runtime.active_task = asyncio.create_task(execute_simulation())
                return {
                    "preflight_passed": True,
                    "preflight_id": result.preflight_id,
                    "final_state": result.final_state,
                    "events": result.events,
                    "run_started": True,
                    "mode": "simulation",
                }
            if runtime.settings.robot_backend != "soarm":
                raise SafetyViolation("RUN ON REAL ROBOT requires ROBOT_BACKEND=soarm")
            if body.preflight_id is None:
                raise SafetyViolation("real execution requires a successful preflight_id")
            stored = runtime.preflights.get(body.preflight_id)
            if (
                stored is None
                or stored.session_id != body.session_id
                or stored.digest != program.digest
            ):
                raise SafetyViolation(
                    "preflight is missing, expired, or does not match this program"
                )
            if runtime.active_task is not None and not runtime.active_task.done():
                raise SafetyViolation("another code run is already active")

            async def publish(event: dict[str, object]) -> None:
                await runtime.publish(body.session_id, event)

            runner = SafeCodeRunner(gateway, publish)
            runtime.active_runner = runner

            async def execute() -> None:
                try:
                    log.info("REAL EXECUTION STARTED session=%s", body.session_id)
                    await runner.run(program, body.session_id, body.token)
                finally:
                    runtime.active_runner = None

            runtime.active_task = asyncio.create_task(execute())
            return {"run_started": True, "mode": "real"}
        except Exception as exc:
            raise _http_error(exc) from exc

    @app.post("/api/code/cancel")
    async def cancel_code(body: AuthBody) -> dict[str, object]:
        try:
            _require_gateway(runtime, body.session_id, body.token)
            await runtime.cancel_code()
            if runtime.gateway is not None and runtime.robot.is_connected():
                runtime.gateway.stop_session_motion(body.session_id, body.token)
            await runtime.publish(body.session_id, {"type": "run_cancelled"})
            return {"ok": True}
        except Exception as exc:
            raise _http_error(exc) from exc

    @app.websocket("/ws/session/{session_id}")
    async def session_websocket(websocket: WebSocket, session_id: str, token: str) -> None:
        origin = websocket.headers.get("origin")
        if origin not in runtime.settings.allowed_origins:
            log.warning("WS REJECT reason=invalid_origin session=%s origin=%r", session_id, origin)
            await websocket.close(code=4403)
            return
        reason = runtime.sessions.authentication_failure_reason(session_id, token)
        if reason is not None:
            log.warning("WS REJECT reason=%s session=%s origin=%r", reason, session_id, origin)
            await websocket.close(code=4403)
            return
        await websocket.accept()
        runtime.sockets.setdefault(session_id, set()).add(websocket)
        # The authenticated socket itself proves the operator is present.  On
        # a remote tunnel, the REST start -> WSS upgrade can consume most of a
        # short watchdog window before the browser's first periodic heartbeat.
        # Refresh here without weakening the timeout after a disconnect.
        if runtime.watchdog is not None:
            runtime.watchdog.heartbeat(session_id)
        await websocket.send_json({"type": "connected", "node": runtime.node_status()})
        try:
            while True:
                message = await websocket.receive_json()
                response = await _handle_ws_message(runtime, session_id, token, message)
                await websocket.send_json(response)
        except WebSocketDisconnect:
            # Browser navigation replaces a WebSocket before it opens the new
            # one. Cartesian and joint messages in this API are finite (there
            # is no latched velocity), so an immediate torque drop here makes
            # a normal refresh indistinguishable from an unsafe disappearance.
            # Keep the single-owner session alive for the watchdog window; a
            # reconnect with the same in-memory token refreshes its heartbeat.
            # If it does not reconnect, the independent watchdog performs the
            # emergency stop and invalidates the session.
            pass
        finally:
            runtime.sockets.get(session_id, set()).discard(websocket)

    return app


def _require_gateway(runtime: CubeRuntime, session_id: str, token: str) -> SafetyGateway:
    if runtime.gateway is None:
        raise RuntimeError(runtime.readiness_reason or "gateway unavailable")
    runtime.sessions.authenticate(session_id, token)
    return runtime.gateway


def _validator(runtime: CubeRuntime) -> RestrictedProgramValidator:
    if runtime.calibration is None or runtime.gateway is None:
        raise SafetyViolation(
            "restricted code requires a measured physical operating profile; "
            "this node currently permits Cartesian web teleop only"
        )
    return RestrictedProgramValidator(
        runtime.calibration,
        runtime.gateway.config,
        home_joint_positions_deg=tuple(np.rad2deg(runtime.app_config.robot.home_q_rad)),
    )


async def _handle_ws_message(
    runtime: CubeRuntime, session_id: str, token: str, message: Any
) -> dict[str, object]:
    if not isinstance(message, dict) or not isinstance(message.get("type"), str):
        return {"type": "error", "error": "message must contain string type"}
    gateway: SafetyGateway | None = None
    try:
        gateway = _require_gateway(runtime, session_id, token)
        kind = message["type"]
        if kind == "heartbeat":
            assert runtime.watchdog is not None
            runtime.watchdog.heartbeat(session_id)
            return {"type": "heartbeat", "ok": True, "state": gateway.state().as_dict()}
        if runtime.active_task is not None and not runtime.active_task.done() and kind != "visual_home":
            raise SafetyViolation("visual home return is active; use STOP to cancel it")
        if kind == "visual_home":
            return await runtime.start_visual_home(session_id, token)
        if kind == "teleop_keydown":
            if runtime.teleop is None:
                raise RuntimeError("teleop unavailable")
            state = runtime.teleop.keydown(
                session_id, token, joint=int(message["joint"]), direction=int(message["direction"])
            )
            log.info("TELEOP COMMAND session=%s", session_id)
            return {"type": "robot_state", "state": state.as_dict()}
        if kind == "teleop_keyup":
            if runtime.teleop is None:
                raise RuntimeError("teleop unavailable")
            state = runtime.teleop.keyup(
                session_id, token, joint=int(message["joint"]), direction=int(message["direction"])
            )
            return {"type": "robot_state", "state": state.as_dict()}
        if kind == "cartesian_step":
            if runtime.cartesian_teleop is None:
                raise SafetyViolation(
                    "Cartesian web teleop is disabled; set CARTESIAN_TELEOP_ENABLED=true "
                    "only after protecting the node with Cloudflare Access"
                )
            result = runtime.cartesian_teleop.step(session_id, token, message.get("direction"))
            log.info(
                "CARTESIAN WEB STEP session=%s requested_m=%s measured_m=%s "
                "ik_error_mm=%.2f tracking_error_mm=%.2f",
                session_id,
                np.array2string(result.requested_position_m, precision=4),
                np.array2string(result.achieved_position_m, precision=4),
                result.ik_error_m * 1000,
                float(
                    np.linalg.norm(
                        result.requested_position_m - result.achieved_position_m
                    ) * 1000
                ),
            )
            return {"type": "robot_state", "state": result.state.as_dict(), "teleop": result.as_dict()}
        if kind == "gripper_step":
            direction = int(message["direction"])
            state = gateway.gripper_step(
                session_id,
                token,
                direction,
                step_fraction=runtime.app_config.motion.gripper_step_fraction,
            )
            return {"type": "robot_state", "state": state.as_dict()}
        if kind == "gripper_open":
            state = gateway.open_gripper(session_id, token)
            return {"type": "robot_state", "state": state.as_dict()}
        if kind == "gripper_close":
            state = gateway.close_gripper(session_id, token)
            return {"type": "robot_state", "state": state.as_dict()}
        if kind == "stop":
            await runtime.cancel_code()
            state = gateway.emergency_stop("websocket stop")
            return {"type": "stop", "state": state.as_dict()}
        return {"type": "error", "error": f"unknown message type {kind!r}"}
    except ConnectionError:
        # A missing status packet is a physical communication fault, not a
        # normal browser error. Release torque immediately and require a fresh
        # node process before another connection can be made.
        log.exception("SO-ARM communication fault; entering emergency stop")
        if gateway is not None:
            try:
                gateway.emergency_stop("hardware communication fault")
            except Exception:
                log.exception("SO-ARM stop also reported a communication error")
        return {"type": "error", "error": "hardware communication lost; emergency stop active"}
    except (KeyError, RuntimeError, SafetyViolation, SessionError, TypeError, ValueError) as exc:
        log.warning("WEBSOCKET COMMAND REJECTED session=%s error=%s", session_id, exc)
        return {"type": "error", "error": str(exc)}


async def _watchdog_loop(runtime: CubeRuntime) -> None:
    while True:
        await asyncio.sleep(0.05)
        watchdog = runtime.watchdog
        if watchdog is not None:
            was_healthy = watchdog.healthy
            watchdog.check()
            if was_healthy and not watchdog.healthy and watchdog.active_session_id is not None:
                await runtime.publish(
                    watchdog.active_session_id,
                    {"type": "watchdog_timeout", "node": runtime.node_status()},
                )


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="Start the R//LINK Cube #001 FastAPI node.")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8000)
    args = parser.parse_args(argv)
    if not 0 < args.port < 65536:
        raise SystemExit("--port must be in 1..65535")
    import uvicorn

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s %(message)s")
    uvicorn.run(create_app(), host=args.host, port=args.port)

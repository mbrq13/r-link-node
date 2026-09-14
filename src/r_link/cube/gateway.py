"""The only authority allowed to send a movement to RobotInterface."""

from __future__ import annotations

import logging
import time
from collections.abc import Callable
from dataclasses import dataclass

from r_link.cube.calibration import CalibrationProfile
from r_link.cube.models import CubeRobotState
from r_link.cube.robots import RobotInterface
from r_link.cube.session import SessionManager

log = logging.getLogger(__name__)


class SafetyViolation(RuntimeError):
    """A requested action is unsafe or unauthorised; never clamp code commands."""


@dataclass(frozen=True)
class GatewayConfig:
    teleop_step_deg: float = 2.0
    max_command_delta_deg: float = 5.0

    def __post_init__(self) -> None:
        if self.teleop_step_deg <= 0 or self.max_command_delta_deg <= 0:
            raise ValueError("gateway movement limits must be > 0")


class SafetyGateway:
    def __init__(
        self,
        robot: RobotInterface,
        calibration: CalibrationProfile | None,
        sessions: SessionManager,
        watchdog_healthy: Callable[[], bool],
        config: GatewayConfig,
    ) -> None:
        self.robot = robot
        self.calibration = calibration
        self.sessions = sessions
        self.watchdog_healthy = watchdog_healthy
        self.config = config
        self.stop_active = False
        self.last_command_at_s: float | None = None

    def _require_joint_profile(self) -> CalibrationProfile:
        if self.calibration is None:
            raise SafetyViolation(
                "direct joint and code control are disabled: this physical node is "
                "running Cartesian-web-only without a measured operating profile"
            )
        return self.calibration

    def _authorize(self, session_id: str, token: str) -> None:
        self.sessions.authenticate(session_id, token)
        if self.stop_active:
            raise SafetyViolation("global STOP is active; start a new session after inspection")
        if not self.watchdog_healthy():
            raise SafetyViolation("watchdog is unhealthy")
        if not self.robot.is_connected():
            raise SafetyViolation("robot is not connected")

    def state(self) -> CubeRobotState:
        return self.robot.get_state()

    def move_joint(
        self,
        session_id: str,
        token: str,
        joint: int,
        target_deg: float,
        *,
        source: str,
    ) -> CubeRobotState:
        del source
        self._authorize(session_id, token)
        try:
            profile = self._require_joint_profile().joint(joint)
        except KeyError as exc:
            raise SafetyViolation(str(exc)) from exc
        state = self.robot.get_state()
        if joint > len(state.joint_positions_deg):
            raise SafetyViolation(f"joint {joint} is absent from robot state")
        current_deg = float(state.joint_positions_deg[joint - 1])
        target = float(target_deg)
        if not profile.safe_min_deg <= target <= profile.safe_max_deg:
            raise SafetyViolation(
                f"joint {joint} target {target:g}° is outside safe range "
                f"[{profile.safe_min_deg:g}, {profile.safe_max_deg:g}]°"
            )
        if abs(target - current_deg) > self.config.max_command_delta_deg:
            raise SafetyViolation(
                f"joint {joint} delta {target - current_deg:+.2f}° exceeds "
                f"{self.config.max_command_delta_deg:g}°"
            )
        self.last_command_at_s = time.monotonic()
        return self.robot.move_joint(joint, target)

    def teleop_step(
        self, session_id: str, token: str, joint: int, direction: int
    ) -> CubeRobotState:
        if direction not in {-1, 1}:
            raise SafetyViolation("teleop direction must be -1 or 1")
        self._authorize(session_id, token)
        state = self.robot.get_state()
        if not 1 <= joint <= len(state.joint_positions_deg):
            raise SafetyViolation(f"unknown joint {joint}")
        target = (
            float(state.joint_positions_deg[joint - 1]) + direction * self.config.teleop_step_deg
        )
        profile = self._require_joint_profile().joint(joint)
        # Teleop deliberately stops at a boundary rather than silently moving past it.
        if not profile.safe_min_deg <= target <= profile.safe_max_deg:
            log.info(
                "TELEOP BLOCKED joint=%d target=%.3f safe_range=[%.3f, %.3f]",
                joint,
                target,
                profile.safe_min_deg,
                profile.safe_max_deg,
            )
            return state
        return self.move_joint(session_id, token, joint, target, source="teleop")

    def move_joint_targets(
        self,
        session_id: str,
        token: str,
        target_deg: object,
        *,
        source: str,
    ) -> CubeRobotState:
        """Send a bounded prefix of a complete Cartesian IK solution.

        The Cartesian path deliberately uses the MuJoCo URDF ranges and IK
        reachability check, rather than the commissioning-only per-joint
        envelope.  It still cannot bypass session ownership, watchdog,
        connection state, or the per-command physical horizon.  Desktop
        teleoperation relies on LeRobot's ``max_relative_target`` behaviour:
        a far IK solution is approached through successive bounded goals, not
        discarded.  The web path must use the same semantics or a perfectly
        valid small XYZ request can be rejected merely because its full IK
        solution is farther than one actuator horizon away.
        """

        del source
        self._authorize(session_id, token)
        import numpy as np

        target = np.asarray(target_deg, dtype=float)
        state = self.robot.get_state()
        current = state.joint_positions_deg
        if target.shape != current.shape or not np.all(np.isfinite(target)):
            raise SafetyViolation("IK joint target does not match robot state")
        delta = target - current
        bounded_target = current + np.clip(
            delta,
            -self.config.max_command_delta_deg,
            self.config.max_command_delta_deg,
        )
        if np.any(np.abs(delta) > self.config.max_command_delta_deg):
            log.info(
                "CARTESIAN HORIZON CLIPPED largest_delta=%.2f limit=%.2f",
                float(np.max(np.abs(delta))),
                self.config.max_command_delta_deg,
            )
        self.last_command_at_s = time.monotonic()
        return self.robot.move_joints(bounded_target)

    def system_move_joint_targets(self, target_deg: object, *, source: str) -> CubeRobotState:
        """Bounded local recovery motion after a browser watchdog timeout.

        This intentionally has no session or watchdog authorization because it
        is called only by the node's timeout handler. It keeps the same URDF
        target shape and physical per-command horizon as Cartesian control.
        """

        del source
        if self.stop_active:
            raise SafetyViolation("global STOP is active")
        if not self.robot.is_connected():
            raise SafetyViolation("robot is not connected")
        import numpy as np

        target = np.asarray(target_deg, dtype=float)
        state = self.robot.get_state()
        current = state.joint_positions_deg
        if target.shape != current.shape or not np.all(np.isfinite(target)):
            raise SafetyViolation("recovery joint target does not match robot state")
        bounded_target = current + np.clip(
            target - current,
            -self.config.max_command_delta_deg,
            self.config.max_command_delta_deg,
        )
        self.last_command_at_s = time.monotonic()
        return self.robot.move_joints(bounded_target)

    def gripper_step(
        self, session_id: str, token: str, direction: int, *, step_fraction: float
    ) -> CubeRobotState:
        if direction not in {-1, 1}:
            raise SafetyViolation("gripper direction must be -1 or 1")
        self._authorize(session_id, token)
        state = self.robot.get_state()
        target = float(min(1.0, max(0.0, state.gripper_opening + direction * step_fraction)))
        self.last_command_at_s = time.monotonic()
        return self.robot.set_gripper(target)

    def open_gripper(self, session_id: str, token: str) -> CubeRobotState:
        self._authorize(session_id, token)
        return self.robot.open_gripper()

    def close_gripper(self, session_id: str, token: str) -> CubeRobotState:
        self._authorize(session_id, token)
        return self.robot.close_gripper()

    def home(self, session_id: str, token: str) -> CubeRobotState:
        self._authorize(session_id, token)
        return self.robot.home()

    def stop_joint(self, session_id: str, token: str, joint: int) -> CubeRobotState:
        self._authorize(session_id, token)
        return self.robot.stop_joint(joint)

    def stop_session_motion(self, session_id: str, token: str) -> CubeRobotState:
        """Stop a disconnected browser or cancelled code run without clearing session ownership."""

        self.sessions.authenticate(session_id, token)
        return self.robot.stop()

    def emergency_stop(self, reason: str) -> CubeRobotState:
        del reason
        self.stop_active = True
        self.sessions.force_stop()
        return self.robot.stop()

    def system_stop(self, reason: str) -> CubeRobotState:
        """Lifecycle-only stop path; still keeps the robot call inside this gateway."""

        del reason
        return self.robot.stop()

    def rearm_for_new_session(self) -> None:
        """A new session is an explicit operator action after a software STOP."""

        if not self.robot.is_connected():
            raise SafetyViolation("robot is not connected")
        self.stop_active = False
        self.sessions.clear_stop()

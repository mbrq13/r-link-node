"""Translate browser intent into finite, independently checked robot actions."""

from __future__ import annotations

import time
from dataclasses import dataclass, replace

import numpy as np

from r_link.config import AppConfig
from r_link.contracts import RobotState
from r_link.control.cartesian import CartesianController
from r_link.cube.gateway import SafetyGateway, SafetyViolation
from r_link.cube.models import CubeRobotState
from r_link.ik.dls_mujoco import MujocoDlsIK


class TeleopController:
    """No velocity is latched: missing key-up can never sustain motion."""

    def __init__(self, gateway: SafetyGateway) -> None:
        self.gateway = gateway
        self._pressed: dict[str, set[tuple[int, int]]] = {}

    def keydown(self, session_id: str, token: str, *, joint: int, direction: int) -> CubeRobotState:
        key = (joint, direction)
        self._pressed.setdefault(session_id, set()).add(key)
        return self.gateway.teleop_step(session_id, token, joint, direction)

    def keyup(self, session_id: str, token: str, *, joint: int, direction: int) -> CubeRobotState:
        self._pressed.get(session_id, set()).discard((joint, direction))
        return self.gateway.stop_joint(session_id, token, joint)

    def release_session(self, session_id: str, token: str) -> CubeRobotState | None:
        self._pressed.pop(session_id, None)
        # The adapter may only be able to stop the complete arm; that is safer
        # than keeping a stale browser intention alive.
        return self.gateway.stop_session_motion(session_id, token)


@dataclass(frozen=True)
class CartesianStepResult:
    state: CubeRobotState
    requested_position_m: np.ndarray
    achieved_position_m: np.ndarray
    ik_error_m: float

    def as_dict(self) -> dict[str, object]:
        return {
            "requested_position_m": [float(value) for value in self.requested_position_m],
            "achieved_position_m": [float(value) for value in self.achieved_position_m],
            "ik_error_mm": self.ik_error_m * 1000.0,
            "tracking_error_mm": float(
                np.linalg.norm(self.requested_position_m - self.achieved_position_m) * 1000.0
            ),
        }


class CartesianWebTeleop:
    """Browser Cartesian control using the same incremental controller as desktop.

    A controller belongs to an authenticated session, so a reconnect during a
    watchdog window keeps its deliberate target.  A new session always starts
    from freshly measured joints.  This matches desktop keyboard behaviour
    while avoiding a target transfer between operators.
    """

    def __init__(self, gateway: SafetyGateway, config: AppConfig, *, step_m: float) -> None:
        if step_m <= 0:
            raise ValueError("Cartesian web step must be > 0")
        self.gateway = gateway
        self.config = config
        self.step_m = float(step_m)
        self._controller_config = replace(
            config,
            motion=replace(config.motion, tcp_step_m=self.step_m),
        )
        self.ik = MujocoDlsIK(config)
        self._controllers: dict[str, CartesianController] = {}
        self._previous_command_at_s: dict[str, float] = {}
        self._previous_direction: dict[str, str] = {}

    def release_session(self, session_id: str) -> None:
        """Forget a target when ownership ends; reconnects retain it until then."""

        self._controllers.pop(session_id, None)
        self._previous_command_at_s.pop(session_id, None)
        self._previous_direction.pop(session_id, None)

    def _measured_state(self) -> tuple[CubeRobotState, RobotState]:
        cube_state = self.gateway.state()
        q_current = np.deg2rad(cube_state.joint_positions_deg)
        pose = self.ik.forward_pose(q_current)
        return cube_state, RobotState(
            timestamp_s=time.monotonic(),
            q=q_current,
            dq=np.zeros_like(q_current),
            tcp_pose7=pose,
            gripper_opening=cube_state.gripper_opening,
        )

    def _key_for_direction(self, direction: object) -> str:
        vector = np.asarray(direction, dtype=float)
        if vector.shape != (3,) or not np.all(np.isfinite(vector)):
            raise SafetyViolation("Cartesian direction must be a finite [x, y, z] vector")
        if not np.all(np.isin(vector, (-1.0, 0.0, 1.0))) or not np.any(vector):
            raise SafetyViolation("Cartesian direction components must be -1, 0, or 1")
        if np.count_nonzero(vector) != 1:
            raise SafetyViolation("use one Cartesian direction per web command")
        keymap = {
            (1.0, 0.0, 0.0): "x_positive",
            (-1.0, 0.0, 0.0): "x_negative",
            (0.0, 1.0, 0.0): "y_positive",
            (0.0, -1.0, 0.0): "y_negative",
            (0.0, 0.0, 1.0): "z_positive",
            (0.0, 0.0, -1.0): "z_negative",
        }
        return self.config.keyboard[keymap[tuple(vector)]]

    def _controller(self, session_id: str, state: RobotState) -> CartesianController:
        controller = self._controllers.get(session_id)
        if controller is None:
            controller = CartesianController(self._controller_config)
            controller.initialize(state)
            self._controllers[session_id] = controller
        return controller

    def step(
        self, session_id: str, token: str, direction: object
    ) -> CartesianStepResult:
        key = self._key_for_direction(direction)
        _, measured = self._measured_state()
        controller = self._controller(session_id, measured)
        # A held axis may leave the real arm behind its commanded TCP.  On a
        # change of axis, start from the measured TCP instead of carrying that
        # old X/Z debt into a new Y command (or vice versa).
        previous_direction = self._previous_direction.get(session_id)
        if previous_direction is not None and previous_direction != key:
            controller.initialize(measured)
        command = controller.consume([key], measured)
        requested = command.target_position.copy()
        assessment = self.ik.assess_target(
            measured.q,
            requested,
            command.target_orientation_xyzw,
            enforce_orientation=False,
        )
        if not assessment.position_reachable:
            controller.reject(command, position=True)
            raise SafetyViolation(
                "IK cannot reach this Cartesian step within "
                f"{self.config.ik.reachability_position_tolerance_m * 1000:.1f} mm "
                f"(residual {assessment.position_error_m * 1000:.1f} mm)"
            )
        now_s = time.monotonic()
        previous_s = self._previous_command_at_s.get(session_id)
        dt_s = 1.0 / self.config.control_rate_hz if previous_s is None else now_s - previous_s
        # Use the identical real-loop clock policy: slow serial calls must not
        # shrink every command into an imperceptible micro-step.
        dt_s = min(max(dt_s, 1e-3), 0.1)
        self._previous_command_at_s[session_id] = now_s
        ik_result = self.ik.solve(
            measured.q,
            requested,
            command.target_orientation_xyzw,
            dt_s,
            enforce_orientation=False,
        )
        # The arm has five joints. Translation intentionally leaves gripper
        # orientation free, exactly like the desktop keyboard loop.
        target_deg = np.rad2deg(ik_result.q)
        next_state = self.gateway.move_joint_targets(
            session_id, token, target_deg, source="cartesian-web"
        )
        self._previous_direction[session_id] = key
        return CartesianStepResult(
            state=next_state,
            requested_position_m=requested,
            achieved_position_m=self.ik.forward_position(
                np.deg2rad(next_state.joint_positions_deg)
            ),
            ik_error_m=assessment.position_error_m,
        )

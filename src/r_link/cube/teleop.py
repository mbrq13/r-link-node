"""Translate browser intent into finite, independently checked robot actions."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from r_link.config import AppConfig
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
        }


class CartesianWebTeleop:
    """One browser press becomes one small XYZ target in the base frame.

    It is intentionally stateless with respect to target accumulation: every
    press begins at the measured encoder pose.  A delayed mobile packet can
    therefore never queue an old desired TCP position after the arm has been
    manually repositioned or has fallen behind.
    """

    def __init__(self, gateway: SafetyGateway, config: AppConfig, *, step_m: float) -> None:
        if step_m <= 0:
            raise ValueError("Cartesian web step must be > 0")
        self.gateway = gateway
        self.config = config
        self.step_m = float(step_m)
        self.ik = MujocoDlsIK(config)

    def step(
        self, session_id: str, token: str, direction: object
    ) -> CartesianStepResult:
        vector = np.asarray(direction, dtype=float)
        if vector.shape != (3,) or not np.all(np.isfinite(vector)):
            raise SafetyViolation("Cartesian direction must be a finite [x, y, z] vector")
        if not np.all(np.isin(vector, (-1.0, 0.0, 1.0))) or not np.any(vector):
            raise SafetyViolation("Cartesian direction components must be -1, 0, or 1")
        if np.count_nonzero(vector) != 1:
            raise SafetyViolation("use one Cartesian direction per web command")

        state = self.gateway.state()
        q_current = np.deg2rad(state.joint_positions_deg)
        pose = self.ik.forward_pose(q_current)
        requested = pose[:3] + vector * self.step_m
        workspace = self.config.safety.workspace
        # The assembled physical arm can start a few millimetres outside the
        # conservative box (e.g. its measured TCP is 25 mm high while the
        # nominal floor is 35 mm). Do not trap it there: make the current
        # measured pose a temporary boundary, so only a command farther
        # outward is rejected. This is the same policy as desktop teleop.
        lower = np.minimum(workspace.minimum, pose[:3])
        upper = np.maximum(workspace.maximum, pose[:3])
        if np.any(requested < lower) or np.any(requested > upper):
            raise SafetyViolation(
                "Cartesian target is outside the configured workspace "
                f"[{lower.tolist()}, {upper.tolist()}] m"
            )

        assessment = self.ik.assess_target(
            q_current, requested, pose[3:7], enforce_orientation=False
        )
        if not assessment.position_reachable:
            raise SafetyViolation(
                "IK cannot reach this Cartesian step within "
                f"{self.config.ik.reachability_position_tolerance_m * 1000:.1f} mm "
                f"(residual {assessment.position_error_m * 1000:.1f} mm)"
            )
        # The arm has five joints.  Translation does not impose a gripper
        # orientation, so the solver is free to choose an achievable wrist pose.
        target_deg = np.rad2deg(assessment.q_solution)
        next_state = self.gateway.move_joint_targets(
            session_id, token, target_deg, source="cartesian-web"
        )
        achieved = self.ik.forward_position(assessment.q_solution)
        return CartesianStepResult(
            state=next_state,
            requested_position_m=requested,
            achieved_position_m=achieved,
            ik_error_m=float(np.linalg.norm(requested - achieved)),
        )

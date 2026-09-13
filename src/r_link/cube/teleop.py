"""Translate browser key intent into finite SafetyGateway steps."""

from __future__ import annotations

from r_link.cube.gateway import SafetyGateway
from r_link.cube.models import CubeRobotState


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

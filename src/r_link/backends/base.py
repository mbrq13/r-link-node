"""Minimal backend protocol consumed by the control loop."""

from __future__ import annotations

from typing import Protocol

from r_link.contracts import JointCommand, RobotState


class RobotBackend(Protocol):
    def state(self) -> RobotState: ...

    def apply(self, command: JointCommand) -> RobotState: ...

    def close(self) -> None: ...

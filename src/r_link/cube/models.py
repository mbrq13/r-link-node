"""Control-plane data independent of MuJoCo and LeRobot."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class CubeRobotState:
    """Robot state exposed to the Cube control plane, in logical degrees."""

    joint_names: tuple[str, ...]
    joint_positions_deg: np.ndarray
    gripper_opening: float
    connected: bool

    def __post_init__(self) -> None:
        values = np.asarray(self.joint_positions_deg, dtype=float).reshape(-1)
        if values.shape != (len(self.joint_names),) or not np.all(np.isfinite(values)):
            raise ValueError("joint_positions_deg must match joint_names and be finite")
        object.__setattr__(self, "joint_positions_deg", values.copy())
        object.__setattr__(self, "gripper_opening", float(np.clip(self.gripper_opening, 0, 1)))

    def as_dict(self) -> dict[str, object]:
        return {
            "connected": self.connected,
            "joints": {
                name: float(value)
                for name, value in zip(self.joint_names, self.joint_positions_deg)
            },
            "gripper_opening": self.gripper_opening,
        }


@dataclass(frozen=True)
class CommandEvent:
    """Auditable intent accepted by a robot adapter."""

    kind: str
    detail: str

"""Backend-independent control contracts."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from r_link.geometry import normalize_quaternion


def _vector(value: np.ndarray, size: int, name: str) -> np.ndarray:
    array = np.asarray(value, dtype=np.float64).reshape(-1)
    if array.shape != (size,) or not np.all(np.isfinite(array)):
        raise ValueError(f"{name} must be a finite vector with shape ({size},)")
    return array.copy()


@dataclass(frozen=True)
class RobotState:
    """Measured robot state. Poses use ``xyz + quaternion xyzw``."""

    timestamp_s: float
    q: np.ndarray
    dq: np.ndarray
    tcp_pose7: np.ndarray
    gripper_opening: float

    def __post_init__(self) -> None:
        object.__setattr__(self, "q", _vector(self.q, len(self.q), "q"))
        object.__setattr__(self, "dq", _vector(self.dq, len(self.q), "dq"))
        object.__setattr__(self, "tcp_pose7", _vector(self.tcp_pose7, 7, "tcp_pose7"))
        object.__setattr__(self, "gripper_opening", float(np.clip(self.gripper_opening, 0, 1)))


@dataclass(frozen=True)
class CartesianCommand:
    timestamp_s: float
    target_position: np.ndarray
    delta_position: np.ndarray
    target_orientation_xyzw: np.ndarray
    delta_rotation_rad: np.ndarray
    gripper_target: float
    armed: bool
    emergency_stop: bool
    precision_mode: bool

    def __post_init__(self) -> None:
        object.__setattr__(
            self, "target_position", _vector(self.target_position, 3, "target_position")
        )
        object.__setattr__(
            self, "delta_position", _vector(self.delta_position, 3, "delta_position")
        )
        object.__setattr__(
            self,
            "target_orientation_xyzw",
            normalize_quaternion(self.target_orientation_xyzw),
        )
        object.__setattr__(
            self, "delta_rotation_rad", _vector(self.delta_rotation_rad, 3, "delta_rotation_rad")
        )
        object.__setattr__(self, "gripper_target", float(np.clip(self.gripper_target, 0, 1)))


@dataclass(frozen=True)
class JointCommand:
    timestamp_s: float
    q_target: np.ndarray
    gripper_target: float

    def __post_init__(self) -> None:
        object.__setattr__(self, "q_target", _vector(self.q_target, len(self.q_target), "q_target"))
        object.__setattr__(self, "gripper_target", float(np.clip(self.gripper_target, 0, 1)))


@dataclass(frozen=True)
class IKResult:
    q: np.ndarray
    achieved_position: np.ndarray
    achieved_orientation_xyzw: np.ndarray
    error_m: float
    orientation_error_rad: float
    iterations: int
    converged: bool
    sigma_min: float

    def __post_init__(self) -> None:
        object.__setattr__(self, "q", _vector(self.q, len(self.q), "q"))
        object.__setattr__(
            self, "achieved_position", _vector(self.achieved_position, 3, "achieved_position")
        )
        object.__setattr__(
            self,
            "achieved_orientation_xyzw",
            normalize_quaternion(self.achieved_orientation_xyzw),
        )


@dataclass(frozen=True)
class TargetAssessment:
    """Unrate-limited IK feasibility result used before accepting a target."""

    q_solution: np.ndarray
    position_error_m: float
    orientation_error_rad: float
    position_reachable: bool
    orientation_reachable: bool
    iterations: int

    def __post_init__(self) -> None:
        object.__setattr__(self, "q_solution", _vector(self.q_solution, len(self.q_solution), "q"))

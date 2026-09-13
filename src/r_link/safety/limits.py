"""Runtime safety checks shared by simulation and real backends."""

from __future__ import annotations

import numpy as np


class SafetyViolation(RuntimeError):
    pass


def validate_joint_command(
    q_current: np.ndarray,
    q_target: np.ndarray,
    lower: np.ndarray,
    upper: np.ndarray,
    max_delta: np.ndarray,
    *,
    tolerance: float = 1e-8,
) -> None:
    arrays = [
        np.asarray(value, dtype=np.float64)
        for value in (q_current, q_target, lower, upper, max_delta)
    ]
    if not all(array.shape == arrays[0].shape for array in arrays):
        raise SafetyViolation("joint safety vectors have incompatible shapes")
    if not all(np.all(np.isfinite(array)) for array in arrays):
        raise SafetyViolation("joint command contains a non-finite value")
    current, target, lo, hi, delta = arrays
    if np.any(target < lo - tolerance) or np.any(target > hi + tolerance):
        raise SafetyViolation("joint target exceeds model limits")
    if np.any(np.abs(target - current) > delta + tolerance):
        raise SafetyViolation("joint target exceeds the per-cycle velocity limit")

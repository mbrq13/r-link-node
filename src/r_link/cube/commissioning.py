"""Temporary, narrow safety envelopes for first-motion commissioning only."""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class JointCommandPreview:
    """Read-only reconstruction of the degrees sent for one joint command.

    ``current_driver_deg`` is LeRobot's calibrated motor reading.  The model
    values are the MJCF values used by :class:`LerobotSO100Backend`; therefore
    this is deliberately the same mapping used by the real command path.
    """

    current_model_deg: np.ndarray
    target_model_deg: np.ndarray
    target_driver_deg: np.ndarray
    driver_delta_deg: np.ndarray


def preview_single_joint_command(
    *,
    current_driver_deg: np.ndarray,
    signs: np.ndarray,
    offsets_deg: np.ndarray,
    joint_index: int,
    direction: int,
    step_deg: float,
) -> JointCommandPreview:
    """Reconstruct a finite joint command without accessing the robot bus."""

    current = np.asarray(current_driver_deg, dtype=float)
    signs = np.asarray(signs, dtype=float)
    offsets = np.asarray(offsets_deg, dtype=float)
    if (
        current.ndim != 1
        or current.shape != signs.shape
        or current.shape != offsets.shape
        or not np.all(np.isfinite(current))
        or not np.all(np.isfinite(signs))
        or not np.all(np.isfinite(offsets))
        or np.any(signs == 0)
    ):
        raise ValueError("current positions, signs and offsets must be finite matching vectors")
    if not 0 <= joint_index < len(current):
        raise ValueError(f"joint_index must be in 0..{len(current) - 1}")
    if direction not in {-1, 1}:
        raise ValueError("direction must be -1 or 1")
    if not np.isfinite(step_deg) or step_deg <= 0:
        raise ValueError("step_deg must be finite and > 0")

    model = signs * current + offsets
    target_model = model.copy()
    target_model[joint_index] += direction * step_deg
    target_driver = (target_model - offsets) / signs
    return JointCommandPreview(
        current_model_deg=model,
        target_model_deg=target_model,
        target_driver_deg=target_driver,
        driver_delta_deg=target_driver - current,
    )


def build_commissioning_profile(
    *,
    names: tuple[str, ...],
    current_model_deg: np.ndarray,
    safe_window_deg: float,
    physical_window_deg: float,
) -> dict[str, object]:
    """Build a profile that permits one tiny joint step around an observed pose."""

    if not (0 < safe_window_deg < physical_window_deg):
        raise ValueError("require 0 < safe-window-deg < physical-window-deg")
    if current_model_deg.shape != (len(names),) or not np.all(np.isfinite(current_model_deg)):
        raise ValueError("invalid current model joint vector")
    return {
        "profile_id": "soarm-001-commissioning-narrow-envelope",
        "purpose": "FIRST_REAL_JOINT_TEST_ONLY",
        "warning": "Regenerate from a fresh snapshot before every single-joint test.",
        "joints": [
            {
                "name": name,
                "index": index,
                "physical_min_deg": float(value - physical_window_deg),
                "physical_max_deg": float(value + physical_window_deg),
                "safe_min_deg": float(value - safe_window_deg),
                "safe_max_deg": float(value + safe_window_deg),
                "zero_offset_deg": 0.0,
                "direction": 1,
            }
            for index, (name, value) in enumerate(
                zip(names, current_model_deg, strict=True), start=1
            )
        ],
    }

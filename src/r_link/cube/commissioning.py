"""Temporary, narrow safety envelopes for first-motion commissioning only."""

import numpy as np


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

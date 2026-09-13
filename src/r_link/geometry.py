"""Small quaternion helpers using the public xyzw pose convention."""

from __future__ import annotations

import numpy as np


def normalize_quaternion(quaternion: np.ndarray) -> np.ndarray:
    value = np.asarray(quaternion, dtype=np.float64).reshape(4)
    norm = float(np.linalg.norm(value))
    if not np.isfinite(norm) or norm < 1e-12:
        raise ValueError("quaternion must be finite and non-zero")
    value = value / norm
    return value if value[3] >= 0.0 else -value


def quaternion_conjugate(quaternion: np.ndarray) -> np.ndarray:
    value = normalize_quaternion(quaternion)
    return np.array([-value[0], -value[1], -value[2], value[3]])


def quaternion_multiply(left: np.ndarray, right: np.ndarray) -> np.ndarray:
    x1, y1, z1, w1 = normalize_quaternion(left)
    x2, y2, z2, w2 = normalize_quaternion(right)
    return normalize_quaternion(
        np.array(
            [
                w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
                w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            ]
        )
    )


def rotvec_to_quaternion(rotation_vector: np.ndarray) -> np.ndarray:
    value = np.asarray(rotation_vector, dtype=np.float64).reshape(3)
    angle = float(np.linalg.norm(value))
    if angle < 1e-12:
        return np.array([0.0, 0.0, 0.0, 1.0])
    axis = value / angle
    return np.concatenate((axis * np.sin(angle / 2.0), [np.cos(angle / 2.0)]))


def quaternion_error_rotvec(target: np.ndarray, current: np.ndarray) -> np.ndarray:
    """World-frame rotation vector taking ``current`` to ``target``."""

    error = quaternion_multiply(target, quaternion_conjugate(current))
    vector = error[:3]
    vector_norm = float(np.linalg.norm(vector))
    if vector_norm < 1e-12:
        return np.zeros(3)
    angle = 2.0 * np.arctan2(vector_norm, max(error[3], 0.0))
    return vector * (angle / vector_norm)

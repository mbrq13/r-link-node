"""Calibration and remotely-safe joint envelopes for a Cube node."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

from r_link.config import AppConfig


@dataclass(frozen=True)
class JointCalibration:
    name: str
    index: int
    physical_min_deg: float
    physical_max_deg: float
    safe_min_deg: float
    safe_max_deg: float
    zero_offset_deg: float = 0.0
    direction: int = 1

    def __post_init__(self) -> None:
        values = (
            self.physical_min_deg,
            self.physical_max_deg,
            self.safe_min_deg,
            self.safe_max_deg,
            self.zero_offset_deg,
        )
        if not self.name or self.index < 1 or not all(np.isfinite(value) for value in values):
            raise ValueError(f"invalid calibration for joint {self.name!r}")
        if self.physical_min_deg >= self.physical_max_deg:
            raise ValueError(f"{self.name}: physical limits are unordered")
        if not (
            self.physical_min_deg <= self.safe_min_deg < self.safe_max_deg <= self.physical_max_deg
        ):
            raise ValueError(f"{self.name}: safe limits must be inside physical limits")
        if self.direction not in {-1, 1}:
            raise ValueError(f"{self.name}: direction must be -1 or 1")


@dataclass(frozen=True)
class CalibrationProfile:
    profile_id: str
    joints: tuple[JointCalibration, ...]

    def __post_init__(self) -> None:
        if not self.profile_id or not self.joints:
            raise ValueError("calibration profile_id and joints are required")
        indexes = [joint.index for joint in self.joints]
        names = [joint.name for joint in self.joints]
        if len(set(indexes)) != len(indexes) or len(set(names)) != len(names):
            raise ValueError("calibration joints must have unique indexes and names")

    def joint(self, index: int) -> JointCalibration:
        for value in self.joints:
            if value.index == index:
                return value
        raise KeyError(f"unknown joint index {index}; expected 1..{len(self.joints)}")

    @classmethod
    def load(cls, path: str | Path) -> CalibrationProfile:
        source = Path(path).expanduser().resolve()
        raw = yaml.safe_load(source.read_text(encoding="utf-8")) or {}
        try:
            joints = tuple(JointCalibration(**item) for item in raw["joints"])
            return cls(profile_id=str(raw["profile_id"]), joints=joints)
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError(f"invalid calibration profile {source}: {exc}") from exc

    @classmethod
    def for_sim(cls, config: AppConfig) -> CalibrationProfile:
        """Use the vendored MuJoCo model limits only for the simulated backend."""

        from r_link.ik.dls_mujoco import MujocoDlsIK

        solver = MujocoDlsIK(config)
        joints = tuple(
            JointCalibration(
                name=name,
                index=index,
                physical_min_deg=float(np.rad2deg(solver.lower[index - 1])),
                physical_max_deg=float(np.rad2deg(solver.upper[index - 1])),
                safe_min_deg=float(np.rad2deg(solver.lower[index - 1])),
                safe_max_deg=float(np.rad2deg(solver.upper[index - 1])),
            )
            for index, name in enumerate(config.robot.arm_joints, start=1)
        )
        return cls(profile_id="sim-mjcf-default", joints=joints)

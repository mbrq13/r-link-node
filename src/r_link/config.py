"""Typed configuration loader for the default YAML profile."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import yaml

PACKAGE_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_CONFIG_PATH = PACKAGE_ROOT / "configs" / "teleop_so100.yaml"


@dataclass(frozen=True)
class MotionConfig:
    tcp_step_m: float
    precision_tcp_step_m: float
    max_tcp_speed_m_s: float
    max_tcp_step_m: float
    orientation_step_deg: float
    precision_orientation_step_deg: float
    max_orientation_speed_deg_s: float
    gripper_step_fraction: float
    precision_gripper_step_fraction: float
    max_gripper_speed_fraction_s: float


@dataclass(frozen=True)
class IKConfig:
    position_weight: float
    orientation_weight: float
    damping: float
    singularity_damping: float
    warm_start: str
    joint_speed_fraction_of_urdf_limit: float
    reachability_position_tolerance_m: float
    reachability_orientation_tolerance_deg: float


@dataclass(frozen=True)
class WorkspaceConfig:
    minimum: np.ndarray
    maximum: np.ndarray


@dataclass(frozen=True)
class SafetyConfig:
    workspace: WorkspaceConfig
    target_timeout_s: float
    require_deadman_for_real: bool
    collision_margin_m: float
    real_backend_enabled: bool
    max_tracking_error_m: float
    max_orientation_tracking_error_deg: float


@dataclass(frozen=True)
class RobotConfig:
    scene: Path
    tcp_site: str
    target_body: str
    rejected_target_body: str
    arm_joints: tuple[str, ...]
    joint_velocity_limits_rad_s: np.ndarray
    joint_acceleration_limits_rad_s2: np.ndarray
    gripper_joint: str
    home_q_rad: np.ndarray
    visual_home_q_rad: np.ndarray
    home_gripper_fraction: float


@dataclass(frozen=True)
class AppConfig:
    path: Path
    control_rate_hz: float
    physics_rate_hz: float
    frame: str
    keyboard: dict[str, str]
    motion: MotionConfig
    ik: IKConfig
    safety: SafetyConfig
    robot: RobotConfig


def _positive(mapping: dict[str, Any], name: str) -> float:
    value = float(mapping[name])
    if not np.isfinite(value) or value <= 0:
        raise ValueError(f"{name} must be finite and > 0")
    return value


def load_config(path: str | Path = DEFAULT_CONFIG_PATH) -> AppConfig:
    config_path = Path(path).expanduser().resolve()
    raw = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    motion_raw = raw["motion"]
    ik_raw = raw["ik"]
    safety_raw = raw["safety"]
    workspace_raw = safety_raw["workspace"]
    robot_raw = raw["robot"]

    minimum = np.asarray(workspace_raw["min"], dtype=np.float64)
    maximum = np.asarray(workspace_raw["max"], dtype=np.float64)
    if minimum.shape != (3,) or maximum.shape != (3,) or np.any(minimum >= maximum):
        raise ValueError("safety.workspace min/max must be ordered xyz vectors")

    scene = Path(robot_raw["scene"])
    if not scene.is_absolute():
        scene = PACKAGE_ROOT / scene
    home_q = np.asarray(robot_raw["home_q_rad"], dtype=np.float64)
    visual_home_q = np.asarray(robot_raw.get("visual_home_q_rad", home_q), dtype=np.float64)
    velocity_limits = np.asarray(robot_raw["joint_velocity_limits_rad_s"], dtype=np.float64)
    acceleration_limits = np.asarray(
        robot_raw["joint_acceleration_limits_rad_s2"], dtype=np.float64
    )
    arm_joints = tuple(str(name) for name in robot_raw["arm_joints"])
    if home_q.shape != (len(arm_joints),):
        raise ValueError("robot.home_q_rad must have one value per arm joint")
    if visual_home_q.shape != home_q.shape or not np.all(np.isfinite(visual_home_q)):
        raise ValueError("robot.visual_home_q_rad must have one finite value per arm joint")
    if velocity_limits.shape != home_q.shape or np.any(velocity_limits <= 0):
        raise ValueError("robot.joint_velocity_limits_rad_s must be positive per arm joint")
    if acceleration_limits.shape != home_q.shape or np.any(acceleration_limits <= 0):
        raise ValueError("robot.joint_acceleration_limits_rad_s2 must be positive per arm joint")

    return AppConfig(
        path=config_path,
        control_rate_hz=_positive(raw, "control_rate_hz"),
        physics_rate_hz=_positive(raw, "physics_rate_hz"),
        frame=str(raw["frame"]),
        keyboard={str(k): str(v).lower() for k, v in raw["keyboard"].items()},
        motion=MotionConfig(**{key: float(value) for key, value in motion_raw.items()}),
        ik=IKConfig(
            position_weight=float(ik_raw["position_weight"]),
            orientation_weight=float(ik_raw["orientation_weight"]),
            damping=_positive(ik_raw, "damping"),
            singularity_damping=float(ik_raw["singularity_damping"]),
            warm_start=str(ik_raw["warm_start"]),
            joint_speed_fraction_of_urdf_limit=float(ik_raw["joint_speed_fraction_of_urdf_limit"]),
            reachability_position_tolerance_m=float(ik_raw["reachability_position_tolerance_m"]),
            reachability_orientation_tolerance_deg=float(
                ik_raw["reachability_orientation_tolerance_deg"]
            ),
        ),
        safety=SafetyConfig(
            workspace=WorkspaceConfig(minimum=minimum, maximum=maximum),
            target_timeout_s=float(safety_raw["target_timeout_s"]),
            require_deadman_for_real=bool(safety_raw["require_deadman_for_real"]),
            collision_margin_m=float(safety_raw["collision_margin_m"]),
            real_backend_enabled=bool(safety_raw["real_backend_enabled"]),
            max_tracking_error_m=_positive(safety_raw, "max_tracking_error_m"),
            max_orientation_tracking_error_deg=_positive(
                safety_raw, "max_orientation_tracking_error_deg"
            ),
        ),
        robot=RobotConfig(
            scene=scene.resolve(),
            tcp_site=str(robot_raw["tcp_site"]),
            target_body=str(robot_raw["target_body"]),
            rejected_target_body=str(robot_raw["rejected_target_body"]),
            arm_joints=arm_joints,
            joint_velocity_limits_rad_s=velocity_limits,
            joint_acceleration_limits_rad_s2=acceleration_limits,
            gripper_joint=str(robot_raw["gripper_joint"]),
            home_q_rad=home_q,
            visual_home_q_rad=visual_home_q,
            home_gripper_fraction=float(robot_raw["home_gripper_fraction"]),
        ),
    )

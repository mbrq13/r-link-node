from pathlib import Path

import numpy as np

from r_link.config import load_config


def test_default_config_resolves_scene() -> None:
    config = load_config()
    assert config.robot.scene.is_file()
    assert config.robot.arm_joints == (
        "shoulder_pan",
        "shoulder_lift",
        "elbow_flex",
        "wrist_flex",
        "wrist_roll",
    )
    assert np.all(config.safety.workspace.minimum < config.safety.workspace.maximum)
    assert Path(config.path).name == "teleop_so100.yaml"


def test_real_teleop_profile_has_an_effective_first_command_step() -> None:
    config = load_config(Path("configs/teleop_so100_real.yaml"))
    first_step_rad = (
        config.robot.joint_acceleration_limits_rad_s2
        * (1.0 / config.control_rate_hz) ** 2
    )
    assert config.safety.real_backend_enabled
    assert np.all(first_step_rad >= np.deg2rad(1.5))


def test_physical_debug_profile_disables_only_software_governors() -> None:
    config = load_config(Path("configs/teleop_so100_physical_debug.yaml"))
    assert config.safety.real_backend_enabled
    assert config.safety.max_tracking_error_m == 10.0
    assert config.ik.joint_speed_fraction_of_urdf_limit == 100.0

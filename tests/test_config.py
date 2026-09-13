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

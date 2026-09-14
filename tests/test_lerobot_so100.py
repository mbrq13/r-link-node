from r_link.backends.lerobot_so100 import goal_readback_mismatches


def test_goal_readback_uses_motor_names_not_lerobot_feature_names() -> None:
    assert (
        goal_readback_mismatches(
            {"shoulder_pan.pos": 3.25, "gripper.pos": 12.0},
            {"shoulder_pan": 3.25, "gripper": 12.0},
        )
        == {}
    )


def test_goal_readback_reports_only_a_real_mismatch() -> None:
    assert goal_readback_mismatches(
        {"shoulder_pan.pos": 3.25, "gripper.pos": 12.0},
        {"shoulder_pan": 3.5, "gripper": 12.0},
    ) == {"shoulder_pan": (3.25, 3.5)}

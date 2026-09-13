import numpy as np
import pytest

from r_link.cube.commissioning import build_commissioning_profile, preview_single_joint_command


def test_commissioning_profile_uses_a_narrow_safe_envelope() -> None:
    profile = build_commissioning_profile(
        names=("one", "two"),
        current_model_deg=np.asarray([10.0, -20.0]),
        safe_window_deg=0.25,
        physical_window_deg=0.5,
    )

    assert profile["profile_id"] == "soarm-001-commissioning-narrow-envelope"
    assert profile["joints"] == [
        {
            "name": "one",
            "index": 1,
            "physical_min_deg": 9.5,
            "physical_max_deg": 10.5,
            "safe_min_deg": 9.75,
            "safe_max_deg": 10.25,
            "zero_offset_deg": 0.0,
            "direction": 1,
        },
        {
            "name": "two",
            "index": 2,
            "physical_min_deg": -20.5,
            "physical_max_deg": -19.5,
            "safe_min_deg": -20.25,
            "safe_max_deg": -19.75,
            "zero_offset_deg": 0.0,
            "direction": 1,
        },
    ]


def test_commissioning_profile_rejects_invalid_windows() -> None:
    with pytest.raises(ValueError, match="safe-window"):
        build_commissioning_profile(
            names=("one",),
            current_model_deg=np.asarray([0.0]),
            safe_window_deg=1.0,
            physical_window_deg=1.0,
        )


def test_preview_single_joint_command_changes_only_the_mapped_motor() -> None:
    preview = preview_single_joint_command(
        current_driver_deg=np.asarray([1.0, -2.0, 3.0]),
        signs=np.asarray([1.0, -1.0, 1.0]),
        offsets_deg=np.asarray([10.0, 20.0, 30.0]),
        joint_index=1,
        direction=1,
        step_deg=0.25,
    )

    np.testing.assert_allclose(preview.current_model_deg, [11.0, 22.0, 33.0])
    np.testing.assert_allclose(preview.target_model_deg, [11.0, 22.25, 33.0])
    np.testing.assert_allclose(preview.target_driver_deg, [1.0, -2.25, 3.0])
    np.testing.assert_allclose(preview.driver_delta_deg, [0.0, -0.25, 0.0])

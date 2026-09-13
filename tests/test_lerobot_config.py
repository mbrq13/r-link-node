from pathlib import Path

import pytest

from r_link.backends.lerobot_so100 import _calibration_dir_from_config, _joint_mapping_from_config


def test_calibration_dir_is_relative_to_real_config(tmp_path: Path) -> None:
    config_path = tmp_path / "configs" / "so100_real.yaml"
    config_path.parent.mkdir()

    assert (
        _calibration_dir_from_config({"calibration_dir": "robots/soarm-001/lerobot"}, config_path)
        == (tmp_path / "configs" / "robots" / "soarm-001" / "lerobot").resolve()
    )


def test_calibration_dir_rejects_empty_value(tmp_path: Path) -> None:
    with pytest.raises(ValueError, match="non-empty"):
        _calibration_dir_from_config({"calibration_dir": ""}, tmp_path / "robot.yaml")


def test_joint_mapping_loads_a_device_profile(tmp_path: Path) -> None:
    config_path = tmp_path / "configs" / "so100_real.yaml"
    profile = tmp_path / "configs" / "robots" / "soarm-001" / "mapping.yaml"
    profile.parent.mkdir(parents=True)
    profile.write_text(
        "joint_signs: [1, -1, 1, -1, 1]\n"
        "joint_offsets_deg: [1, 2, 3, 4, 5]\n",
        encoding="utf-8",
    )

    signs, offsets = _joint_mapping_from_config(
        {"mapping_file": "robots/soarm-001/mapping.yaml"}, config_path
    )

    assert signs.tolist() == [1, -1, 1, -1, 1]
    assert offsets.tolist() == [1, 2, 3, 4, 5]

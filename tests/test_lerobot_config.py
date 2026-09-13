from pathlib import Path

import pytest

from r_link.backends.lerobot_so100 import _calibration_dir_from_config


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

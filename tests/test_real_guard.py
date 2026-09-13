import pytest

from r_link.backends.lerobot_so100 import LerobotSO100Backend
from r_link.config import load_config


def test_real_backend_requires_both_safety_switches(tmp_path) -> None:
    config = load_config()
    with pytest.raises(RuntimeError, match="Real motion is locked"):
        LerobotSO100Backend(config, tmp_path / "missing.yaml", enable_real=True)

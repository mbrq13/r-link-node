import numpy as np

from r_link.backends.mujoco import MujocoBackend
from r_link.config import load_config
from r_link.contracts import JointCommand


def test_assets_load_and_backend_steps() -> None:
    config = load_config()
    backend = MujocoBackend(config)
    state = backend.state()
    assert state.q.shape == (5,)
    assert state.tcp_pose7.shape == (7,)
    assert backend.model.nu == 6
    assert np.allclose(state.q, config.robot.home_q_rad)

    next_state = backend.apply(
        JointCommand(
            timestamp_s=0.0,
            q_target=state.q,
            gripper_target=0.25,
        )
    )
    assert next_state.timestamp_s > state.timestamp_s
    assert 0.0 <= next_state.gripper_opening <= 1.0

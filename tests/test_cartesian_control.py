import numpy as np

from r_link.config import load_config
from r_link.contracts import RobotState
from r_link.control.cartesian import CartesianController


def state_at(position=(0.30, 0.0, 0.20)) -> RobotState:
    return RobotState(
        timestamp_s=0.0,
        q=np.zeros(5),
        dq=np.zeros(5),
        tcp_pose7=np.array([*position, 0.0, 0.0, 0.0, 1.0]),
        gripper_opening=0.5,
    )


def test_mapping_precision_hold_and_estop() -> None:
    config = load_config()
    controller = CartesianController(config)
    state = state_at()
    controller.initialize(state)

    normal = controller.consume(["w", "a", "r", "o"], state)
    assert np.all(normal.delta_position > 0)
    assert np.isclose(np.linalg.norm(normal.delta_position), 0.004)
    assert normal.gripper_target == 0.52

    precision = controller.consume(["t", "s"], state)
    assert precision.precision_mode
    assert np.isclose(precision.delta_position[0], -0.001)

    stopped = controller.consume(["esc", "w"], state)
    assert stopped.emergency_stop and not stopped.armed
    assert np.allclose(stopped.target_position, state.tcp_pose7[:3])

    ignored = controller.consume(["r"], state)
    assert np.allclose(ignored.delta_position, 0.0)
    rearmed = controller.consume(["n", "r"], state)
    assert rearmed.armed and not rearmed.emergency_stop
    assert np.isclose(rearmed.target_position[2], 0.201)


def test_workspace_is_clipped() -> None:
    config = load_config()
    controller = CartesianController(config)
    state = state_at(config.safety.workspace.maximum - 0.001)
    controller.initialize(state)
    command = controller.consume(["w"] * 10 + ["a"] * 10 + ["r"] * 10, state)
    assert np.all(command.target_position <= config.safety.workspace.maximum)
    state = state_at(config.safety.workspace.maximum)
    controller.initialize(state)
    command = controller.consume(["w", "a", "r"], state)
    assert np.allclose(command.target_position, config.safety.workspace.maximum)


def test_rearm_preserves_measured_pose_just_outside_workspace() -> None:
    config = load_config()
    outside = config.safety.workspace.minimum.copy()
    outside[2] -= 0.01
    controller = CartesianController(config, start_armed=False)
    state = state_at(outside)
    controller.initialize(state)

    rearmed = controller.consume(["n"], state)
    assert rearmed.armed
    assert np.allclose(rearmed.target_position, outside)
    assert np.allclose(rearmed.delta_position, 0.0)

    farther_out = controller.consume(["f"], state)
    assert np.isclose(farther_out.target_position[2], outside[2])
    inward = controller.consume(["r"], state)
    assert inward.target_position[2] > outside[2]


def test_orientation_increment_and_rejection() -> None:
    config = load_config()
    controller = CartesianController(config)
    state = state_at()
    controller.initialize(state)
    command = controller.consume(["u"], state)
    assert np.isclose(
        np.linalg.norm(command.delta_rotation_rad),
        np.deg2rad(config.motion.orientation_step_deg),
    )
    assert not np.allclose(command.target_orientation_xyzw, state.tcp_pose7[3:7])
    rejected = controller.reject(command, orientation=True)
    assert np.allclose(rejected.target_orientation_xyzw, state.tcp_pose7[3:7])
    assert np.allclose(rejected.delta_rotation_rad, 0.0)

import numpy as np

from r_link.config import load_config
from r_link.geometry import quaternion_multiply, rotvec_to_quaternion
from r_link.ik.dls_mujoco import MujocoDlsIK


def test_dls_reduces_cartesian_error_and_respects_rate_limit() -> None:
    config = load_config()
    solver = MujocoDlsIK(config)
    q = config.robot.home_q_rad.copy()
    pose = solver.forward_pose(q)
    start = pose[:3]
    orientation = pose[3:7]
    target = start + np.array([-0.015, 0.010, 0.012])
    initial_error = np.linalg.norm(target - start)
    max_delta = (
        config.robot.joint_velocity_limits_rad_s
        * config.ik.joint_speed_fraction_of_urdf_limit
        / config.control_rate_hz
    )
    result = None
    for _ in range(80):
        previous = q.copy()
        result = solver.solve(q, target, orientation, 1.0 / config.control_rate_hz)
        q = result.q
        assert np.all(np.abs(q - previous) <= max_delta + 1e-8)
        assert np.all(q >= solver.lower) and np.all(q <= solver.upper)
    assert result is not None
    assert result.error_m < initial_error * 0.1
    assert result.error_m < 1e-3


def test_target_assessment_rejects_inner_unreachable_point() -> None:
    config = load_config()
    solver = MujocoDlsIK(config)
    q = config.robot.home_q_rad.copy()
    orientation = solver.forward_pose(q)[3:7]
    assessment = solver.assess_target(q, np.array([0.08, 0.0, 0.05]), orientation)
    assert not assessment.position_reachable
    assert assessment.position_error_m > config.ik.reachability_position_tolerance_m


def test_position_only_motion_does_not_require_an_orientation_solution() -> None:
    config = load_config()
    solver = MujocoDlsIK(config)
    q = config.robot.home_q_rad.copy()
    pose = solver.forward_pose(q)
    target = pose[:3] + np.array([-0.010, 0.006, 0.004])
    incompatible_orientation = quaternion_multiply(
        rotvec_to_quaternion(np.array([np.pi, 0.0, 0.0])), pose[3:7]
    )

    for _ in range(100):
        result = solver.solve(
            q,
            target,
            incompatible_orientation,
            1.0 / config.control_rate_hz,
            enforce_orientation=False,
        )
        q = result.q

    assert result.error_m < 1e-3
    assert result.orientation_error_rad > np.deg2rad(5.0)
    assessment = solver.assess_target(
        q,
        target,
        incompatible_orientation,
        enforce_orientation=False,
    )
    assert assessment.position_reachable and assessment.orientation_reachable

import time
from types import SimpleNamespace

import numpy as np

from r_link.backends.lerobot_so100 import LerobotSO100Backend, goal_readback_mismatches
from r_link.contracts import JointCommand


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


def test_first_real_apply_reissues_verified_goal_after_torque_is_enabled() -> None:
    """The first goal must trigger motion only after the safe arming sequence."""

    events: list[str] = []

    class FakeBus:
        def __init__(self):
            self.goals: dict[str, float] = {}

        def sync_read(self, register, **_kwargs):
            events.append(f"read:{register}")
            if register == "Goal_Position":
                return self.goals.copy()
            if register == "Torque_Enable":
                return {"shoulder_pan": 1, "gripper": 1}
            raise AssertionError(f"unexpected register {register}")

        def enable_torque(self, **_kwargs):
            events.append("enable_torque")

    class FakeRobot:
        def __init__(self):
            self.bus = FakeBus()

        def send_action(self, action):
            events.append("send_action")
            self.bus.goals = {name.removesuffix(".pos"): value for name, value in action.items()}
            return action.copy()

    backend = object.__new__(LerobotSO100Backend)
    backend.app_config = SimpleNamespace(robot=SimpleNamespace(gripper_joint="gripper"))
    backend.motor_names = ["shoulder_pan"]
    backend.signs = np.array([1.0])
    backend.offsets_deg = np.array([0.0])
    backend.gripper_closed = 0.0
    backend.gripper_open = 100.0
    backend.torque_enable_retries = 0
    backend.robot = FakeRobot()
    backend._motion_armed = False
    backend._last_feedback_log_s = time.monotonic()
    backend._initialize_controllers_disarmed = lambda: events.append("initialize")
    expected_state = SimpleNamespace(q=np.zeros(1))
    backend.state = lambda: expected_state

    result = backend.apply(JointCommand(0.0, np.deg2rad([1.0]), 0.5))

    assert result is expected_state
    assert events.index("enable_torque") > events.index("send_action")
    assert events.count("send_action") == 2
    assert events.index("send_action", events.index("enable_torque") + 1) > events.index(
        "enable_torque"
    )

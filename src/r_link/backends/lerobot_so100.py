"""Guarded LeRobot follower backend for the physical SO-100.

This module is deliberately lazy-imported and requires two independent safety
switches: ``safety.real_backend_enabled`` in the main profile and the CLI flag
``--enable-real``. Hardware calibration remains owned by LeRobot.
"""

from __future__ import annotations

import logging
import time
from pathlib import Path

import numpy as np
import yaml

from r_link.config import AppConfig
from r_link.contracts import JointCommand, RobotState
from r_link.ik.dls_mujoco import MujocoDlsIK

log = logging.getLogger(__name__)


def _calibration_dir_from_config(raw: dict[str, object], config_path: Path) -> Path | None:
    """Resolve a LeRobot calibration directory relative to the real config.

    A calibration is specific to one assembled arm.  Keeping its location in
    the real-hardware configuration makes it impossible for the runtime to
    silently fall back to LeRobot's global cache or to another robot's file.
    """

    value = raw.get("calibration_dir")
    if value is None:
        return None
    if not isinstance(value, str) or not value.strip():
        raise ValueError("calibration_dir must be a non-empty path when provided")
    directory = Path(value).expanduser()
    if not directory.is_absolute():
        directory = config_path.parent / directory
    return directory.resolve()


def _joint_mapping_from_config(
    raw: dict[str, object], config_path: Path, *, joint_count: int = 5
) -> tuple[np.ndarray, np.ndarray]:
    """Load the physical-to-MJCF joint mapping, optionally from a device profile."""

    source = raw
    mapping_file = raw.get("mapping_file")
    if mapping_file is not None:
        if not isinstance(mapping_file, str) or not mapping_file.strip():
            raise ValueError("mapping_file must be a non-empty path when provided")
        path = Path(mapping_file).expanduser()
        if not path.is_absolute():
            path = config_path.parent / path
        path = path.resolve()
        if not path.is_file():
            raise FileNotFoundError(f"SO-ARM mapping profile does not exist: {path}")
        loaded = yaml.safe_load(path.read_text(encoding="utf-8"))
        if not isinstance(loaded, dict):
            raise TypeError(f"SO-ARM mapping profile must be a YAML mapping: {path}")
        source = loaded

    signs = np.asarray(source.get("joint_signs", [1] * joint_count), dtype=float)
    offsets_deg = np.asarray(source.get("joint_offsets_deg", [0] * joint_count), dtype=float)
    if signs.shape != (joint_count,) or offsets_deg.shape != (joint_count,) or np.any(signs == 0):
        raise ValueError(f"joint mapping must contain {joint_count} non-zero signs and offsets")
    return signs, offsets_deg


class LerobotSO100Backend:
    def __init__(
        self,
        app_config: AppConfig,
        real_config_path: str | Path,
        *,
        enable_real: bool,
    ) -> None:
        if not enable_real or not app_config.safety.real_backend_enabled:
            raise RuntimeError(
                "Real motion is locked. Set safety.real_backend_enabled=true in a reviewed "
                "profile and pass --enable-real after completing LeRobot calibration."
            )
        try:
            from lerobot.robots.so_follower import SO100Follower, SO100FollowerConfig
        except ImportError as exc:
            raise RuntimeError(
                "LeRobot SO-100 support is unavailable. Install with: uv sync --extra real"
            ) from exc

        path = Path(real_config_path).expanduser().resolve()
        raw = yaml.safe_load(path.read_text(encoding="utf-8"))
        if not isinstance(raw, dict):
            raise TypeError(f"Real robot configuration must be a YAML mapping: {path}")
        self.app_config = app_config
        self.motor_names = app_config.robot.arm_joints
        self.signs, self.offsets_deg = _joint_mapping_from_config(
            raw, path, joint_count=len(self.motor_names)
        )
        self.gripper_closed = float(raw.get("gripper_closed", 0.0))
        self.gripper_open = float(raw.get("gripper_open", 100.0))
        self.torque_enable_retries = int(raw.get("torque_enable_retries", 2))
        if self.torque_enable_retries < 0:
            raise ValueError("torque_enable_retries must be >= 0")
        config = SO100FollowerConfig(
            port=str(raw["port"]),
            id=str(raw.get("robot_id", "so100_follower")),
            use_degrees=bool(raw.get("use_degrees", True)),
            max_relative_target=float(raw.get("max_relative_target", 2.0)),
            calibration_dir=_calibration_dir_from_config(raw, path),
        )
        self.robot = SO100Follower(config)
        self._connect_disarmed()
        self.kinematics = MujocoDlsIK(app_config)
        self._previous_q: np.ndarray | None = None
        self._previous_time: float | None = None
        self._motion_armed = False

    def _connect_disarmed(self) -> None:
        """Open and validate the bus without changing motor controller state.

        LeRobot's ``SO100Follower.connect()`` calls ``configure()``. That
        routine disables/re-enables torque and changes acceleration settings;
        it does not first synchronise each motor's Goal_Position to its
        present position. An old target held by a servo can consequently
        produce a jump at connection. R//LINK owns a calibrated arm and must
        preserve its controller configuration, so it only performs LeRobot's
        bus handshake here. The first ``apply`` writes a bounded target before
        it enables torque.
        """

        bus = self.robot.bus
        try:
            bus.connect()
            if not self.robot.is_calibrated:
                raise RuntimeError(
                    "SO-ARM calibration in motor registers does not match the local calibration file; "
                    "refusing to enable motion"
                )
        except Exception:
            if bus.is_connected:
                bus.disconnect(disable_torque=False)
            raise
        log.info("SO-ARM bus connected disarmed; torque/controller configuration was not changed")

    def _observation(self) -> dict[str, float]:
        return self.robot.get_observation()

    def state(self) -> RobotState:
        observation = self._observation()
        measured_deg = np.array(
            [float(observation[f"{name}.pos"]) for name in self.motor_names], dtype=float
        )
        q = np.deg2rad(self.signs * measured_deg + self.offsets_deg)
        now = time.monotonic()
        if self._previous_q is None or self._previous_time is None:
            dq = np.zeros_like(q)
        else:
            dq = (q - self._previous_q) / max(now - self._previous_time, 1e-6)
        self._previous_q = q.copy()
        self._previous_time = now
        gripper_raw = float(observation[f"{self.app_config.robot.gripper_joint}.pos"])
        gripper = (gripper_raw - self.gripper_closed) / (self.gripper_open - self.gripper_closed)
        pose = self.kinematics.forward_pose(q)
        return RobotState(
            timestamp_s=now,
            q=q,
            dq=dq,
            tcp_pose7=pose,
            gripper_opening=gripper,
        )

    def apply(self, command: JointCommand) -> RobotState:
        model_deg = np.rad2deg(command.q_target)
        robot_deg = (model_deg - self.offsets_deg) / self.signs
        action = {f"{name}.pos": float(value) for name, value in zip(self.motor_names, robot_deg)}
        action[f"{self.app_config.robot.gripper_joint}.pos"] = float(
            self.gripper_closed + command.gripper_target * (self.gripper_open - self.gripper_closed)
        )
        sent_action = self.robot.send_action(action)
        written_goal = self.robot.bus.sync_read(
            "Goal_Position", normalize=True, num_retry=self.torque_enable_retries
        )
        mismatched_goals = {
            name: (float(sent_action[name]), float(written_goal[name]))
            for name in sent_action
            if not np.isclose(float(sent_action[name]), float(written_goal[name]), atol=0.15)
        }
        if mismatched_goals:
            raise ConnectionError(
                "SO-ARM Goal_Position readback does not match the target: " + repr(mismatched_goals)
            )
        log.info(
            "SO-ARM GOAL CONFIRMED targets=%s",
            {name: round(float(value), 3) for name, value in written_goal.items()},
        )
        # A goal is now in every servo before torque can be enabled. This is
        # intentionally after send_action: enabling torque first can execute a
        # stale Goal_Position that was stored by a previous application.
        if not self._motion_armed:
            # A single Feetech status packet can occasionally be lost even
            # though a preceding bus handshake/read succeeds. Targets are
            # already bounded and stored, so a small bounded retry is safe;
            # any persistent fault still propagates to the emergency stop.
            self.robot.bus.enable_torque(num_retry=self.torque_enable_retries)
            torque = self.robot.bus.sync_read(
                "Torque_Enable", normalize=False, num_retry=self.torque_enable_retries
            )
            disabled = [name for name, value in torque.items() if int(value) != 1]
            if disabled:
                raise ConnectionError(
                    "SO-ARM did not confirm torque enabled for " + ", ".join(disabled)
                )
            self._motion_armed = True
            log.info("SO-ARM TORQUE CONFIRMED enabled=%s", sorted(torque))
        log.info(
            "SO-ARM ACTION SENT model_deg=%s driver_targets_deg=%s sent=%s",
            np.round(model_deg, 3).tolist(),
            {name: round(value, 3) for name, value in action.items()},
            {name: round(float(value), 3) for name, value in sent_action.items()},
        )
        # Give the position servo a bounded interval to respond, then expose
        # measured tracking rather than inferring physical movement from a
        # successful serial write.
        time.sleep(0.15)
        actuator_feedback = {
            register: self.robot.bus.sync_read(
                register, normalize=False, num_retry=self.torque_enable_retries
            )
            for register in (
                "Torque_Enable",
                "Goal_Position",
                "Present_Position",
                "Present_Current",
                "Present_Load",
                "Present_Voltage",
                "Status",
                "Moving",
            )
        }
        log.info(
            "SO-ARM ACTUATOR FEEDBACK shoulder_pan=%s",
            {
                register: int(values["shoulder_pan"])
                for register, values in actuator_feedback.items()
            },
        )
        result = self.state()
        log.info("SO-ARM ACTION FEEDBACK model_deg=%s", np.round(np.rad2deg(result.q), 3).tolist())
        return result

    def close(self) -> None:
        self.robot.disconnect()

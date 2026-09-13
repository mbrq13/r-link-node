"""MuJoCo physics backend for the vendored SO-101/SO-100 model."""

from __future__ import annotations

import time

import mujoco
import numpy as np

from r_link.config import AppConfig
from r_link.contracts import JointCommand, RobotState


class MujocoBackend:
    def __init__(self, config: AppConfig) -> None:
        self.config = config
        if not config.robot.scene.exists():
            raise FileNotFoundError(f"MuJoCo scene not found: {config.robot.scene}")
        self.model = mujoco.MjModel.from_xml_path(str(config.robot.scene))
        self.data = mujoco.MjData(self.model)
        self.arm_qpos_adr = np.array(
            [int(self.model.joint(name).qposadr[0]) for name in config.robot.arm_joints], dtype=int
        )
        self.arm_dof_adr = np.array(
            [int(self.model.joint(name).dofadr[0]) for name in config.robot.arm_joints], dtype=int
        )
        self.arm_actuator_ids = np.array(
            [self._actuator_id(name) for name in config.robot.arm_joints], dtype=int
        )
        self.gripper_qpos_adr = int(self.model.joint(config.robot.gripper_joint).qposadr[0])
        self.gripper_dof_adr = int(self.model.joint(config.robot.gripper_joint).dofadr[0])
        self.gripper_actuator_id = self._actuator_id(config.robot.gripper_joint)
        self.tcp_site_id = self._site_id(config.robot.tcp_site)
        self.target_body_id = self._body_id(config.robot.target_body)
        self.target_mocap_id = int(self.model.body_mocapid[self.target_body_id])
        if self.target_mocap_id < 0:
            raise ValueError(f"target body {config.robot.target_body!r} is not a mocap body")
        rejected_body_id = self._body_id(config.robot.rejected_target_body)
        self.rejected_target_mocap_id = int(self.model.body_mocapid[rejected_body_id])
        if self.rejected_target_mocap_id < 0:
            raise ValueError(
                f"rejected target body {config.robot.rejected_target_body!r} is not mocap"
            )

        self.joint_lower = self.model.jnt_range[
            [int(self.model.joint(name).id) for name in config.robot.arm_joints], 0
        ].copy()
        self.joint_upper = self.model.jnt_range[
            [int(self.model.joint(name).id) for name in config.robot.arm_joints], 1
        ].copy()
        self.control_substeps = max(
            1, round(1.0 / (config.control_rate_hz * self.model.opt.timestep))
        )
        self.reset()

    def _actuator_id(self, name: str) -> int:
        value = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
        if value < 0:
            raise ValueError(f"actuator not found: {name}")
        return int(value)

    def _site_id(self, name: str) -> int:
        value = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, name)
        if value < 0:
            raise ValueError(f"site not found: {name}")
        return int(value)

    def _body_id(self, name: str) -> int:
        value = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, name)
        if value < 0:
            raise ValueError(f"body not found: {name}")
        return int(value)

    @property
    def gripper_range(self) -> np.ndarray:
        return self.model.jnt_range[int(self.model.joint(self.config.robot.gripper_joint).id)]

    def reset(self) -> RobotState:
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[self.arm_qpos_adr] = self.config.robot.home_q_rad
        gripper_q = self.gripper_fraction_to_q(self.config.robot.home_gripper_fraction)
        self.data.qpos[self.gripper_qpos_adr] = gripper_q
        self.data.ctrl[self.arm_actuator_ids] = self.config.robot.home_q_rad
        self.data.ctrl[self.gripper_actuator_id] = gripper_q
        mujoco.mj_forward(self.model, self.data)
        state = self.state()
        self.set_target_marker(state.tcp_pose7[:3], state.tcp_pose7[3:7])
        self.hide_rejected_target()
        return state

    def gripper_fraction_to_q(self, fraction: float) -> float:
        lower, upper = self.gripper_range
        return float(lower + np.clip(fraction, 0.0, 1.0) * (upper - lower))

    def gripper_q_to_fraction(self, value: float) -> float:
        lower, upper = self.gripper_range
        return float(np.clip((value - lower) / (upper - lower), 0.0, 1.0))

    def state(self) -> RobotState:
        quaternion_wxyz = np.empty(4, dtype=np.float64)
        mujoco.mju_mat2Quat(quaternion_wxyz, self.data.site_xmat[self.tcp_site_id])
        pose7 = np.concatenate(
            (
                self.data.site_xpos[self.tcp_site_id].copy(),
                quaternion_wxyz[[1, 2, 3, 0]],
            )
        )
        return RobotState(
            timestamp_s=float(self.data.time),
            q=self.data.qpos[self.arm_qpos_adr].copy(),
            dq=self.data.qvel[self.arm_dof_adr].copy(),
            tcp_pose7=pose7,
            gripper_opening=self.gripper_q_to_fraction(
                float(self.data.qpos[self.gripper_qpos_adr])
            ),
        )

    def set_target_marker(
        self, target_position: np.ndarray, target_orientation_xyzw: np.ndarray
    ) -> None:
        self.data.mocap_pos[self.target_mocap_id] = np.asarray(target_position, dtype=float)
        xyzw = np.asarray(target_orientation_xyzw, dtype=float)
        self.data.mocap_quat[self.target_mocap_id] = xyzw[[3, 0, 1, 2]]

    def show_rejected_target(self, target_position: np.ndarray) -> None:
        self.data.mocap_pos[self.rejected_target_mocap_id] = np.asarray(
            target_position, dtype=float
        )

    def hide_rejected_target(self) -> None:
        self.data.mocap_pos[self.rejected_target_mocap_id] = np.array([0.0, 0.0, -10.0])

    def apply(self, command: JointCommand) -> RobotState:
        if command.q_target.shape != (len(self.arm_actuator_ids),):
            raise ValueError("joint command size does not match SO arm")
        self.data.ctrl[self.arm_actuator_ids] = command.q_target
        self.data.ctrl[self.gripper_actuator_id] = self.gripper_fraction_to_q(
            command.gripper_target
        )
        for _ in range(self.control_substeps):
            mujoco.mj_step(self.model, self.data)
        return self.state()

    def close(self) -> None:
        return None

    def realtime_sleep(self, started_at: float) -> None:
        period = 1.0 / self.config.control_rate_hz
        remaining = period - (time.monotonic() - started_at)
        if remaining > 0:
            time.sleep(remaining)

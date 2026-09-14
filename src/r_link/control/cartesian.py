"""Convert keyboard events into bounded Cartesian and gripper targets."""

from __future__ import annotations

import time

import numpy as np

from r_link.config import AppConfig
from r_link.contracts import CartesianCommand, RobotState
from r_link.geometry import (
    quaternion_error_rotvec,
    quaternion_multiply,
    rotvec_to_quaternion,
)


class CartesianController:
    def __init__(self, config: AppConfig, *, start_armed: bool = True) -> None:
        self.config = config
        self.armed = bool(start_armed)
        self.emergency_stop = False
        self.precision_mode = False
        self.quit_requested = False
        self.target_position: np.ndarray | None = None
        self.target_orientation: np.ndarray | None = None
        self.gripper_target = config.robot.home_gripper_fraction
        self.home_position: np.ndarray | None = None
        self.home_orientation: np.ndarray | None = None

    def initialize(self, state: RobotState) -> None:
        self.target_position = state.tcp_pose7[:3].copy()
        self.target_orientation = state.tcp_pose7[3:7].copy()
        self.home_position = state.tcp_pose7[:3].copy()
        self.home_orientation = state.tcp_pose7[3:7].copy()
        self.gripper_target = state.gripper_opening

    def _ensure_initialized(self, state: RobotState) -> None:
        if self.target_position is None:
            self.initialize(state)

    def consume(self, keys: list[str], state: RobotState) -> CartesianCommand:
        self._ensure_initialized(state)
        assert self.target_position is not None
        assert self.target_orientation is not None
        assert self.home_position is not None
        assert self.home_orientation is not None

        keymap = self.config.keyboard
        previous = self.target_position.copy()
        previous_orientation = self.target_orientation.copy()
        previous_gripper = self.gripper_target
        step = (
            self.config.motion.precision_tcp_step_m
            if self.precision_mode
            else self.config.motion.tcp_step_m
        )
        gripper_step = (
            self.config.motion.precision_gripper_step_fraction
            if self.precision_mode
            else self.config.motion.gripper_step_fraction
        )
        orientation_step = np.deg2rad(
            self.config.motion.precision_orientation_step_deg
            if self.precision_mode
            else self.config.motion.orientation_step_deg
        )
        requested_rotation = np.zeros(3)

        for key in keys:
            key = key.lower()
            if key == keymap["emergency_stop"]:
                self.emergency_stop = True
                self.armed = False
                self.target_position = state.tcp_pose7[:3].copy()
                self.target_orientation = state.tcp_pose7[3:7].copy()
                self.gripper_target = state.gripper_opening
                previous = self.target_position.copy()
                previous_orientation = self.target_orientation.copy()
                previous_gripper = self.gripper_target
                continue
            if key == keymap["rearm"]:
                self.emergency_stop = False
                self.armed = True
                self.target_position = state.tcp_pose7[:3].copy()
                self.target_orientation = state.tcp_pose7[3:7].copy()
                self.gripper_target = state.gripper_opening
                previous = self.target_position.copy()
                previous_orientation = self.target_orientation.copy()
                previous_gripper = self.gripper_target
                continue
            if key == keymap["hold"]:
                if not self.emergency_stop:
                    self.armed = not self.armed
                    self.target_position = state.tcp_pose7[:3].copy()
                    self.target_orientation = state.tcp_pose7[3:7].copy()
                    self.gripper_target = state.gripper_opening
                    previous = self.target_position.copy()
                    previous_orientation = self.target_orientation.copy()
                    previous_gripper = self.gripper_target
                continue
            if key == keymap["precision_toggle"]:
                self.precision_mode = not self.precision_mode
                step = (
                    self.config.motion.precision_tcp_step_m
                    if self.precision_mode
                    else self.config.motion.tcp_step_m
                )
                gripper_step = (
                    self.config.motion.precision_gripper_step_fraction
                    if self.precision_mode
                    else self.config.motion.gripper_step_fraction
                )
                orientation_step = np.deg2rad(
                    self.config.motion.precision_orientation_step_deg
                    if self.precision_mode
                    else self.config.motion.orientation_step_deg
                )
                continue
            if key == keymap["quit"]:
                self.quit_requested = True
                continue
            if key == keymap["home"] and self.armed:
                self.target_position = self.home_position.copy()
                self.target_orientation = self.home_orientation.copy()
                self.gripper_target = self.config.robot.home_gripper_fraction
                continue
            if not self.armed or self.emergency_stop:
                continue

            directions = {
                keymap["x_positive"]: np.array([step, 0.0, 0.0]),
                keymap["x_negative"]: np.array([-step, 0.0, 0.0]),
                keymap["y_positive"]: np.array([0.0, step, 0.0]),
                keymap["y_negative"]: np.array([0.0, -step, 0.0]),
                keymap["z_positive"]: np.array([0.0, 0.0, step]),
                keymap["z_negative"]: np.array([0.0, 0.0, -step]),
            }
            rotations = {
                keymap["roll_positive"]: np.array([orientation_step, 0.0, 0.0]),
                keymap["roll_negative"]: np.array([-orientation_step, 0.0, 0.0]),
                keymap["pitch_positive"]: np.array([0.0, orientation_step, 0.0]),
                keymap["pitch_negative"]: np.array([0.0, -orientation_step, 0.0]),
                keymap["yaw_positive"]: np.array([0.0, 0.0, orientation_step]),
                keymap["yaw_negative"]: np.array([0.0, 0.0, -orientation_step]),
            }
            if key in directions:
                self.target_position += directions[key]
            elif key in rotations:
                requested_rotation += rotations[key]
            elif key == keymap["gripper_open"]:
                self.gripper_target += gripper_step
            elif key == keymap["gripper_close"]:
                self.gripper_target -= gripper_step

        requested_delta = self.target_position - previous
        max_step = min(
            self.config.motion.max_tcp_step_m,
            self.config.motion.max_tcp_speed_m_s / self.config.control_rate_hz,
        )
        if self.precision_mode:
            max_step = min(max_step, self.config.motion.precision_tcp_step_m)
        delta_norm = float(np.linalg.norm(requested_delta))
        if delta_norm > max_step:
            requested_delta *= max_step / delta_norm
        self.target_position = previous + requested_delta

        if np.linalg.norm(requested_rotation) > 0.0:
            self.target_orientation = quaternion_multiply(
                rotvec_to_quaternion(requested_rotation), self.target_orientation
            )
        actual_rotation = quaternion_error_rotvec(self.target_orientation, previous_orientation)
        max_orientation_step = np.deg2rad(
            self.config.motion.max_orientation_speed_deg_s / self.config.control_rate_hz
        )
        if self.precision_mode:
            max_orientation_step = min(
                max_orientation_step,
                np.deg2rad(self.config.motion.precision_orientation_step_deg),
            )
        rotation_norm = float(np.linalg.norm(actual_rotation))
        if rotation_norm > max_orientation_step:
            actual_rotation *= max_orientation_step / rotation_norm
            self.target_orientation = quaternion_multiply(
                rotvec_to_quaternion(actual_rotation), previous_orientation
            )

        max_gripper_step = min(
            self.config.motion.max_gripper_speed_fraction_s / self.config.control_rate_hz,
            gripper_step,
        )
        self.gripper_target = float(
            np.clip(
                self.gripper_target,
                previous_gripper - max_gripper_step,
                previous_gripper + max_gripper_step,
            )
        )
        workspace = self.config.safety.workspace
        # A physical calibration can legitimately start a few millimetres
        # outside the conservative workspace envelope.  Never snap that
        # measured pose onto a boundary when the operator rearms/HOLDs: doing
        # so creates an unintended first movement.  Instead, extend the
        # admissible interval to include the current target and only reject a
        # command that moves farther out of the configured workspace.
        lower = np.minimum(workspace.minimum, previous)
        upper = np.maximum(workspace.maximum, previous)
        self.target_position = np.clip(self.target_position, lower, upper)
        self.gripper_target = float(np.clip(self.gripper_target, 0.0, 1.0))
        return CartesianCommand(
            timestamp_s=time.monotonic(),
            target_position=self.target_position,
            delta_position=self.target_position - previous,
            target_orientation_xyzw=self.target_orientation,
            delta_rotation_rad=actual_rotation,
            gripper_target=self.gripper_target,
            armed=self.armed,
            emergency_stop=self.emergency_stop,
            precision_mode=self.precision_mode,
        )

    def reject(
        self,
        command: CartesianCommand,
        *,
        position: bool = False,
        orientation: bool = False,
    ) -> CartesianCommand:
        """Roll back infeasible components while retaining valid simultaneous input."""

        assert self.target_position is not None
        assert self.target_orientation is not None
        delta_position = command.delta_position.copy()
        delta_rotation = command.delta_rotation_rad.copy()
        if position:
            self.target_position = command.target_position - command.delta_position
            delta_position.fill(0.0)
        if orientation:
            self.target_orientation = quaternion_multiply(
                rotvec_to_quaternion(-command.delta_rotation_rad),
                command.target_orientation_xyzw,
            )
            delta_rotation.fill(0.0)
        return CartesianCommand(
            timestamp_s=time.monotonic(),
            target_position=self.target_position,
            delta_position=delta_position,
            target_orientation_xyzw=self.target_orientation,
            delta_rotation_rad=delta_rotation,
            gripper_target=self.gripper_target,
            armed=self.armed,
            emergency_stop=self.emergency_stop,
            precision_mode=self.precision_mode,
        )

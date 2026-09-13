"""Simple, inspectable CSV recorder for simulation and hardware debugging."""

from __future__ import annotations

import csv
from pathlib import Path

from r_link.contracts import CartesianCommand, IKResult, RobotState


class EpisodeRecorder:
    def __init__(self, output: str | Path | None, joint_names: tuple[str, ...]) -> None:
        self.path = Path(output).expanduser().resolve() if output else None
        self.joint_names = joint_names
        self._file = None
        self._writer = None
        self.rows = 0
        if self.path is not None:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            self._file = self.path.open("w", newline="", encoding="utf-8")
            fieldnames = [
                "sim_time_s",
                "keys",
                "armed",
                "emergency_stop",
                "precision_mode",
                "position_rejected",
                "orientation_rejected",
                "target_x",
                "target_y",
                "target_z",
                "target_qx",
                "target_qy",
                "target_qz",
                "target_qw",
                "tcp_x",
                "tcp_y",
                "tcp_z",
                "tcp_qx",
                "tcp_qy",
                "tcp_qz",
                "tcp_qw",
                "ik_error_m",
                "orientation_error_rad",
                "ik_iterations",
                "sigma_min",
                "gripper_target",
                "gripper_measured",
            ]
            fieldnames.extend(f"q_{name}" for name in joint_names)
            fieldnames.extend(f"dq_{name}" for name in joint_names)
            self._writer = csv.DictWriter(self._file, fieldnames=fieldnames)
            self._writer.writeheader()

    def append(
        self,
        state: RobotState,
        command: CartesianCommand,
        ik: IKResult,
        keys: list[str],
        *,
        position_rejected: bool = False,
        orientation_rejected: bool = False,
    ) -> None:
        if self._writer is None:
            return
        row = {
            "sim_time_s": state.timestamp_s,
            "keys": "+".join(keys),
            "armed": int(command.armed),
            "emergency_stop": int(command.emergency_stop),
            "precision_mode": int(command.precision_mode),
            "position_rejected": int(position_rejected),
            "orientation_rejected": int(orientation_rejected),
            "target_x": command.target_position[0],
            "target_y": command.target_position[1],
            "target_z": command.target_position[2],
            "target_qx": command.target_orientation_xyzw[0],
            "target_qy": command.target_orientation_xyzw[1],
            "target_qz": command.target_orientation_xyzw[2],
            "target_qw": command.target_orientation_xyzw[3],
            "tcp_x": state.tcp_pose7[0],
            "tcp_y": state.tcp_pose7[1],
            "tcp_z": state.tcp_pose7[2],
            "tcp_qx": state.tcp_pose7[3],
            "tcp_qy": state.tcp_pose7[4],
            "tcp_qz": state.tcp_pose7[5],
            "tcp_qw": state.tcp_pose7[6],
            "ik_error_m": ik.error_m,
            "orientation_error_rad": ik.orientation_error_rad,
            "ik_iterations": ik.iterations,
            "sigma_min": ik.sigma_min,
            "gripper_target": command.gripper_target,
            "gripper_measured": state.gripper_opening,
        }
        row.update({f"q_{name}": value for name, value in zip(self.joint_names, state.q)})
        row.update({f"dq_{name}": value for name, value in zip(self.joint_names, state.dq)})
        self._writer.writerow(row)
        self.rows += 1

    def close(self) -> None:
        if self._file is not None:
            self._file.flush()
            self._file.close()
            self._file = None

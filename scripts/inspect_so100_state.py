"""Read the calibrated SO-100 state without changing motor registers.

This deliberately uses the Feetech bus directly rather than
``SO100Follower.connect()``. The latter applies controller settings, whereas
this tool performs only the serial handshake and ``Present_Position`` reads.
It never enables/disables torque, configures motors, or sends a target.
"""

from __future__ import annotations

import argparse
import json
import time
from datetime import UTC, datetime
from pathlib import Path

import numpy as np
import yaml

from r_link.backends.lerobot_so100 import _calibration_dir_from_config, _joint_mapping_from_config
from r_link.config import load_config
from r_link.ik.dls_mujoco import MujocoDlsIK


def parser() -> argparse.ArgumentParser:
    result = argparse.ArgumentParser(description=__doc__)
    result.add_argument(
        "--real-config",
        type=Path,
        default=Path("configs/so100_real.yaml"),
        help="Local SO-100 configuration containing port, robot_id and calibration_dir.",
    )
    result.add_argument(
        "--teleop-config",
        type=Path,
        default=Path("configs/teleop_so100.yaml"),
        help="R//LINK kinematic model used only to display the inferred TCP.",
    )
    result.add_argument(
        "--viewer",
        action="store_true",
        help="Mirror readings in a MuJoCo window; this still never commands physical motors.",
    )
    result.add_argument(
        "--write-snapshot",
        type=Path,
        help="Write this read-only encoder/calibrated-position snapshot for visual alignment.",
    )
    result.add_argument(
        "--control-registers",
        action="store_true",
        help=(
            "Also read torque, stored goal, voltage and temperature registers. "
            "This remains read-only."
        ),
    )
    return result


def main(argv: list[str] | None = None) -> int:
    args = parser().parse_args(argv)
    real_path = args.real_config.expanduser().resolve()
    if not real_path.is_file():
        raise SystemExit(f"Missing real configuration: {real_path}")
    raw = yaml.safe_load(real_path.read_text(encoding="utf-8"))
    if not isinstance(raw, dict):
        raise SystemExit(f"Real configuration must be a YAML mapping: {real_path}")
    calibration_dir = _calibration_dir_from_config(raw, real_path)
    robot_id = str(raw.get("robot_id", "so100_follower"))
    if calibration_dir is None:
        raise SystemExit("real configuration must set calibration_dir")
    calibration_file = calibration_dir / f"{robot_id}.json"
    if not calibration_file.is_file():
        raise SystemExit(f"Missing LeRobot calibration file: {calibration_file}")

    try:
        from lerobot.robots.so_follower import SO100Follower, SO100FollowerConfig
    except ImportError as exc:
        raise SystemExit("Install hardware support with: uv sync --extra real") from exc

    robot = SO100Follower(
        SO100FollowerConfig(
            port=str(raw["port"]),
            id=robot_id,
            calibration_dir=calibration_dir,
            use_degrees=bool(raw.get("use_degrees", True)),
        )
    )
    app_config = load_config(args.teleop_config)
    signs, offsets_deg = _joint_mapping_from_config(
        raw, real_path, joint_count=len(app_config.robot.arm_joints)
    )

    def map_arm_state(calibrated: dict[str, float]) -> tuple[np.ndarray, float]:
        measured_deg = np.asarray(
            [calibrated[name] for name in app_config.robot.arm_joints], dtype=float
        )
        q_rad = np.deg2rad(signs * measured_deg + offsets_deg)
        gripper_open = float(
            (calibrated[app_config.robot.gripper_joint] - float(raw.get("gripper_closed", 0.0)))
            / (float(raw.get("gripper_open", 100.0)) - float(raw.get("gripper_closed", 0.0)))
        )
        return q_rad, float(np.clip(gripper_open, 0.0, 1.0))

    bus = robot.bus
    try:
        # Bus-level connection performs pings only. Do not call robot.connect().
        bus.connect()
        encoder = bus.sync_read("Present_Position", normalize=False, num_retry=2)
        calibrated = bus.sync_read("Present_Position", normalize=True, num_retry=2)
        q_rad, gripper_open = map_arm_state(calibrated)
        tcp = MujocoDlsIK(app_config).forward_pose(q_rad)

        print(f"Read-only state for {robot_id} on {raw['port']}")
        print("No motor registers or targets were written.")
        for name in (*app_config.robot.arm_joints, app_config.robot.gripper_joint):
            unit = "deg" if name != app_config.robot.gripper_joint else "% open"
            print(
                f"{name:14s} encoder={encoder[name]:4d} calibrated={calibrated[name]:8.3f} {unit}"
            )
        print("Model joints (deg):", ", ".join(f"{value:.2f}" for value in np.rad2deg(q_rad)))
        print("Inferred TCP (m):", ", ".join(f"{value:.4f}" for value in tcp[:3]))

        if args.control_registers:
            torque = bus.sync_read("Torque_Enable", normalize=False, num_retry=2)
            goal = bus.sync_read("Goal_Position", normalize=False, num_retry=2)
            voltage = bus.sync_read("Present_Voltage", normalize=False, num_retry=2)
            temperature = bus.sync_read("Present_Temperature", normalize=False, num_retry=2)
            diagnostics = {
                register: bus.sync_read(register, normalize=False, num_retry=2)
                for register in (
                    "Operating_Mode",
                    "Lock",
                    "Max_Torque_Limit",
                    "Torque_Limit",
                    "Goal_Velocity",
                    "Acceleration",
                    "P_Coefficient",
                    "I_Coefficient",
                    "D_Coefficient",
                    "Present_Load",
                    "Present_Velocity",
                    "Status",
                    "Moving",
                )
            }
            print("\nRead-only controller registers (raw encoder units; voltage is tenths of V):")
            print("motor          torque  goal  present  voltage  temperature")
            for name in (*app_config.robot.arm_joints, app_config.robot.gripper_joint):
                print(
                    f"{name:14s} {int(torque[name]):6d} {int(goal[name]):5d} "
                    f"{int(encoder[name]):8d} {int(voltage[name]):7d} {int(temperature[name]):12d}"
                )
            print(
                "\nController diagnostics (all values are raw; Operating_Mode=0 means position mode):"
            )
            print(
                "motor          mode lock max_torque torque_limit velocity acceleration pid(P,I,D) load vel status moving"
            )
            for name in (*app_config.robot.arm_joints, app_config.robot.gripper_joint):
                print(
                    f"{name:14s} {int(diagnostics['Operating_Mode'][name]):4d} "
                    f"{int(diagnostics['Lock'][name]):4d} "
                    f"{int(diagnostics['Max_Torque_Limit'][name]):10d} "
                    f"{int(diagnostics['Torque_Limit'][name]):12d} "
                    f"{int(diagnostics['Goal_Velocity'][name]):8d} "
                    f"{int(diagnostics['Acceleration'][name]):12d} "
                    f"({int(diagnostics['P_Coefficient'][name])},"
                    f"{int(diagnostics['I_Coefficient'][name])},"
                    f"{int(diagnostics['D_Coefficient'][name])}) "
                    f"{int(diagnostics['Present_Load'][name]):4d} "
                    f"{int(diagnostics['Present_Velocity'][name]):3d} "
                    f"{int(diagnostics['Status'][name]):6d} "
                    f"{int(diagnostics['Moving'][name]):6d}"
                )

        if args.write_snapshot is not None:
            snapshot_path = args.write_snapshot.expanduser().resolve()
            snapshot_path.parent.mkdir(parents=True, exist_ok=True)
            snapshot = {
                "schema_version": 1,
                "robot_id": robot_id,
                "captured_at_utc": datetime.now(UTC).isoformat(),
                "encoder": {name: int(value) for name, value in encoder.items()},
                "calibrated_degrees": {name: float(value) for name, value in calibrated.items()},
            }
            snapshot_path.write_text(json.dumps(snapshot, indent=2) + "\n", encoding="utf-8")
            print(f"Read-only snapshot written: {snapshot_path}")

        if args.viewer:
            import mujoco
            import mujoco.viewer

            from r_link.backends.mujoco import MujocoBackend

            backend = MujocoBackend(app_config)
            print("Read-only MuJoCo mirror open. Close its window to stop.")
            with mujoco.viewer.launch_passive(backend.model, backend.data) as viewer:
                while viewer.is_running():
                    calibrated = bus.sync_read("Present_Position", normalize=True, num_retry=2)
                    q_rad, gripper_open = map_arm_state(calibrated)
                    backend.data.qpos[backend.arm_qpos_adr] = q_rad
                    backend.data.qpos[backend.gripper_qpos_adr] = backend.gripper_fraction_to_q(
                        gripper_open
                    )
                    backend.data.qvel[:] = 0.0
                    mujoco.mj_forward(backend.model, backend.data)
                    viewer.sync()
                    time.sleep(1.0 / app_config.control_rate_hz)
    finally:
        if bus.is_connected:
            # Leave torque untouched: this is an observation-only utility.
            bus.disconnect(disable_torque=False)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

"""Preview an SO-100 joint command using only calibrated position reads.

This utility never calls ``SO100Follower.connect()`` or ``send_action()``.
It opens the Feetech bus to read ``Present_Position`` once, then reconstructs
the exact calibrated degrees that ``LerobotSO100Backend.apply`` would give to
every arm motor for one finite R//LINK joint step.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
import yaml

from r_link.backends.lerobot_so100 import _calibration_dir_from_config, _joint_mapping_from_config
from r_link.config import load_config
from r_link.cube.commissioning import preview_single_joint_command


def parser() -> argparse.ArgumentParser:
    result = argparse.ArgumentParser(description=__doc__)
    result.add_argument("--real-config", type=Path, default=Path("configs/so100_real.yaml"))
    result.add_argument("--teleop-config", type=Path, default=Path("configs/teleop_so100.yaml"))
    result.add_argument("--joint", type=int, required=True, help="R//LINK arm joint index (1..5).")
    result.add_argument("--direction", type=int, choices=(-1, 1), required=True)
    result.add_argument("--step-deg", type=float, default=0.25)
    return result


def main(argv: list[str] | None = None) -> int:
    args = parser().parse_args(argv)
    real_path = args.real_config.expanduser().resolve()
    raw = yaml.safe_load(real_path.read_text(encoding="utf-8"))
    if not isinstance(raw, dict):
        raise SystemExit(f"Real configuration must be a YAML mapping: {real_path}")

    app_config = load_config(args.teleop_config)
    names = app_config.robot.arm_joints
    if not 1 <= args.joint <= len(names):
        raise SystemExit(f"--joint must be in 1..{len(names)}")
    calibration_dir = _calibration_dir_from_config(raw, real_path)
    if calibration_dir is None:
        raise SystemExit("real configuration must set calibration_dir")

    try:
        from lerobot.robots.so_follower import SO100Follower, SO100FollowerConfig
    except ImportError as exc:
        raise SystemExit("Install hardware support with: uv sync --extra real") from exc

    robot_id = str(raw.get("robot_id", "so100_follower"))
    robot = SO100Follower(
        SO100FollowerConfig(
            port=str(raw["port"]),
            id=robot_id,
            calibration_dir=calibration_dir,
            use_degrees=bool(raw.get("use_degrees", True)),
        )
    )
    signs, offsets_deg = _joint_mapping_from_config(raw, real_path, joint_count=len(names))
    bus = robot.bus
    try:
        # Pings + a Present_Position read only. Never call robot.connect().
        bus.connect()
        calibrated = bus.sync_read("Present_Position", normalize=True, num_retry=2)
    finally:
        if bus.is_connected:
            bus.disconnect(disable_torque=False)

    current_driver_deg = np.asarray([calibrated[name] for name in names], dtype=float)
    preview = preview_single_joint_command(
        current_driver_deg=current_driver_deg,
        signs=signs,
        offsets_deg=offsets_deg,
        joint_index=args.joint - 1,
        direction=args.direction,
        step_deg=args.step_deg,
    )
    print(f"Read-only preview for {robot_id} on {raw['port']}")
    print("No target, torque, or EEPROM register was written.")
    print(
        f"Requested R//LINK command: joint {args.joint} ({names[args.joint - 1]}), "
        f"direction {args.direction:+d}, step {args.step_deg:.3f} deg"
    )
    print(
        "\narm joint       current model  target model  current driver  target driver  driver delta"
    )
    for name, model, target_model, current, target_driver, delta in zip(
        names,
        preview.current_model_deg,
        preview.target_model_deg,
        current_driver_deg,
        preview.target_driver_deg,
        preview.driver_delta_deg,
        strict=True,
    ):
        print(
            f"{name:14s} {model:13.3f} {target_model:13.3f} {current:14.3f} "
            f"{target_driver:14.3f} {delta:+12.3f}"
        )
    expected = np.zeros(len(names))
    expected[args.joint - 1] = args.direction * args.step_deg / signs[args.joint - 1]
    if not np.allclose(preview.driver_delta_deg, expected, atol=1e-9):
        raise SystemExit("Preview mapping invariant failed; do not command the robot.")
    print("\nInvariant passed: exactly one arm motor would receive the requested mapped delta.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

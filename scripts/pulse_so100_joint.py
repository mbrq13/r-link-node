"""Perform one bounded, self-verifying SO-100 joint pulse.

Unlike the normal teleoperation backend, this commissioning utility enables
torque on exactly one selected arm motor. It writes and verifies the target
before torque is enabled, records feedback after a short wait, then always
disables torque again. It is intended to isolate actuator health from the web
interface, IK and multi-joint control.
"""

from __future__ import annotations

import argparse
import time
from pathlib import Path
from typing import Any

import yaml

from r_link.backends.lerobot_so100 import (
    _calibration_dir_from_config,
    configure_so100_position_controllers,
)
from r_link.config import load_config


def parser() -> argparse.ArgumentParser:
    result = argparse.ArgumentParser(description=__doc__)
    result.add_argument("--real-config", type=Path, default=Path("configs/so100_real.yaml"))
    result.add_argument("--teleop-config", type=Path, default=Path("configs/teleop_so100.yaml"))
    result.add_argument("--joint", type=int, required=True, help="Arm joint index (1..5).")
    result.add_argument(
        "--delta-deg",
        type=float,
        required=True,
        help="Signed calibrated-degree pulse; magnitude is limited to 2 degrees.",
    )
    result.add_argument(
        "--settle-s",
        type=float,
        default=0.5,
        help="Feedback delay after torque is enabled (default: 0.5).",
    )
    return result


def _degree_limits(calibration: Any, resolution: int) -> tuple[float, float]:
    range_min = int(calibration.range_min)
    range_max = int(calibration.range_max)
    midpoint = (range_min + range_max) / 2
    return (
        (range_min - midpoint) * 360 / (resolution - 1),
        (range_max - midpoint) * 360 / (resolution - 1),
    )


def main(argv: list[str] | None = None) -> int:
    args = parser().parse_args(argv)
    if not 0 < abs(args.delta_deg) <= 2.0:
        raise SystemExit("--delta-deg must be non-zero and no larger than 2 degrees")
    if not 0 < args.settle_s <= 2.0:
        raise SystemExit("--settle-s must be in (0, 2]")

    real_path = args.real_config.expanduser().resolve()
    raw = yaml.safe_load(real_path.read_text(encoding="utf-8"))
    if not isinstance(raw, dict):
        raise SystemExit(f"Real configuration must be a YAML mapping: {real_path}")
    app_config = load_config(args.teleop_config)
    names = app_config.robot.arm_joints
    if not 1 <= args.joint <= len(names):
        raise SystemExit(f"--joint must be in 1..{len(names)}")
    name = names[args.joint - 1]
    calibration_dir = _calibration_dir_from_config(raw, real_path)
    if calibration_dir is None:
        raise SystemExit("real configuration must set calibration_dir")

    try:
        from lerobot.robots.so_follower import SO100Follower, SO100FollowerConfig
    except ImportError as exc:
        raise SystemExit("Install hardware support with: uv sync --extra real") from exc

    robot = SO100Follower(
        SO100FollowerConfig(
            port=str(raw["port"]),
            id=str(raw.get("robot_id", "so100_follower")),
            calibration_dir=calibration_dir,
            use_degrees=True,
        )
    )
    bus = robot.bus
    enabled = False
    try:
        # Direct bus connection: do not call SO100Follower.connect(), which
        # changes controller settings and toggles torque on every motor.
        bus.connect()
        if not robot.is_calibrated:
            raise RuntimeError("motor calibration does not match the local calibration file")
        # Mirror the normal backend's safe commissioning sequence for just
        # this actuator.  The controller is configured while torque is off;
        # its fresh target is still written before torque can be enabled.
        bus.disable_torque(name, num_retry=2)
        configure_so100_position_controllers(bus, [name], retries=2)
        initial_deg = float(bus.read("Present_Position", name, num_retry=2))
        initial_raw = int(bus.read("Present_Position", name, normalize=False, num_retry=2))
        calibration = bus.calibration[name]
        resolution = bus.model_resolution_table[bus.motors[name].model]
        lower_deg, upper_deg = _degree_limits(calibration, resolution)
        target_deg = initial_deg + args.delta_deg
        if not lower_deg <= target_deg <= upper_deg:
            raise RuntimeError(
                f"target {target_deg:.3f}° is outside calibrated range "
                f"[{lower_deg:.3f}, {upper_deg:.3f}]°"
            )
        print(
            f"Pulsing only {name}: {initial_deg:.3f}° -> {target_deg:.3f}° "
            f"({args.delta_deg:+.3f}°)."
        )
        # This unicast write requires the servo's acknowledgement. It occurs
        # before torque is enabled, so it cannot execute an old target.
        bus.write("Goal_Position", name, target_deg, num_retry=2)
        written_deg = float(bus.read("Goal_Position", name, num_retry=2))
        if abs(written_deg - target_deg) > 0.15:
            raise RuntimeError(
                f"Goal_Position readback mismatch: wanted {target_deg:.3f}°, got {written_deg:.3f}°"
            )
        bus.enable_torque(name, num_retry=2)
        enabled = True
        if int(bus.read("Torque_Enable", name, normalize=False, num_retry=2)) != 1:
            raise RuntimeError(f"{name} did not confirm Torque_Enable=1")
        # STS controllers may need a Goal_Position write after torque becomes
        # enabled to begin the trajectory. The first write above is still
        # essential: it makes enabling torque safe. This second, identical
        # write is the motion trigger and remains within the checked range.
        bus.write("Goal_Position", name, target_deg, num_retry=2)
        triggered_deg = float(bus.read("Goal_Position", name, num_retry=2))
        if abs(triggered_deg - target_deg) > 0.15:
            raise RuntimeError(
                f"post-arm Goal_Position readback mismatch: wanted {target_deg:.3f}°, "
                f"got {triggered_deg:.3f}°"
            )
        print("Torque confirmed; post-arm Goal_Position trigger confirmed.")
        time.sleep(args.settle_s)
        present_deg = float(bus.read("Present_Position", name, num_retry=2))
        present_raw = int(bus.read("Present_Position", name, normalize=False, num_retry=2))
        feedback = {
            register: int(bus.read(register, name, normalize=False, num_retry=2))
            for register in (
                "Torque_Enable",
                "Goal_Position",
                "Present_Current",
                "Present_Load",
                "Present_Voltage",
                "Status",
                "Moving",
            )
        }
        print(
            f"initial_raw={initial_raw} present_raw={present_raw} delta_raw={present_raw - initial_raw}"
        )
        print(
            f"initial_deg={initial_deg:.3f} present_deg={present_deg:.3f} "
            f"delta_deg={present_deg - initial_deg:+.3f}"
        )
        print(f"feedback={feedback}")
        return 0
    finally:
        if bus.is_connected:
            if enabled:
                try:
                    bus.disable_torque(name, num_retry=2)
                    print(f"Torque disabled again for {name}.")
                except Exception as exc:  # noqa: BLE001 - emergency cleanup must not hide the result.
                    print(f"WARNING: could not disable torque for {name}: {exc}")
            bus.disconnect(disable_torque=False)


if __name__ == "__main__":
    raise SystemExit(main())

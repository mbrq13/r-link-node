"""Create a no-motion, narrow-envelope profile for the first SO-ARM joint test.

This script never connects to a motor. It converts a fresh read-only snapshot
into a temporary Cube calibration profile with a separately bounded single
joint step. It is intentionally unsuitable for normal operation.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
import yaml

from r_link.backends.lerobot_so100 import _joint_mapping_from_config
from r_link.config import load_config
from r_link.cube.commissioning import build_commissioning_profile


def parser() -> argparse.ArgumentParser:
    result = argparse.ArgumentParser(description=__doc__)
    result.add_argument(
        "--snapshot",
        type=Path,
        default=Path("outputs/soarm-001-observation.json"),
        help="Fresh read-only observation from inspect_so100_state.py.",
    )
    result.add_argument(
        "--real-config",
        type=Path,
        default=Path("configs/so100_real.yaml"),
        help="Local SO-ARM configuration with calibration and MJCF mapping.",
    )
    result.add_argument(
        "--teleop-config",
        type=Path,
        default=Path("configs/teleop_so100.yaml"),
        help="Base teleop configuration; a commissioning-only copy is created.",
    )
    result.add_argument(
        "--profile-output",
        type=Path,
        default=Path("outputs/soarm-001-commissioning-profile.yaml"),
    )
    result.add_argument(
        "--teleop-output",
        type=Path,
        default=Path("outputs/teleop_so100_commissioning.yaml"),
    )
    result.add_argument(
        "--safe-window-deg",
        type=float,
        default=0.25,
        help="Permitted movement on each joint around the snapshot (default: 0.25).",
    )
    result.add_argument(
        "--physical-window-deg",
        type=float,
        default=0.5,
        help="Outer commissioning guard around the snapshot (default: 0.5).",
    )
    result.add_argument(
        "--step-deg",
        type=float,
        default=None,
        help=(
            "Single requested joint step. Defaults to half --safe-window-deg so the "
            "target remains inside the envelope if the passive arm drifts slightly."
        ),
    )
    return result


def _read_observed_degrees(snapshot_path: Path, names: tuple[str, ...]) -> np.ndarray:
    snapshot = json.loads(snapshot_path.read_text(encoding="utf-8"))
    values = snapshot.get("calibrated_degrees")
    if not isinstance(values, dict):
        raise TypeError("snapshot is missing calibrated_degrees")
    try:
        observed = np.asarray([float(values[name]) for name in names], dtype=float)
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError("snapshot lacks a calibrated value for every arm joint") from exc
    if not np.all(np.isfinite(observed)):
        raise ValueError("snapshot has non-finite joint readings")
    return observed


def main(argv: list[str] | None = None) -> int:
    args = parser().parse_args(argv)
    if args.safe_window_deg <= 0 or args.physical_window_deg <= 0:
        raise SystemExit("commissioning windows must be positive")
    step_deg = args.safe_window_deg / 2 if args.step_deg is None else args.step_deg
    if not 0 < step_deg < args.safe_window_deg:
        raise SystemExit("step-deg must be > 0 and strictly smaller than safe-window-deg")
    snapshot_path = args.snapshot.expanduser().resolve()
    real_config_path = args.real_config.expanduser().resolve()
    teleop_path = args.teleop_config.expanduser().resolve()
    if not snapshot_path.is_file():
        raise SystemExit("Capture a fresh snapshot before preparing commissioning.")
    if not real_config_path.is_file() or not teleop_path.is_file():
        raise SystemExit("Missing real or base teleop configuration.")

    app_config = load_config(teleop_path)
    real_config = yaml.safe_load(real_config_path.read_text(encoding="utf-8"))
    if not isinstance(real_config, dict):
        raise SystemExit("real configuration must be a YAML mapping")
    signs, offsets = _joint_mapping_from_config(
        real_config, real_config_path, joint_count=len(app_config.robot.arm_joints)
    )
    observed_deg = _read_observed_degrees(snapshot_path, app_config.robot.arm_joints)
    current_model_deg = signs * observed_deg + offsets
    profile = build_commissioning_profile(
        names=app_config.robot.arm_joints,
        current_model_deg=current_model_deg,
        safe_window_deg=args.safe_window_deg,
        physical_window_deg=args.physical_window_deg,
    )

    profile_path = args.profile_output.expanduser().resolve()
    profile_path.parent.mkdir(parents=True, exist_ok=True)
    profile_path.write_text(yaml.safe_dump(profile, sort_keys=False), encoding="utf-8")

    teleop_raw = yaml.safe_load(teleop_path.read_text(encoding="utf-8"))
    if not isinstance(teleop_raw, dict) or not isinstance(teleop_raw.get("safety"), dict):
        raise SystemExit("base teleop configuration has no safety mapping")
    teleop_raw["safety"]["real_backend_enabled"] = True
    teleop_output = args.teleop_output.expanduser().resolve()
    teleop_output.parent.mkdir(parents=True, exist_ok=True)
    teleop_output.write_text(yaml.safe_dump(teleop_raw, sort_keys=False), encoding="utf-8")

    print(f"Commissioning profile written: {profile_path}")
    print(f"Commissioning teleop config written: {teleop_output}")
    print("No serial port was opened and no motor command was sent.")
    print("Before starting: clear the workspace and keep physical power cut/E-stop reachable.")
    print("Run only one + or - joint step, then STOP. Use a fresh snapshot for the next test.")
    print("\nStart command:")
    print(
        "ROBOT_BACKEND=soarm "
        f"SOARM_CONFIG_PATH={real_config_path} "
        f"ROBOT_PROFILE_PATH={profile_path} "
        f"TELEOP_CONFIG_PATH={teleop_output} "
        f"TELEOP_STEP_SIZE={step_deg} "
        f"MAX_COMMAND_DELTA={step_deg} "
        "uv run --extra real --extra web r-link-cube --host 127.0.0.1 --port 8000"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
"""Safely launch LeRobot's official one-at-a-time SO-100 ID setup.

This wrapper deliberately does not speak directly to the Feetech bus. LeRobot
owns the model-specific EEPROM writes; this script adds an explicit dry run and
the physical-safety checks needed while an SO-100 is being assembled.
"""

from __future__ import annotations

import argparse
import os
import shlex
import shutil
import subprocess
import sys
from pathlib import Path


SO100_FOLLOWER_IDS = (
    ("shoulder_pan", 1),
    ("shoulder_lift", 2),
    ("elbow_flex", 3),
    ("wrist_flex", 4),
    ("wrist_roll", 5),
    ("gripper", 6),
)


def build_command(port: Path, role: str) -> list[str]:
    """Return the current official LeRobot setup command for one SO-100 bus."""

    if role == "follower":
        return [
            "lerobot-setup-motors",
            "--robot.type=so100_follower",
            f"--robot.port={port}",
        ]
    if role == "leader":
        return [
            "lerobot-setup-motors",
            "--teleop.type=so100_leader",
            f"--teleop.port={port}",
        ]
    raise ValueError(f"Unsupported SO-100 role: {role!r}")


def parser() -> argparse.ArgumentParser:
    result = argparse.ArgumentParser(
        description="Dry-run or launch official LeRobot SO-100 Feetech ID setup."
    )
    result.add_argument(
        "--port",
        type=Path,
        required=True,
        help="Feetech USB bus path, for example /dev/ttyACM0.",
    )
    result.add_argument(
        "--role",
        choices=("follower", "leader"),
        default="follower",
        help="The assembled SO-100 arm is normally the follower.",
    )
    result.add_argument(
        "--execute",
        action="store_true",
        help="Actually launch LeRobot; omitted means dry run and performs no EEPROM write.",
    )
    result.add_argument(
        "--i-understand-one-servo-only",
        action="store_true",
        help="Required with --execute: only one un-daisy-chained servo may be connected.",
    )
    return result


def print_plan(port: Path, role: str, command: list[str]) -> None:
    print(f"SO-100 {role} motor-ID setup")
    print(f"Bus: {port}")
    print("Expected final IDs:")
    for name, motor_id in SO100_FOLLOWER_IDS:
        print(f"  {motor_id}: {name}")
    print("\nLeRobot will request motors in safe assembly order:")
    for name, motor_id in reversed(SO100_FOLLOWER_IDS):
        print(f"  connect only {name} -> write ID {motor_id}")
    print("\nBefore every Enter in LeRobot:")
    print("  1. Turn power OFF before changing the three-pin servo cable.")
    print("  2. Connect exactly one servo to the adapter; do not daisy-chain it.")
    print("  3. Restore 12 V power, verify the adapter is on, then press Enter.")
    print("  4. Do not assemble or command the arm until all six IDs are unique.")
    print(f"\nOfficial command: {shlex.join(command)}")


def main(argv: list[str] | None = None) -> int:
    args = parser().parse_args(argv)
    port = args.port.expanduser()
    command = build_command(port, args.role)
    print_plan(port, args.role, command)

    if not args.execute:
        print("\nDRY RUN: no servo was opened or modified. Add --execute when ready.")
        return 0
    if not args.i_understand_one_servo_only:
        raise SystemExit(
            "--execute requires --i-understand-one-servo-only to protect default-ID motors."
        )
    if not port.exists():
        raise SystemExit(f"Serial port does not exist: {port}. Run lerobot-find-port first.")
    if not os.access(port, os.R_OK | os.W_OK):
        raise SystemExit(
            f"No read/write access to {port}. Add your user to dialout or fix device permissions."
        )
    if shutil.which(command[0]) is None:
        raise SystemExit(
            "LeRobot Feetech tools are not installed in this environment. Run:\n"
            "  uv sync --extra real --extra dev\n"
            "then invoke this script with `uv run --extra real python ...`."
        )

    print("\nLaunching LeRobot. Ctrl-C aborts before the next requested motor.")
    return subprocess.run(command, check=False).returncode


if __name__ == "__main__":
    raise SystemExit(main())

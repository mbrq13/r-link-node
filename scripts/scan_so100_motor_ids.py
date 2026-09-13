#!/usr/bin/env python3
"""Read-only scan of Feetech IDs assigned to an SO-100 motor bus."""

from __future__ import annotations

import argparse
import os
from pathlib import Path


SO100_IDS = frozenset(range(1, 7))
SO100_BAUDRATE = 1_000_000


def parser() -> argparse.ArgumentParser:
    result = argparse.ArgumentParser(
        description="Read Feetech bus IDs without writing servo EEPROM."
    )
    result.add_argument(
        "--port",
        type=Path,
        required=True,
        help="Feetech USB bus path, for example /dev/ttyACM0.",
    )
    result.add_argument(
        "--expect-so100",
        action="store_true",
        help="Exit non-zero unless IDs 1..6 respond at 1,000,000 baud.",
    )
    return result


def validate_so100_scan(scan: dict[int, list[int]]) -> tuple[bool, str]:
    found = set(scan.get(SO100_BAUDRATE, []))
    if found == SO100_IDS:
        return True, "SO-100 bus verified: IDs 1, 2, 3, 4, 5, 6 at 1,000,000 baud."
    missing = sorted(SO100_IDS - found)
    unexpected = sorted(found - SO100_IDS)
    details = []
    if missing:
        details.append(f"missing IDs {missing}")
    if unexpected:
        details.append(f"unexpected IDs {unexpected}")
    if not details:
        details.append("no responding IDs at 1,000,000 baud")
    return False, "SO-100 bus is not ready: " + "; ".join(details) + "."


def main(argv: list[str] | None = None) -> int:
    args = parser().parse_args(argv)
    port = args.port.expanduser()
    if not port.exists():
        raise SystemExit(f"Serial port does not exist: {port}. Run lerobot-find-port first.")
    if not os.access(port, os.R_OK | os.W_OK):
        raise SystemExit(f"No read/write access to serial port: {port}")
    try:
        from lerobot.motors.feetech import FeetechMotorsBus
    except ImportError as exc:
        raise SystemExit(
            "LeRobot Feetech tools are not installed. Run:\n"
            "  uv sync --extra real --extra dev"
        ) from exc

    print(f"Read-only scan on {port}; no EEPROM values are written.")
    try:
        scan = FeetechMotorsBus.scan_port(str(port))
    except Exception as exc:  # hardware/serial SDK errors differ across adapters
        raise SystemExit(f"Unable to scan Feetech bus: {type(exc).__name__}: {exc}") from exc

    if not scan:
        print("No responding Feetech IDs found at any supported baudrate.")
    else:
        for baudrate, ids in sorted(scan.items()):
            print(f"baudrate={baudrate}: IDs={sorted(ids)}")

    valid, message = validate_so100_scan(scan)
    print(message)
    return 0 if valid or not args.expect_so100 else 2


if __name__ == "__main__":
    raise SystemExit(main())

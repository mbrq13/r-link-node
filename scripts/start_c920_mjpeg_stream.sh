#!/usr/bin/env bash
set -euo pipefail

# Local-only MJPEG publisher for the USB Logitech C920 detected on this host.
# It is intentionally separate from r-link-cube: a video failure must never
# block, restart, or obtain access to the robot serial bus.

camera_device="${CAMERA_DEVICE:-/dev/video2}"
camera_port="${CAMERA_PORT:-8081}"
camera_size="${CAMERA_SIZE:-1280x720}"
camera_fps="${CAMERA_FPS:-20}"

if [[ ! -c "${camera_device}" ]]; then
  echo "Camera device not found: ${camera_device}" >&2
  echo "Inspect available devices with: v4l2-ctl --list-devices" >&2
  exit 1
fi

echo "Publishing ${camera_device} as MJPEG at http://127.0.0.1:${camera_port}/stream.mjpg"
echo "This process opens only the camera device; it never opens /dev/ttyACM0."

exec uv run --extra real python scripts/c920_mjpeg_server.py \
  --device "${camera_device}" \
  --port "${camera_port}" \
  --size "${camera_size}" \
  --fps "${camera_fps}"

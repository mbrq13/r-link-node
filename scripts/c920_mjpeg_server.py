#!/usr/bin/env python3
"""Loopback-only, multi-client MJPEG service for Cube #001's camera."""

from __future__ import annotations

import argparse
import json
import logging
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2

LOG = logging.getLogger("r_link.camera")
BOUNDARY = "r_link_frame"


class LatestFrame:
    def __init__(self, device: str, width: int, height: int, fps: float) -> None:
        self.device, self.width, self.height, self.fps = device, width, height, fps
        self._frame: bytes | None = None
        self._condition = threading.Condition()
        self._stop = threading.Event()
        self.error: str | None = None
        self._thread = threading.Thread(target=self._capture, name="camera-capture", daemon=True)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        with self._condition:
            self._condition.notify_all()
        self._thread.join(timeout=2.0)

    def next_frame(self, previous: bytes | None) -> bytes | None:
        with self._condition:
            self._condition.wait_for(
                lambda: self._stop.is_set() or (self._frame is not None and self._frame is not previous),
                timeout=2.0,
            )
            return self._frame

    def _capture(self) -> None:
        camera = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
        camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        camera.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        camera.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        camera.set(cv2.CAP_PROP_FPS, self.fps)
        if not camera.isOpened():
            self.error = f"unable to open {self.device}"
            LOG.error(self.error)
            return
        LOG.info("capture active device=%s size=%dx%d fps=%s", self.device, self.width, self.height, self.fps)
        try:
            while not self._stop.is_set():
                ok, frame = camera.read()
                if not ok:
                    self.error = f"failed to read a frame from {self.device}"
                    time.sleep(0.1)
                    continue
                ok, encoded = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 82])
                if not ok:
                    self.error = "failed to encode a camera frame"
                    continue
                self.error = None
                with self._condition:
                    self._frame = encoded.tobytes()
                    self._condition.notify_all()
        finally:
            camera.release()
            LOG.info("capture stopped")


def make_handler(frames: LatestFrame) -> type[BaseHTTPRequestHandler]:
    class CameraHandler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, format: str, *args: object) -> None:
            LOG.info("%s - %s", self.address_string(), format % args)

        def _send_headers(
            self, status: HTTPStatus, content_type: str, *, content_length: int | None = None
        ) -> None:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            if content_length is not None:
                self.send_header("Content-Length", str(content_length))
            self.send_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0")
            self.send_header("Pragma", "no-cache")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()

        def do_GET(self) -> None:
            if self.path == "/health":
                body = json.dumps({"ok": frames.error is None, "error": frames.error}).encode()
                self._send_headers(
                    HTTPStatus.OK if frames.error is None else HTTPStatus.SERVICE_UNAVAILABLE,
                    "application/json",
                    content_length=len(body),
                )
                self.wfile.write(body)
                return
            if self.path != "/stream.mjpg":
                body = b"Not found\n"
                self._send_headers(
                    HTTPStatus.NOT_FOUND, "text/plain; charset=utf-8", content_length=len(body)
                )
                self.wfile.write(body)
                return
            self._send_headers(HTTPStatus.OK, f"multipart/x-mixed-replace; boundary={BOUNDARY}")
            previous: bytes | None = None
            try:
                while True:
                    frame = frames.next_frame(previous)
                    if frame is None:
                        if frames.error:
                            return
                        continue
                    previous = frame
                    self.wfile.write(f"--{BOUNDARY}\r\n".encode())
                    self.wfile.write(b"Content-Type: image/jpeg\r\n")
                    self.wfile.write(f"Content-Length: {len(frame)}\r\n\r\n".encode())
                    self.wfile.write(frame)
                    self.wfile.write(b"\r\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError):
                return

    return CameraHandler


def parse_size(value: str) -> tuple[int, int]:
    try:
        width_text, height_text = value.lower().split("x", 1)
        width, height = int(width_text), int(height_text)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("size must use WIDTHxHEIGHT, e.g. 1280x720") from exc
    if width <= 0 or height <= 0:
        raise argparse.ArgumentTypeError("size values must be positive")
    return width, height


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", default="/dev/video2")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", default=8081, type=int)
    parser.add_argument("--size", default="1280x720", type=parse_size)
    parser.add_argument("--fps", default=20.0, type=float)
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("port must be in 1..65535")
    if args.fps <= 0:
        parser.error("fps must be positive")

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s %(message)s")
    width, height = args.size
    frames = LatestFrame(args.device, width, height, args.fps)
    frames.start()
    server = ThreadingHTTPServer((args.host, args.port), make_handler(frames))
    LOG.info("MJPEG ready url=http://%s:%d/stream.mjpg", args.host, args.port)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        LOG.info("camera service interrupted")
    finally:
        server.server_close()
        frames.stop()


if __name__ == "__main__":
    main()

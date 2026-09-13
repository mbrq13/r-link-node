"""Camera status is intentionally independent from robot control."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass
class CameraService:
    """A URL-backed camera seam; replaceable later by an RTSP/WebRTC provider."""

    enabled: bool
    url: str | None
    status: str = "DISABLED"
    reason: str | None = None

    def start(self) -> None:
        if not self.enabled:
            self.status = "DISABLED"
            self.reason = None
        elif not self.url:
            self.status = "OFFLINE"
            self.reason = "CAMERA_ENABLED requires CAMERA_URL"
        else:
            # Camera transport is owned externally for this MVP. Do not probe or
            # block the motion process: a feed failure must not affect safety.
            self.status = "ONLINE"
            self.reason = None

    def as_dict(self) -> dict[str, object]:
        return {
            "enabled": self.enabled,
            "status": self.status,
            "url": self.url,
            "reason": self.reason,
        }

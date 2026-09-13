"""Independent heartbeat watchdog; it does not trust browser or code behavior."""

from __future__ import annotations

import time
from collections.abc import Callable


class Watchdog:
    def __init__(self, timeout_s: float, on_timeout: Callable[[str], None]) -> None:
        if timeout_s <= 0:
            raise ValueError("watchdog timeout must be > 0")
        self.timeout_s = float(timeout_s)
        self._on_timeout = on_timeout
        self._session_id: str | None = None
        self._last_heartbeat_s: float | None = None
        self._tripped = False

    @property
    def healthy(self) -> bool:
        return not self._tripped

    @property
    def active_session_id(self) -> str | None:
        return self._session_id

    def begin(self, session_id: str) -> None:
        self._session_id = session_id
        self._last_heartbeat_s = time.monotonic()
        self._tripped = False

    def heartbeat(self, session_id: str) -> None:
        if session_id != self._session_id or self._tripped:
            return
        self._last_heartbeat_s = time.monotonic()

    def clear(self) -> None:
        self._session_id = None
        self._last_heartbeat_s = None
        self._tripped = False

    def check(self, now_s: float | None = None) -> bool:
        if self._session_id is None or self._last_heartbeat_s is None or self._tripped:
            return self.healthy
        now = time.monotonic() if now_s is None else float(now_s)
        if now - self._last_heartbeat_s > self.timeout_s:
            self._tripped = True
            self._on_timeout(self._session_id)
        return self.healthy

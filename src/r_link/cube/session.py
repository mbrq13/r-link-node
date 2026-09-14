"""Single-controller in-memory sessions for Cube #001."""

from __future__ import annotations

import secrets
import time
from dataclasses import dataclass
from enum import StrEnum


class SessionState(StrEnum):
    AVAILABLE = "AVAILABLE"
    ACTIVE = "ACTIVE"
    STOPPED = "STOPPED"


class SessionError(RuntimeError):
    pass


@dataclass(frozen=True)
class Session:
    session_id: str
    token: str
    started_at_s: float


class SessionManager:
    """One owner at a time; tokens are never logged or returned in status."""

    def __init__(self) -> None:
        self._current: Session | None = None
        self._state = SessionState.AVAILABLE

    @property
    def state(self) -> SessionState:
        return self._state

    @property
    def current_session_id(self) -> str | None:
        return None if self._current is None else self._current.session_id

    def start(self) -> Session:
        if self._state is SessionState.ACTIVE:
            raise SessionError("Cube #001 is already controlled by an active session")
        session = Session(
            session_id=secrets.token_urlsafe(18),
            token=secrets.token_urlsafe(32),
            started_at_s=time.monotonic(),
        )
        self._current = session
        self._state = SessionState.ACTIVE
        return session

    def authentication_failure_reason(self, session_id: str, token: str) -> str | None:
        """Return a log-safe reason without ever exposing the supplied token."""

        if self._state is not SessionState.ACTIVE or self._current is None:
            return "inactive_session"
        if not secrets.compare_digest(self._current.session_id, session_id):
            return "unknown_session"
        if not secrets.compare_digest(self._current.token, token):
            return "invalid_token"
        return None

    def authenticate(self, session_id: str, token: str) -> None:
        if self.authentication_failure_reason(session_id, token) is not None:
            raise SessionError("session is not active or credentials are invalid")

    def end(self, session_id: str, token: str, *, stopped: bool = False) -> None:
        self.authenticate(session_id, token)
        self._current = None
        self._state = SessionState.STOPPED if stopped else SessionState.AVAILABLE

    def force_stop(self) -> None:
        self._current = None
        self._state = SessionState.STOPPED

    def clear_stop(self) -> None:
        if self._state is SessionState.STOPPED:
            self._state = SessionState.AVAILABLE

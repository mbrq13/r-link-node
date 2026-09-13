"""Thread-safe event queue for MuJoCo's keyboard callback."""

from __future__ import annotations

import os
import select
import sys
import termios
import threading
import tty
from collections import deque

GLFW_ESCAPE = 256
GLFW_ENTER = 257
GLFW_SPACE = 32


def keycode_to_name(keycode: int) -> str | None:
    if keycode == GLFW_ESCAPE:
        return "esc"
    if keycode == GLFW_ENTER:
        return "enter"
    if keycode == GLFW_SPACE:
        return "space"
    if 0 <= keycode < 256:
        value = chr(keycode).lower()
        if value.isprintable() and not value.isspace():
            return value
    return None


class KeyboardQueue:
    """Collect key presses without mutating control state in the viewer thread."""

    def __init__(self) -> None:
        self._keys: deque[str] = deque()
        self._lock = threading.Lock()

    def on_keycode(self, keycode: int) -> None:
        key = keycode_to_name(keycode)
        if key is not None:
            self.push(key)

    def push(self, key: str) -> None:
        with self._lock:
            self._keys.append(str(key).lower())

    def drain(self) -> list[str]:
        with self._lock:
            result = list(self._keys)
            self._keys.clear()
        return result


class HeldKeyboardListener:
    """Track desktop key-down/key-up state independently of MuJoCo callbacks.

    MuJoCo's passive viewer callback exposes presses but not releases. ``pynput``
    supplies both, so Cartesian motion is applied every control frame while a
    movement key is held. Toggle/action keys are queued only on their first press.
    """

    def __init__(self, queue: KeyboardQueue, continuous_keys: set[str]) -> None:
        self.queue = queue
        self.continuous_keys = {key.lower() for key in continuous_keys}
        self._held: set[str] = set()
        self._lock = threading.Lock()
        self._listener = None
        self.error: str | None = None

    @staticmethod
    def _name(key: object) -> str | None:
        char = getattr(key, "char", None)
        if isinstance(char, str) and len(char) == 1 and char.isprintable():
            return char.lower()
        name = getattr(key, "name", None)
        if name in {"space", "esc", "enter"}:
            return str(name)
        return None

    def _on_press(self, key: object) -> None:
        name = self._name(key)
        if name is None:
            return
        with self._lock:
            first_press = name not in self._held
            self._held.add(name)
        if first_press and name not in self.continuous_keys:
            self.queue.push(name)

    def _on_release(self, key: object) -> None:
        name = self._name(key)
        if name is None:
            return
        with self._lock:
            self._held.discard(name)

    def start(self) -> bool:
        try:
            from pynput import keyboard as pynput_keyboard

            self._listener = pynput_keyboard.Listener(
                on_press=self._on_press,
                on_release=self._on_release,
            )
            self._listener.start()
            self._listener.wait()
            return bool(self._listener.running)
        except Exception as exc:  # noqa: BLE001 - backend/display errors are platform-specific
            self.error = f"{type(exc).__name__}: {exc}"
            self.close()
            return False

    def held_keys(self) -> list[str]:
        with self._lock:
            return sorted(self._held.intersection(self.continuous_keys))

    def close(self) -> None:
        listener = self._listener
        self._listener = None
        if listener is not None:
            listener.stop()
        with self._lock:
            self._held.clear()


class TerminalKeyboardReader:
    """Feed the same queue from a focused terminal, including over SSH."""

    def __init__(self, queue: KeyboardQueue) -> None:
        self.queue = queue
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._fd: int | None = None
        self._original_settings = None

    def start(self) -> None:
        if sys.stdin is None or not sys.stdin.isatty():
            raise RuntimeError("terminal keyboard input requires an interactive TTY")
        self._fd = sys.stdin.fileno()
        self._original_settings = termios.tcgetattr(self._fd)
        tty.setcbreak(self._fd)
        self._thread = threading.Thread(
            target=self._run, name="r-link-terminal-keyboard", daemon=True
        )
        self._thread.start()

    def _run(self) -> None:
        assert self._fd is not None
        while not self._stop.is_set():
            ready, _, _ = select.select([self._fd], [], [], 0.05)
            if not ready:
                continue
            value = os.read(self._fd, 1)
            if not value:
                self._stop.set()
                return
            code = value[0]
            key = "esc" if code == 27 else keycode_to_name(code)
            if key is not None:
                self.queue.push(key)

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=0.2)
            self._thread = None
        if self._fd is not None and self._original_settings is not None:
            termios.tcsetattr(self._fd, termios.TCSADRAIN, self._original_settings)
        self._fd = None
        self._original_settings = None

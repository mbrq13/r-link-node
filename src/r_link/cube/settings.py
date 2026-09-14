"""Environment-only configuration for local and Cube #001 deployments."""

from __future__ import annotations

import os
from dataclasses import dataclass
from pathlib import Path

from r_link.config import DEFAULT_CONFIG_PATH


def _bool(name: str, default: bool) -> bool:
    value = os.getenv(name)
    if value is None:
        return default
    return value.strip().lower() in {"1", "true", "yes", "on"}


def _positive_float(name: str, default: float) -> float:
    value = float(os.getenv(name, str(default)))
    if value <= 0:
        raise ValueError(f"{name} must be > 0")
    return value


@dataclass(frozen=True)
class CubeSettings:
    robot_backend: str
    robot_profile_path: Path | None
    soarm_config_path: Path | None
    allowed_origins: tuple[str, ...]
    watchdog_timeout_s: float
    heartbeat_interval_s: float
    teleop_step_deg: float
    max_command_delta_deg: float
    camera_enabled: bool
    camera_url: str | None
    sim_viewer_enabled: bool
    hourly_rate: float
    currency: str
    robot_location: str
    request_demo_url: str | None
    node_id: str
    node_name: str
    teleop_config_path: Path
    # Disabled by default for an exposed physical node.  Turning this on is an
    # explicit operator decision after Cloudflare Access and the local cell
    # have been verified.
    cartesian_teleop_enabled: bool = False
    cartesian_step_m: float = 0.004
    # An explicit deployment choice: on browser heartbeat loss, locally park
    # the arm before disabling torque. It never applies to bus/power faults.
    watchdog_return_visual_home: bool = False

    @classmethod
    def from_env(cls) -> CubeSettings:
        backend = os.getenv("ROBOT_BACKEND", "sim").lower()
        if backend not in {"sim", "mock", "soarm"}:
            raise ValueError("ROBOT_BACKEND must be sim, mock, or soarm")
        origins = tuple(
            origin.strip()
            for origin in os.getenv(
                "ALLOWED_ORIGINS", "http://localhost:3000,http://127.0.0.1:3000"
            ).split(",")
            if origin.strip()
        )
        if "*" in origins:
            raise ValueError("ALLOWED_ORIGINS cannot contain wildcard '*'")

        def optional_path(name: str) -> Path | None:
            value = os.getenv(name)
            return None if not value else Path(value).expanduser().resolve()

        camera_url = os.getenv("CAMERA_URL") or None
        return cls(
            robot_backend=backend,
            robot_profile_path=optional_path("ROBOT_PROFILE_PATH"),
            soarm_config_path=optional_path("SOARM_CONFIG_PATH"),
            allowed_origins=origins,
            watchdog_timeout_s=_positive_float("WATCHDOG_TIMEOUT_MS", 1_500.0) / 1000.0,
            heartbeat_interval_s=_positive_float("HEARTBEAT_INTERVAL_MS", 500.0) / 1000.0,
            teleop_step_deg=_positive_float("TELEOP_STEP_SIZE", 2.0),
            max_command_delta_deg=_positive_float("MAX_COMMAND_DELTA", 5.0),
            camera_enabled=_bool("CAMERA_ENABLED", False),
            camera_url=camera_url,
            sim_viewer_enabled=_bool("SIM_VIEWER_ENABLED", False),
            hourly_rate=_positive_float("HOURLY_RATE", 8.0),
            currency=os.getenv("CURRENCY", "USD").upper(),
            robot_location=os.getenv("ROBOT_LOCATION", "Lima, Peru"),
            request_demo_url=os.getenv("REQUEST_DEMO_URL") or None,
            node_id=os.getenv("NODE_ID", "soarm-001"),
            node_name=os.getenv("NODE_NAME", "Cube #001"),
            teleop_config_path=Path(
                os.getenv("TELEOP_CONFIG_PATH", str(DEFAULT_CONFIG_PATH))
            ).resolve(),
            cartesian_teleop_enabled=_bool("CARTESIAN_TELEOP_ENABLED", False),
            cartesian_step_m=_positive_float("CARTESIAN_STEP_M", 0.004),
            watchdog_return_visual_home=_bool("WATCHDOG_RETURN_VISUAL_HOME", False),
        )

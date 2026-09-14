"""Robot adapters. Only SafetyGateway is allowed to invoke these methods."""

from __future__ import annotations

import logging
from abc import ABC, abstractmethod
from pathlib import Path
from threading import RLock
from typing import Any

import numpy as np

from r_link.backends.lerobot_so100 import LerobotSO100Backend
from r_link.backends.mujoco import MujocoBackend
from r_link.config import AppConfig
from r_link.contracts import JointCommand
from r_link.cube.models import CommandEvent, CubeRobotState

log = logging.getLogger(__name__)


class RobotInterface(ABC):
    """The sole backend contract used by the Cube control plane."""

    @abstractmethod
    def connect(self) -> None: ...

    @abstractmethod
    def disconnect(self) -> None: ...

    @abstractmethod
    def is_connected(self) -> bool: ...

    @abstractmethod
    def get_state(self) -> CubeRobotState: ...

    @abstractmethod
    def home(self) -> CubeRobotState: ...

    @abstractmethod
    def move_joint(self, joint: int, target_deg: float) -> CubeRobotState: ...

    @abstractmethod
    def move_joints(self, target_deg: np.ndarray) -> CubeRobotState:
        """Apply one coherent arm target, rather than a sequence of joint jogs."""

    @abstractmethod
    def set_gripper(self, opening: float) -> CubeRobotState: ...

    @abstractmethod
    def open_gripper(self) -> CubeRobotState: ...

    @abstractmethod
    def close_gripper(self) -> CubeRobotState: ...

    @abstractmethod
    def stop(self) -> CubeRobotState: ...

    def stop_joint(self, joint: int) -> CubeRobotState:
        del joint
        return self.stop()


class SimRobot(RobotInterface):
    """Cube adapter around the existing MuJoCo backend; it owns no teleop UI."""

    def __init__(self, config: AppConfig, *, settle_cycles: int = 15) -> None:
        if settle_cycles < 1:
            raise ValueError("settle_cycles must be >= 1")
        self.config = config
        self.settle_cycles = settle_cycles
        self._backend: MujocoBackend | None = None
        self._lock = RLock()
        self._viewer: Any | None = None

    @property
    def joint_names(self) -> tuple[str, ...]:
        return self.config.robot.arm_joints

    def connect(self) -> None:
        with self._lock:
            if self._backend is None:
                self._backend = MujocoBackend(self.config)

    def disconnect(self) -> None:
        with self._lock:
            viewer, self._viewer = self._viewer, None
            if viewer is not None:
                close = getattr(viewer, "close", None)
                if callable(close):
                    close()
            if self._backend is not None:
                self._backend.close()
                self._backend = None

    def is_connected(self) -> bool:
        return self._backend is not None

    def _require_backend(self) -> MujocoBackend:
        if self._backend is None:
            raise RuntimeError("SimRobot is not connected")
        return self._backend

    def _cube_state(self) -> CubeRobotState:
        state = self._require_backend().state()
        return CubeRobotState(
            joint_names=self.joint_names,
            joint_positions_deg=np.rad2deg(state.q),
            gripper_opening=state.gripper_opening,
            connected=True,
        )

    def launch_viewer(self) -> None:
        """Open a local MuJoCo window bound to this exact simulation instance."""

        with self._lock:
            if self._viewer is not None:
                return
            backend = self._require_backend()
            import mujoco.viewer

            self._viewer = mujoco.viewer.launch_passive(backend.model, backend.data)
            self._sync_viewer()

    @property
    def viewer_active(self) -> bool:
        return self._viewer is not None and bool(self._viewer.is_running())

    def get_state(self) -> CubeRobotState:
        with self._lock:
            return self._cube_state()

    def home(self) -> CubeRobotState:
        with self._lock:
            self._apply_and_settle(
                JointCommand(
                    0.0, self.config.robot.home_q_rad, self.config.robot.home_gripper_fraction
                )
            )
            return self._cube_state()

    def move_joint(self, joint: int, target_deg: float) -> CubeRobotState:
        with self._lock:
            backend = self._require_backend()
            if not 1 <= joint <= len(self.joint_names):
                raise ValueError(f"joint must be in 1..{len(self.joint_names)}")
            state = backend.state()
            target = state.q.copy()
            target[joint - 1] = np.deg2rad(float(target_deg))
            self._apply_and_settle(JointCommand(0.0, target, state.gripper_opening))
            return self._cube_state()

    def move_joints(self, target_deg: np.ndarray) -> CubeRobotState:
        with self._lock:
            state = self._require_backend().state()
            target = np.asarray(target_deg, dtype=float)
            if target.shape != state.q.shape:
                raise ValueError("joint target does not match the arm")
            self._apply_and_settle(JointCommand(0.0, np.deg2rad(target), state.gripper_opening))
            return self._cube_state()

    def set_gripper(self, opening: float) -> CubeRobotState:
        with self._lock:
            backend = self._require_backend()
            state = backend.state()
            self._apply_and_settle(JointCommand(0.0, state.q, opening))
            return self._cube_state()

    def open_gripper(self) -> CubeRobotState:
        return self.set_gripper(1.0)

    def close_gripper(self) -> CubeRobotState:
        return self.set_gripper(0.0)

    def stop(self) -> CubeRobotState:
        with self._lock:
            backend = self._require_backend()
            state = backend.state()
            backend.apply(
                JointCommand(
                    timestamp_s=0.0, q_target=state.q, gripper_target=state.gripper_opening
                )
            )
            self._sync_viewer()
            return self._cube_state()

    def _apply_and_settle(self, command: JointCommand) -> None:
        """Let position actuators reach a discrete Cube command before reporting it.

        The desktop loop applies a command at 30 Hz continuously. Cube actions
        are discrete, so one MuJoCo tick would only move the gripper a few
        percent and make open/close appear broken in preflight state.
        """

        backend = self._require_backend()
        for _ in range(self.settle_cycles):
            backend.apply(command)
        self._sync_viewer()

    def _sync_viewer(self) -> None:
        if self._viewer is not None and self._viewer.is_running():
            self._viewer.sync()


class MockRobot(RobotInterface):
    """Fast deterministic adapter for tests and control-plane development."""

    def __init__(self, joint_names: tuple[str, ...] | None = None) -> None:
        self.joint_names = joint_names or tuple(f"joint_{index}" for index in range(1, 6))
        self.positions = np.zeros(len(self.joint_names), dtype=float)
        self.gripper_opening = 0.0
        self.connected = False
        self.commands: list[CommandEvent] = []

    def connect(self) -> None:
        self.connected = True
        self.commands.append(CommandEvent("CONNECT", ""))

    def disconnect(self) -> None:
        self.connected = False
        self.commands.append(CommandEvent("DISCONNECT", ""))

    def is_connected(self) -> bool:
        return self.connected

    def _state(self) -> CubeRobotState:
        return CubeRobotState(
            joint_names=self.joint_names,
            joint_positions_deg=self.positions,
            gripper_opening=self.gripper_opening,
            connected=self.connected,
        )

    def get_state(self) -> CubeRobotState:
        return self._state()

    def home(self) -> CubeRobotState:
        self.positions.fill(0.0)
        self.commands.append(CommandEvent("HOME", ""))
        return self._state()

    def move_joint(self, joint: int, target_deg: float) -> CubeRobotState:
        if not 1 <= joint <= len(self.joint_names):
            raise ValueError(f"joint must be in 1..{len(self.joint_names)}")
        self.positions[joint - 1] = float(target_deg)
        self.commands.append(CommandEvent("MOVE", f"joint={joint} target={target_deg:g}"))
        return self._state()

    def move_joints(self, target_deg: np.ndarray) -> CubeRobotState:
        target = np.asarray(target_deg, dtype=float)
        if target.shape != self.positions.shape:
            raise ValueError("joint target does not match the arm")
        self.positions[:] = target
        self.commands.append(CommandEvent("MOVE_ALL", "cartesian IK solution"))
        return self._state()

    def set_gripper(self, opening: float) -> CubeRobotState:
        self.gripper_opening = float(np.clip(opening, 0.0, 1.0))
        self.commands.append(CommandEvent("GRIPPER", f"opening={self.gripper_opening:g}"))
        return self._state()

    def open_gripper(self) -> CubeRobotState:
        return self.set_gripper(1.0)

    def close_gripper(self) -> CubeRobotState:
        return self.set_gripper(0.0)

    def stop(self) -> CubeRobotState:
        self.commands.append(CommandEvent("STOP", ""))
        return self._state()

    def stop_joint(self, joint: int) -> CubeRobotState:
        self.commands.append(CommandEvent("STOP_JOINT", f"joint={joint}"))
        return self._state()


class SOARMRobot(RobotInterface):
    """Isolate the only real-hardware adapter behind the Cube interface."""

    def __init__(self, config: AppConfig, real_config_path: str | Path | None) -> None:
        self.config = config
        self.real_config_path = None if real_config_path is None else Path(real_config_path)
        self._backend: LerobotSO100Backend | None = None
        self._last_state: CubeRobotState | None = None

    def connect(self) -> None:
        if self.real_config_path is None:
            raise RuntimeError(
                "SOARM_CONFIG_PATH is required before the physical robot can be connected"
            )
        if self._backend is None:
            self._backend = LerobotSO100Backend(
                self.config, self.real_config_path, enable_real=True
            )

    def disconnect(self) -> None:
        if self._backend is not None:
            self._backend.close()
            self._backend = None

    def is_connected(self) -> bool:
        return self._backend is not None

    def _require_backend(self) -> LerobotSO100Backend:
        if self._backend is None:
            raise RuntimeError("SOARMRobot is not connected")
        return self._backend

    def _state(self) -> CubeRobotState:
        state = self._require_backend().state()
        cube_state = CubeRobotState(
            joint_names=self.config.robot.arm_joints,
            joint_positions_deg=np.rad2deg(state.q),
            gripper_opening=state.gripper_opening,
            connected=True,
        )
        self._last_state = cube_state
        return cube_state

    def get_state(self) -> CubeRobotState:
        return self._state()

    def home(self) -> CubeRobotState:
        backend = self._require_backend()
        backend.apply(
            JointCommand(0.0, self.config.robot.home_q_rad, self.config.robot.home_gripper_fraction)
        )
        return self._state()

    def move_joint(self, joint: int, target_deg: float) -> CubeRobotState:
        backend = self._require_backend()
        if not 1 <= joint <= len(self.config.robot.arm_joints):
            raise ValueError(f"joint must be in 1..{len(self.config.robot.arm_joints)}")
        state = backend.state()
        target = state.q.copy()
        target[joint - 1] = np.deg2rad(float(target_deg))
        backend.apply(JointCommand(0.0, target, state.gripper_opening))
        return self._state()

    def move_joints(self, target_deg: np.ndarray) -> CubeRobotState:
        backend = self._require_backend()
        state = backend.state()
        target = np.asarray(target_deg, dtype=float)
        if target.shape != state.q.shape:
            raise ValueError("joint target does not match the arm")
        backend.apply(JointCommand(0.0, np.deg2rad(target), state.gripper_opening))
        return self._state()

    def open_gripper(self) -> CubeRobotState:
        return self.set_gripper(1.0)

    def close_gripper(self) -> CubeRobotState:
        return self.set_gripper(0.0)

    def set_gripper(self, opening: float) -> CubeRobotState:
        backend = self._require_backend()
        state = backend.state()
        backend.apply(JointCommand(0.0, state.q, opening))
        return self._state()

    def stop(self) -> CubeRobotState:
        """Drop torque and serial ownership; re-connection requires a node restart.

        A physical emergency cannot safely be implemented by sending another
        position target, even one equal to a prior observation. LeRobot's
        disconnect path disables torque before closing the bus.
        """

        backend = self._require_backend()
        try:
            state = self._state()
        except Exception:
            log.warning(
                "Unable to read SO-ARM state during stop; using cached state", exc_info=True
            )
            state = self._last_state or CubeRobotState(
                joint_names=self.config.robot.arm_joints,
                joint_positions_deg=np.zeros(len(self.config.robot.arm_joints)),
                gripper_opening=0.0,
                connected=False,
            )
        try:
            backend.close()
        except Exception:
            # A disconnected/power-cut bus can fail while disabling torque.
            # Serial ownership must still be released and no retry may be made.
            log.warning(
                "SO-ARM torque-disable/disconnect reported an error during stop", exc_info=True
            )
        finally:
            self._backend = None
        return CubeRobotState(
            joint_names=state.joint_names,
            joint_positions_deg=state.joint_positions_deg,
            gripper_opening=state.gripper_opening,
            connected=False,
        )

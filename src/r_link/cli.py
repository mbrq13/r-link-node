"""Command-line entry points for validation and teleoperation."""

from __future__ import annotations

import argparse
import contextlib
import sys
import time
from pathlib import Path
from typing import Any

import numpy as np

from r_link.backends.mujoco import MujocoBackend
from r_link.config import DEFAULT_CONFIG_PATH, AppConfig, load_config
from r_link.contracts import IKResult, JointCommand, RobotState
from r_link.control.cartesian import CartesianController
from r_link.geometry import quaternion_error_rotvec
from r_link.ik.dls_mujoco import MujocoDlsIK
from r_link.input.keyboard import HeldKeyboardListener, KeyboardQueue, TerminalKeyboardReader
from r_link.recording.episode import EpisodeRecorder


def _config_argument(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        "--config", type=Path, default=DEFAULT_CONFIG_PATH, help="YAML teleoperation profile."
    )


def validate_assets_main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Validate R_LINK SO-100 assets and kinematics.")
    _config_argument(parser)
    args = parser.parse_args(argv)
    config = load_config(args.config)
    backend = MujocoBackend(config)
    ik = MujocoDlsIK(config)
    state = backend.state()
    print(f"scene: {config.robot.scene}")
    print(f"MuJoCo: nq={backend.model.nq} nv={backend.model.nv} nu={backend.model.nu}")
    print(f"arm joints: {', '.join(config.robot.arm_joints)}")
    print(f"joint lower: {np.array2string(ik.lower, precision=4)}")
    print(f"joint upper: {np.array2string(ik.upper, precision=4)}")
    print(f"home q:      {np.array2string(state.q, precision=4)}")
    print(f"home TCP:    {np.array2string(state.tcp_pose7[:3], precision=4)} m")
    print(f"TCP site: {config.robot.tcp_site}; target body: {config.robot.target_body}")
    if not np.allclose(ik.forward_position(state.q), state.tcp_pose7[:3], atol=1e-9):
        raise SystemExit("FK mismatch between backend and IK model")
    print("validation: OK")
    return 0


def _teleop_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Cartesian keyboard teleoperation for SO-100/SO-101."
    )
    _config_argument(parser)
    parser.add_argument("--backend", choices=("mujoco", "real"), default="mujoco")
    parser.add_argument("--headless", action="store_true", help="Run without MuJoCo viewer.")
    parser.add_argument("--steps", type=int, default=0, help="Control frames; 0 runs until quit.")
    parser.add_argument("--duration-s", type=float, default=0.0, help="Alternative duration limit.")
    parser.add_argument(
        "--script",
        default="",
        help="Comma-separated keys, one per control frame; useful headless, e.g. w,w,r,o.",
    )
    parser.add_argument("--record", type=Path, default=None, help="Write a timestamped CSV.")
    parser.add_argument("--no-realtime", action="store_true", help="Do not wall-clock throttle.")
    parser.add_argument("--viser", action="store_true", help="Also mirror state in a web viewer.")
    parser.add_argument("--viser-port", type=int, default=8080)
    parser.add_argument("--real-config", type=Path, default=None)
    parser.add_argument("--enable-real", action="store_true")
    return parser


def _make_backend(args: argparse.Namespace, config: AppConfig):
    if args.backend == "mujoco":
        return MujocoBackend(config)
    if args.real_config is None:
        raise SystemExit("--backend real requires --real-config")
    from r_link.backends.lerobot_so100 import LerobotSO100Backend

    return LerobotSO100Backend(config, args.real_config, enable_real=args.enable_real)


def _held_result(state: RobotState, target: np.ndarray) -> IKResult:
    return IKResult(
        q=state.q,
        achieved_position=state.tcp_pose7[:3],
        achieved_orientation_xyzw=state.tcp_pose7[3:7],
        error_m=float(np.linalg.norm(target - state.tcp_pose7[:3])),
        orientation_error_rad=0.0,
        iterations=0,
        converged=True,
        sigma_min=0.0,
    )


def _print_controls(config: AppConfig) -> None:
    k = config.keyboard
    print("Controls (keep movement/orientation/gripper keys held for continuous motion):")
    print(
        f"  position  {k['x_positive']}/{k['x_negative']} ±X, "
        f"{k['y_positive']}/{k['y_negative']} ±Y, "
        f"{k['z_positive']}/{k['z_negative']} ±Z"
    )
    print(
        f"  attitude  {k['roll_positive']}/{k['roll_negative']} roll ±X, "
        f"{k['pitch_positive']}/{k['pitch_negative']} pitch ±Y, "
        f"{k['yaw_positive']}/{k['yaw_negative']} yaw ±Z (base frame)"
    )
    print(
        f"  gripper   {k['gripper_open']} open, {k['gripper_close']} close; "
        f"{k['precision_toggle']} precision; {k['home']} home; {k['quit']} quit"
    )
    print(
        f"  safety    {k['hold']} toggles ARMED/HOLD; {k['emergency_stop']} latches E-STOP; "
        f"{k['rearm']} clears E-STOP and rearms at the measured TCP"
    )


def _continuous_keys(config: AppConfig) -> set[str]:
    names = (
        "x_positive",
        "x_negative",
        "y_positive",
        "y_negative",
        "z_positive",
        "z_negative",
        "roll_positive",
        "roll_negative",
        "pitch_positive",
        "pitch_negative",
        "yaw_positive",
        "yaw_negative",
        "gripper_open",
        "gripper_close",
    )
    return {config.keyboard[name] for name in names}


def _script_keys(text: str) -> list[str]:
    return [token.strip().lower() for token in text.split(",") if token.strip()]


def teleop_main(argv: list[str] | None = None) -> int:
    args = _teleop_parser().parse_args(argv)
    if args.steps < 0 or args.duration_s < 0:
        raise SystemExit("--steps and --duration-s must be >= 0")
    script = _script_keys(args.script)
    if args.backend == "real" and not script and not sys.stdin.isatty():
        raise SystemExit(
            "Interactive real teleoperation requires a TTY, or pass a reviewed --script."
        )
    config = load_config(args.config)
    backend = _make_backend(args, config)
    ik_solver = MujocoDlsIK(config)
    keyboard = KeyboardQueue()
    state = backend.state()
    controller = CartesianController(config, start_armed=args.backend == "mujoco")
    controller.initialize(state)
    # A headless MuJoCo invocation without an interactive terminal is useful
    # for a finite smoke test.  A real arm, however, is intentionally
    # headless and must remain available until the operator presses Q/Esc;
    # ending after four seconds made it impossible to arm and teleoperate.
    if args.backend == "mujoco" and args.headless and args.steps == 0 and args.duration_s == 0:
        args.steps = max(120, len(script) + 90)

    mirror = None
    if args.viser:
        from r_link.backends.viser import ViserMirror

        mirror = ViserMirror(port=args.viser_port)

    viewer_context: Any = contextlib.nullcontext(None)
    desktop_keyboard = None
    if not args.headless:
        if not isinstance(backend, MujocoBackend):
            raise SystemExit("The MuJoCo desktop viewer is only available with --backend mujoco")
        import mujoco.viewer

        desktop_keyboard = HeldKeyboardListener(keyboard, _continuous_keys(config))
        if desktop_keyboard.start():
            viewer_context = mujoco.viewer.launch_passive(backend.model, backend.data)
            print("Desktop key-down/key-up tracking active.")
        else:
            print(
                "WARNING: continuous desktop keyboard unavailable "
                f"({desktop_keyboard.error}); using discrete MuJoCo key presses."
            )
            viewer_context = mujoco.viewer.launch_passive(
                backend.model, backend.data, key_callback=keyboard.on_keycode
            )
    terminal_reader = None
    if args.headless and not script:
        # The real arm has no MuJoCo desktop window, but it still needs the
        # same key-down/key-up handling as simulation: a held W/O/etc. must
        # generate one bounded control frame at every control tick.  Pynput
        # provides that when a desktop session is available.  Over SSH or a
        # headless host, preserve the terminal/autorepeat fallback instead.
        desktop_keyboard = HeldKeyboardListener(keyboard, _continuous_keys(config))
        if desktop_keyboard.start():
            print("Continuous keyboard active; keep this desktop session focused.")
        else:
            desktop_keyboard = None
            if sys.stdin.isatty():
                terminal_reader = TerminalKeyboardReader(keyboard)
                terminal_reader.start()
                print("Terminal keyboard active; keep this terminal focused.")
            else:
                print("WARNING: no interactive keyboard input is available.")

    _print_controls(config)
    if args.backend == "real":
        print(
            "REAL BACKEND READY in HOLD: press N to arm from the measured pose; keep E-stop within reach."
        )
    frame = 0
    started = time.monotonic()
    previous_control_s = started
    next_status = started
    rejected_until = 0.0
    last_limit = ""
    recorder = EpisodeRecorder(args.record, config.robot.arm_joints)
    try:
        with viewer_context as viewer:
            while True:
                frame_started = time.monotonic()
                # The real Feetech bus can run slower than the requested
                # simulation rate.  Use elapsed wall time for joint velocity
                # and acceleration limiting so a slow bus does not reduce
                # every physical command to an imperceptible micro-step.
                if args.backend == "real":
                    control_dt_s = min(max(frame_started - previous_control_s, 1e-3), 0.1)
                else:
                    control_dt_s = 1.0 / config.control_rate_hz
                previous_control_s = frame_started
                if viewer is not None and not viewer.is_running():
                    break
                if args.steps and frame >= args.steps:
                    break
                if args.duration_s and time.monotonic() - started >= args.duration_s:
                    break
                if frame < len(script):
                    keyboard.push(script[frame])
                keys = keyboard.drain()
                if desktop_keyboard is not None:
                    keys.extend(desktop_keyboard.held_keys())
                command = controller.consume(keys, state)
                if controller.quit_requested:
                    break

                attempted_position = command.target_position.copy()
                rejected_position = False
                rejected_orientation = False
                tracking_position = False
                tracking_orientation = False
                orientation_requested = np.linalg.norm(command.delta_rotation_rad) > 1e-12
                if command.armed and not command.emergency_stop:
                    if np.linalg.norm(command.delta_position) > 1e-12:
                        tracking_position = (
                            np.linalg.norm(command.target_position - state.tcp_pose7[:3])
                            > config.safety.max_tracking_error_m
                        )
                        if tracking_position:
                            command = controller.reject(command, position=True)
                            rejected_position = True
                        else:
                            assessment = ik_solver.assess_target(
                                state.q,
                                command.target_position,
                                command.target_orientation_xyzw,
                                enforce_orientation=False,
                            )
                            if not assessment.position_reachable:
                                command = controller.reject(command, position=True)
                                rejected_position = True
                    if orientation_requested:
                        tracking_orientation = np.linalg.norm(
                            quaternion_error_rotvec(
                                command.target_orientation_xyzw,
                                state.tcp_pose7[3:7],
                            )
                        ) > np.deg2rad(config.safety.max_orientation_tracking_error_deg)
                        if tracking_orientation:
                            command = controller.reject(command, orientation=True)
                            rejected_orientation = True
                        else:
                            assessment = ik_solver.assess_target(
                                state.q,
                                command.target_position,
                                command.target_orientation_xyzw,
                                enforce_orientation=True,
                            )
                            if not assessment.orientation_reachable:
                                command = controller.reject(command, orientation=True)
                                rejected_orientation = True

                    ik_result = ik_solver.solve(
                        state.q,
                        command.target_position,
                        command.target_orientation_xyzw,
                        control_dt_s,
                        enforce_orientation=orientation_requested,
                    )
                    joint_command = JointCommand(
                        timestamp_s=time.monotonic(),
                        q_target=ik_result.q,
                        gripper_target=command.gripper_target,
                    )
                else:
                    ik_solver.reset_motion()
                    ik_result = _held_result(state, command.target_position)
                    joint_command = JointCommand(
                        timestamp_s=time.monotonic(),
                        q_target=state.q,
                        gripper_target=state.gripper_opening,
                    )

                if isinstance(backend, MujocoBackend):
                    backend.set_target_marker(
                        command.target_position, command.target_orientation_xyzw
                    )
                    if rejected_position or rejected_orientation:
                        backend.show_rejected_target(attempted_position)
                        rejected_until = time.monotonic() + 0.25
                    elif time.monotonic() >= rejected_until:
                        backend.hide_rejected_target()
                if rejected_position or rejected_orientation:
                    labels = []
                    if rejected_position:
                        labels.append("TRACK-POS" if tracking_position else "POS")
                    if rejected_orientation:
                        labels.append("TRACK-ORI" if tracking_orientation else "ORI")
                    last_limit = "+".join(labels)
                # The MuJoCo backend may be stepped continuously in HOLD to
                # keep its viewer responsive. A physical arm must not receive
                # a command, or have its torque enabled, until the operator
                # explicitly arms it. E-STOP exits the loop so ``finally``
                # closes the real backend and drops torque.
                if args.backend == "real" and command.emergency_stop:
                    print("E-STOP requested; releasing the real backend.")
                    break
                if args.backend == "real" and not command.armed:
                    state = backend.state()
                else:
                    state = backend.apply(joint_command)
                physical_tracking_m = float(
                    np.linalg.norm(command.target_position - state.tcp_pose7[:3])
                )
                physical_tracking_orientation = float(
                    np.linalg.norm(
                        quaternion_error_rotvec(
                            command.target_orientation_xyzw,
                            state.tcp_pose7[3:7],
                        )
                    )
                )
                active_tracking_labels = []
                if command.armed and physical_tracking_m > config.safety.max_tracking_error_m:
                    active_tracking_labels.append("TRACK-POS")
                if (
                    command.armed
                    and orientation_requested
                    and physical_tracking_orientation
                    > np.deg2rad(config.safety.max_orientation_tracking_error_deg)
                ):
                    active_tracking_labels.append("TRACK-ORI")
                if active_tracking_labels:
                    # The target remains frozen until the physical arm catches
                    # up.  Keep the reason visible instead of clearing it 250
                    # ms after the rejected key press.
                    last_limit = "+".join(active_tracking_labels)
                elif not (rejected_position or rejected_orientation):
                    last_limit = ""
                recorder.append(
                    state,
                    command,
                    ik_result,
                    keys,
                    position_rejected=rejected_position,
                    orientation_rejected=rejected_orientation,
                )
                if mirror is not None:
                    mirror.update(
                        state,
                        command,
                        ik_result,
                        rejected=(rejected_position or rejected_orientation),
                        attempted_position=attempted_position,
                        limit_label=last_limit,
                    )
                if viewer is not None:
                    viewer.sync()

                now = time.monotonic()
                if now >= next_status:
                    mode = (
                        "E-STOP"
                        if command.emergency_stop
                        else ("ARMED" if command.armed else "HOLD")
                    )
                    print(
                        f"frame={frame:05d} {mode:<6} "
                        f"target={np.array2string(command.target_position, precision=3)} "
                        f"ik={ik_result.error_m * 1000:4.1f}mm "
                        f"track={physical_tracking_m * 1000:4.1f}mm "
                        f"ori={np.rad2deg(ik_result.orientation_error_rad):4.1f}deg "
                        f"limit={last_limit or '-':<7} "
                        f"gripper={command.gripper_target:.2f}"
                    )
                    next_status = now + 1.0
                frame += 1
                if not args.no_realtime:
                    period = 1.0 / config.control_rate_hz
                    remaining = period - (time.monotonic() - frame_started)
                    if remaining > 0:
                        time.sleep(remaining)
    except KeyboardInterrupt:
        print("Interrupted; holding current state.")
    finally:
        recorder.close()
        if terminal_reader is not None:
            terminal_reader.close()
        if desktop_keyboard is not None:
            desktop_keyboard.close()
        if mirror is not None:
            mirror.close()
        backend.close()
    elapsed = time.monotonic() - started
    print(f"finished: frames={frame}, elapsed={elapsed:.2f}s, recorded={recorder.rows}")
    return 0


if __name__ == "__main__":
    sys.exit(teleop_main())

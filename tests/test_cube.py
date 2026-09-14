from __future__ import annotations

import asyncio
import time
from pathlib import Path

import numpy as np
import pytest
from fastapi.testclient import TestClient
from starlette.websockets import WebSocketDisconnect

from r_link.config import DEFAULT_CONFIG_PATH, load_config
from r_link.cube.api import create_app
from r_link.cube.calibration import CalibrationProfile, JointCalibration
from r_link.cube.code import ProgramValidationError, RestrictedProgramValidator, SafeCodeRunner
from r_link.cube.gateway import GatewayConfig, SafetyGateway, SafetyViolation
from r_link.cube.models import CubeRobotState
from r_link.cube.robots import MockRobot, SOARMRobot
from r_link.cube.session import SessionManager
from r_link.cube.settings import CubeSettings
from r_link.cube.teleop import CartesianWebTeleop
from r_link.cube.watchdog import Watchdog

WS_ORIGIN = {"origin": "http://localhost:3000"}
PRODUCTION_WS_ORIGIN = {"origin": "https://lab.r-link.site"}


def profile() -> CalibrationProfile:
    return CalibrationProfile(
        "test-profile",
        tuple(JointCalibration(f"joint_{index}", index, -60, 60, -30, 30) for index in range(1, 6)),
    )


def ready_gateway() -> tuple[MockRobot, SessionManager, SafetyGateway, str, str]:
    robot = MockRobot()
    robot.connect()
    sessions = SessionManager()
    session = sessions.start()
    gateway = SafetyGateway(robot, profile(), sessions, lambda: True, GatewayConfig(2, 5))
    return robot, sessions, gateway, session.session_id, session.token


def test_gateway_enforces_range_delta_and_global_stop() -> None:
    robot, _, gateway, session_id, token = ready_gateway()
    gateway.teleop_step(session_id, token, 1, 1)
    assert robot.positions[0] == 2
    # At a boundary the requested jog is a no-op rather than a fictitious target.
    robot.positions[0] = 30
    assert gateway.teleop_step(session_id, token, 1, 1).joint_positions_deg[0] == 30
    with pytest.raises(SafetyViolation, match="outside safe range"):
        gateway.move_joint(session_id, token, 1, 31, source="test")
    with pytest.raises(SafetyViolation, match="exceeds"):
        gateway.move_joint(session_id, token, 2, 10, source="test")
    gateway.emergency_stop("test")
    assert robot.commands[-1].kind == "STOP"
    with pytest.raises(Exception, match="not active"):
        gateway.teleop_step(session_id, token, 1, -1)


def test_session_is_single_owner_and_watchdog_stops_robot() -> None:
    robot, sessions, gateway, session_id, token = ready_gateway()
    with pytest.raises(Exception, match="already controlled"):
        sessions.start()
    expired: list[str] = []
    watchdog = Watchdog(0.1, lambda sid: (expired.append(sid), gateway.emergency_stop("timeout")))
    watchdog.begin(session_id)
    watchdog.check(now_s=10**9)
    assert expired == [session_id]
    assert robot.commands[-1].kind == "STOP"
    with pytest.raises(Exception, match="not active"):
        sessions.authenticate(session_id, token)


def test_restricted_code_is_ast_validated_and_cancelled_safely() -> None:
    robot, _, gateway, session_id, token = ready_gateway()
    validator = RestrictedProgramValidator(profile(), GatewayConfig(2, 5))
    for source in ("import os", "for x in range(2):\n  robot.home()", "robot.__class__()"):
        with pytest.raises(ProgramValidationError):
            validator.validate(source, robot.get_state())
    with pytest.raises(ProgramValidationError, match="unknown joint"):
        validator.validate("robot.move_joint(99, 1)", robot.get_state())
    program = validator.validate("robot.move_joint(1, 2)\nsleep(1)", robot.get_state())
    runner = SafeCodeRunner(gateway)

    async def run_and_cancel() -> None:
        task = asyncio.create_task(runner.run(program, session_id, token))
        await asyncio.sleep(0.02)
        runner.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task

    asyncio.run(run_and_cancel())
    assert robot.positions[0] == 2


def test_sim_robot_gripper_commands_reach_the_requested_endpoints() -> None:
    from r_link.cube.robots import SimRobot

    robot = SimRobot(load_config())
    robot.connect()
    try:
        assert robot.close_gripper().gripper_opening < 0.01
        assert robot.open_gripper().gripper_opening > 0.99
    finally:
        robot.disconnect()


def cube_settings() -> CubeSettings:
    return CubeSettings(
        robot_backend="mock",
        robot_profile_path=None,
        soarm_config_path=None,
        allowed_origins=("http://localhost:3000",),
        watchdog_timeout_s=1.5,
        heartbeat_interval_s=0.5,
        teleop_step_deg=2,
        max_command_delta_deg=5,
        camera_enabled=False,
        camera_url=None,
        sim_viewer_enabled=False,
        hourly_rate=8,
        currency="USD",
        robot_location="Lima, Peru",
        request_demo_url=None,
        node_id="test-cube",
        node_name="Test Cube",
        teleop_config_path=Path(DEFAULT_CONFIG_PATH),
    )


def test_api_session_websocket_stop_and_static_frontend() -> None:
    with TestClient(create_app(cube_settings())) as client:
        health = client.get("/health")
        assert health.status_code == 200
        assert health.json()["status"] == "AVAILABLE"
        assert client.get("/docs/cube").status_code == 200
        session = client.post("/api/session/start").json()
        response = client.post("/api/session/start")
        assert response.status_code == 403
        with client.websocket_connect(
            f"/ws/session/{session['session_id']}?token={session['token']}", headers=WS_ORIGIN
        ) as socket:
            assert socket.receive_json()["type"] == "connected"
            socket.send_json({"type": "teleop_keydown", "joint": 1, "direction": 1})
            assert socket.receive_json()["state"]["joints"]["shoulder_pan"] == 2
            socket.send_json({"type": "gripper_open"})
            assert socket.receive_json()["state"]["gripper_opening"] == 1
        preflight = client.post(
            "/api/code/run",
            json={**session, "source": "robot.move_joint(1, 2)", "run_on_real": False},
        )
        assert preflight.status_code == 200
        assert preflight.json()["preflight_passed"] is True
        assert preflight.json()["run_started"] is True
        for _ in range(20):
            if client.get("/api/robot").json()["joints"]["shoulder_pan"] == 2:
                break
            time.sleep(0.01)
        assert client.get("/api/robot").json()["joints"]["shoulder_pan"] == 2
        # A finite-command socket may reconnect during the watchdog window;
        # session teardown remains explicit through the authenticated endpoint.
        assert client.post("/api/session/end", json=session).status_code == 200


def test_websocket_can_reconnect_within_the_same_active_session() -> None:
    with TestClient(create_app(cube_settings())) as client:
        session = client.post("/api/session/start").json()
        url = f"/ws/session/{session['session_id']}?token={session['token']}"
        with client.websocket_connect(url, headers=WS_ORIGIN) as socket:
            assert socket.receive_json()["type"] == "connected"
        with client.websocket_connect(url, headers=WS_ORIGIN) as socket:
            assert socket.receive_json()["type"] == "connected"
            socket.send_json({"type": "heartbeat"})
            assert socket.receive_json()["type"] == "heartbeat"
        assert client.post("/api/session/end", json=session).status_code == 200


def test_cartesian_web_step_uses_ik_and_returns_feedback() -> None:
    settings = CubeSettings(**{**cube_settings().__dict__, "cartesian_teleop_enabled": True})
    with TestClient(create_app(settings)) as client:
        session = client.post("/api/session/start").json()
        with client.websocket_connect(
            f"/ws/session/{session['session_id']}?token={session['token']}", headers=WS_ORIGIN
        ) as socket:
            assert socket.receive_json()["type"] == "connected"
            socket.send_json({"type": "cartesian_step", "direction": [1, 0, 0]})
            response = socket.receive_json()
            assert response["type"] == "robot_state"
            assert response["teleop"]["ik_error_mm"] < 2.5
            assert response["state"]["joints"] != {
                "shoulder_pan": 0.0,
                "shoulder_lift": 0.0,
                "elbow_flex": 0.0,
                "wrist_flex": 0.0,
                "wrist_roll": 0.0,
            }


def test_websocket_rejects_bad_origin_and_logs_reason(caplog: pytest.LogCaptureFixture) -> None:
    with TestClient(create_app(cube_settings())) as client:
        session = client.post("/api/session/start").json()
        url = f"/ws/session/{session['session_id']}?token={session['token']}"
        with (
            pytest.raises(WebSocketDisconnect) as rejection,
            client.websocket_connect(url, headers={"origin": "https://untrusted.example"}),
        ):
            pass
        assert rejection.value.code == 4403
    assert "WS REJECT reason=invalid_origin" in caplog.text


def test_websocket_rejections_log_authentication_reason(caplog: pytest.LogCaptureFixture) -> None:
    with TestClient(create_app(cube_settings())) as client:
        session = client.post("/api/session/start").json()

        def reject(session_id: str, token: str) -> None:
            with (
                pytest.raises(WebSocketDisconnect) as rejection,
                client.websocket_connect(
                    f"/ws/session/{session_id}?token={token}", headers=WS_ORIGIN
                ),
            ):
                pass
            assert rejection.value.code == 4403

        reject("unknown-session", session["token"])
        reject(session["session_id"], "wrong-token")
        assert client.post("/api/session/end", json=session).status_code == 200
        reject(session["session_id"], session["token"])

    assert "WS REJECT reason=unknown_session" in caplog.text
    assert "WS REJECT reason=invalid_token" in caplog.text
    assert "WS REJECT reason=inactive_session" in caplog.text
    assert session["token"] not in caplog.text


def test_session_authentication_reasons_do_not_include_tokens() -> None:
    sessions = SessionManager()
    session = sessions.start()
    assert sessions.authentication_failure_reason(session.session_id, session.token) is None
    assert sessions.authentication_failure_reason("other-session", session.token) == "unknown_session"
    assert sessions.authentication_failure_reason(session.session_id, "wrong-token") == "invalid_token"
    sessions.force_stop()
    assert sessions.authentication_failure_reason(session.session_id, session.token) == "inactive_session"


def test_production_websocket_session_lifecycle_uses_fresh_start_credentials() -> None:
    """Regression: POST credentials, not a restored browser session, own the WS."""

    settings = CubeSettings(
        **{
            **cube_settings().__dict__,
            "allowed_origins": ("https://lab.r-link.site", "https://r-link.site"),
            "cartesian_teleop_enabled": True,
        }
    )
    with TestClient(create_app(settings)) as client:
        # This response is the only source for both path credentials below.
        started = client.post("/api/session/start")
        assert started.status_code == 200
        session = started.json()
        url = f"/ws/session/{session['session_id']}?token={session['token']}"

        with client.websocket_connect(url, headers=PRODUCTION_WS_ORIGIN) as socket:
            assert socket.receive_json()["type"] == "connected"
            socket.send_json({"type": "heartbeat"})
            assert socket.receive_json()["type"] == "heartbeat"
            socket.send_json({"type": "cartesian_step", "direction": [1, 0, 0]})
            response = socket.receive_json()
            assert response["type"] == "robot_state"
            assert response["teleop"]["ik_error_mm"] < 2.5

        # The browser disconnect is followed by explicit authenticated teardown.
        assert client.post("/api/session/end", json=session).status_code == 200


def test_cartesian_web_reuses_desktop_target_across_steps() -> None:
    config = load_config()
    robot = MockRobot(config.robot.arm_joints)
    robot.connect()
    sessions = SessionManager()
    session = sessions.start()
    gateway = SafetyGateway(robot, None, sessions, lambda: True, GatewayConfig(2, 5))
    teleop = CartesianWebTeleop(gateway, config, step_m=0.004)

    first = teleop.step(session.session_id, session.token, [1, 0, 0])
    second = teleop.step(session.session_id, session.token, [1, 0, 0])

    # The physical joints move only a bounded prefix toward the first target,
    # but the session's Cartesian target advances exactly as desktop W does.
    assert np.allclose(second.requested_position_m - first.requested_position_m, [0.004, 0, 0])


def test_cartesian_web_rebases_on_measured_tcp_when_axis_changes() -> None:
    config = load_config()
    robot = MockRobot(config.robot.arm_joints)
    robot.connect()
    sessions = SessionManager()
    session = sessions.start()
    gateway = SafetyGateway(robot, None, sessions, lambda: True, GatewayConfig(2, 5))
    teleop = CartesianWebTeleop(gateway, config, step_m=0.004)

    teleop.step(session.session_id, session.token, [1, 0, 0])
    # Simulate an actuator that has not yet reached the prior X goal.
    robot.positions.fill(0.0)
    measured_before = teleop.ik.forward_position(np.deg2rad(robot.positions))
    changed_axis = teleop.step(session.session_id, session.token, [0, 1, 0])

    assert np.allclose(
        changed_axis.requested_position_m,
        measured_before + np.array([0.0, 0.004, 0.0]),
    )
    assert np.allclose(
        changed_axis.achieved_position_m,
        teleop.ik.forward_position(np.deg2rad(changed_axis.state.joint_positions_deg)),
    )
    assert changed_axis.as_dict()["tracking_error_mm"] == pytest.approx(
        1000 * np.linalg.norm(
            changed_axis.requested_position_m - changed_axis.achieved_position_m
        )
    )


def test_cartesian_horizon_clips_instead_of_rejecting_a_valid_ik_prefix() -> None:
    _, _, gateway, session_id, token = ready_gateway()
    state = gateway.move_joint_targets(
        session_id,
        token,
        np.array([20.0, -20.0, 0.0, 0.0, 0.0]),
        source="test",
    )
    assert np.allclose(state.joint_positions_deg, [5.0, -5.0, 0.0, 0.0, 0.0])


def test_cartesian_only_physical_mode_does_not_enable_direct_joints_or_code() -> None:
    config = load_config("configs/teleop_so100_real.yaml")
    robot = MockRobot(config.robot.arm_joints)
    robot.connect()
    sessions = SessionManager()
    session = sessions.start()
    gateway = SafetyGateway(robot, None, sessions, lambda: True, GatewayConfig(2, 5))

    result = CartesianWebTeleop(gateway, config, step_m=0.004).step(
        session.session_id, session.token, [1, 0, 0]
    )
    assert result.ik_error_m < config.ik.reachability_position_tolerance_m
    with pytest.raises(SafetyViolation, match="direct joint and code control are disabled"):
        gateway.teleop_step(session.session_id, session.token, 1, 1)


def test_cartesian_web_allows_return_from_measured_pose_just_below_workspace() -> None:
    config = load_config("configs/teleop_so100_real.yaml")
    robot = MockRobot(config.robot.arm_joints)
    # This is a real measured pose whose FK TCP is z=25 mm, below the nominal
    # 35 mm workspace floor. A lateral move must not be rejected merely
    # because its unchanged z coordinate is still below that conservative box.
    robot.positions[:] = [-2.989, -99.352, 86.384, 68.86, -1.67]
    robot.connect()
    sessions = SessionManager()
    session = sessions.start()
    gateway = SafetyGateway(robot, None, sessions, lambda: True, GatewayConfig(2, 5))

    result = CartesianWebTeleop(gateway, config, step_m=0.004).step(
        session.session_id, session.token, [1, 0, 0]
    )
    assert result.ik_error_m < config.ik.reachability_position_tolerance_m


def test_visual_home_returns_to_configured_reference_through_bounded_steps() -> None:
    settings = CubeSettings(**{**cube_settings().__dict__, "cartesian_teleop_enabled": True})
    with TestClient(create_app(settings)) as client:
        runtime = client.app.state.runtime
        assert isinstance(runtime.robot, MockRobot)
        target_deg = np.rad2deg(runtime.app_config.robot.visual_home_q_rad)
        # One command is enough for a mock, but it still travels through the
        # same 5-degree gateway horizon as the physical node.
        runtime.robot.positions[:] = target_deg - np.array([4.0, 0.0, 0.0, 0.0, 0.0])
        session = client.post("/api/session/start").json()
        url = f"/ws/session/{session['session_id']}?token={session['token']}"
        with client.websocket_connect(url, headers=WS_ORIGIN) as socket:
            assert socket.receive_json()["type"] == "connected"
            socket.send_json({"type": "visual_home"})
            events = [socket.receive_json(), socket.receive_json(), socket.receive_json()]
            assert events[0]["type"] == "visual_home_started"
            assert any(event["type"] == "visual_home_progress" for event in events)
            assert any(event["type"] == "visual_home_complete" for event in events)
        assert np.allclose(runtime.robot.positions, target_deg)
        assert client.post("/api/session/end", json=session).status_code == 200


def test_watchdog_can_park_at_visual_home_before_torque_off() -> None:
    settings = CubeSettings(
        **{
            **cube_settings().__dict__,
            "cartesian_teleop_enabled": True,
            "watchdog_timeout_s": 0.05,
            "watchdog_return_visual_home": True,
        }
    )
    with TestClient(create_app(settings)) as client:
        runtime = client.app.state.runtime
        assert isinstance(runtime.robot, MockRobot)
        target_deg = np.rad2deg(runtime.app_config.robot.visual_home_q_rad)
        runtime.robot.positions[:] = target_deg - np.array([4.0, 0.0, 0.0, 0.0, 0.0])
        assert client.post("/api/session/start").status_code == 200
        # No heartbeat: the watchdog must locally park, then perform STOP.
        time.sleep(0.6)
        assert np.allclose(runtime.robot.positions, target_deg)
        assert runtime.gateway is not None and runtime.gateway.stop_active
        assert client.get("/api/node/status").json()["status"] == "STOPPED"


def test_soarm_without_config_stays_not_ready() -> None:
    settings = cube_settings()
    settings = CubeSettings(**{**settings.__dict__, "robot_backend": "soarm"})
    with TestClient(create_app(settings)) as client:
        response = client.get("/health")
        assert response.status_code == 200
        assert response.json()["status"] == "NOT_READY"
        assert "SOARM_CONFIG_PATH" in response.json()["reason"]


def test_soarm_stop_drops_backend_even_if_the_bus_is_unreadable() -> None:
    class UnreadableBackend:
        closed = False

        def state(self):
            raise RuntimeError("power removed")

        def close(self) -> None:
            self.closed = True

    robot = SOARMRobot(load_config(), "configs/so100_real.yaml")
    backend = UnreadableBackend()
    robot._backend = backend  # type: ignore[assignment]
    robot._last_state = CubeRobotState(
        joint_names=robot.config.robot.arm_joints,
        joint_positions_deg=[1, 2, 3, 4, 5],
        gripper_opening=0.2,
        connected=True,
    )

    state = robot.stop()

    assert backend.closed
    assert not state.connected
    assert not robot.is_connected()

# R//LINK Cube #001 operating model

## Control path

```
Browser UI / REST / WebSocket
        -> SessionManager + CartesianWebTeleop or SafeCodeRunner
        -> SafetyGateway
        -> RobotInterface (SimRobot | MockRobot | SOARMRobot)
        -> MuJoCo or the SO-100 serial backend
```

`SafetyGateway` is the only Cube path that can cause a robot adapter motion. It
requires the single active session token, an alive watchdog, a connected robot,
and no global STOP. It validates the selected joint, calibrated safe range, and
maximum per-command delta. Teleop halts at a boundary; it does not invent a
reachable point or silently clamp a code command.

The browser arrows are Cartesian, not raw joint buttons: a finite XYZ request
is evaluated by MuJoCo IK with free orientation, then the complete vector is
checked by the gateway before one backend call. This reuses the same model
limits that validate the desktop teleop. The legacy `r-link-teleop` command
remains available for local development.

## Runtime modes

- `ROBOT_BACKEND=sim` is the default. It wraps the existing MuJoCo backend and
  derives limits from the loaded simulation model.
- `ROBOT_BACKEND=mock` is deterministic and records commands for tests and UI
  integration without MuJoCo or serial hardware.
- `ROBOT_BACKEND=soarm` uses `SOARMRobot`, the only adapter that imports the
  LeRobot/Feetech backend. It needs `SOARM_CONFIG_PATH` and a valid,
  per-assembled-arm `ROBOT_PROFILE_PATH`. Missing/invalid inputs leave the API
  running as `NOT_READY`; they never fall back to guessed servo limits.
- Physical startup performs only a serial handshake and calibration check. It
  deliberately does not call LeRobot's generic follower configuration, which
  toggles torque and controller settings. On its first accepted command,
  R//LINK writes the bounded targets before enabling torque, so an old servo
  `Goal_Position` cannot be executed on connection.

## Session and failure behavior

- Exactly one random-token session may be active. A second request receives an
  authorization error.
- Browser socket disconnect, session end, code cancellation, global STOP, node
  shutdown, or watchdog timeout sends `stop()` through `SafetyGateway`. On a
  physical SO-ARM this disables torque and releases the serial backend; a node
  restart and fresh session are required before any reconnection.
- The browser sends heartbeats every 400 ms. The default timeout is 1.5 seconds.
- A lost Feetech status packet is treated as an emergency stop immediately;
  the socket receives an error, torque is released when possible, and the node
  must be restarted after physical inspection.
- STOP marks the session stopped. The next operator must request a new session,
  which is the explicit software re-arm. It is not a substitute for physical
  inspection or an emergency-stop circuit.

## Restricted code and preflight

The parser uses Python AST only; it never calls `exec`. It accepts standalone
`robot.home()`, `robot.move_joint(integer, number)`, `robot.open_gripper()`,
`robot.close_gripper()`, and `sleep(0..10)`. Imports, attributes other than
these robot calls, loops, assignments, keywords, dynamic values, and all other
syntax are rejected with a line number.

`POST /api/code/run` first runs the validated program in a new isolated
`SimRobot`. In `ROBOT_BACKEND=sim`, a passed preflight then starts the same
validated program in the node's live `SimRobot`, through `SafetyGateway`; with
`SIM_VIEWER_ENABLED=true` this is the exact MuJoCo window the operator sees. A
physical request must explicitly set `run_on_real: true` and present the
matching successful preflight identifier and exact source digest. Cancellation
is cooperative during sleep and sends a safe stop.

## Local run

```bash
cd R_LINK
uv sync --extra dev --extra web
scripts/start-cube.sh
# Visit http://127.0.0.1:8000
```

To see the same simulation instance controlled by the browser rather than the
separate legacy desktop teleop, set `SIM_VIEWER_ENABLED=true` in `.env` and use
`scripts/start-cube.sh`. Do not run `r-link-teleop` at the same time expecting
it to mirror Cube: it owns a different MuJoCo process and its `O`/`P` keys only
control that legacy process.

The static UI now lives in the separate `r-link-web` repository. For local
development, keep this node on port 8000 and run `r-link-web/scripts/start-frontend-dev.sh`.
Deploy the root of `r-link-web` to Cloudflare Pages. Its `config.local.js` is
generated from `PUBLIC_API_URL`, `PUBLIC_WS_URL`, and `PUBLIC_CAMERA_URL`; all
three are public browser values, not credentials.

## Calibration gate for a real SO-100

Copy `configs/cube/calibration.example.yaml` to an ignored real profile only
after measuring direction, zero, physical stop, and conservative software safe
range for every assembled joint. The calibration loader also checks that the
safe range lies inside the physical range. Follow `docs/SERVO_IDS_SO100.md`
before real configuration. Manual assembly, torque/current checks, physical
E-stop validation, camera hardware, Cloudflare account provisioning, and a
real-robot smoke test are intentionally not automated by this repository.

## Demo verification and shutdown

1. With `ROBOT_BACKEND=sim`, start the node and confirm `GET /health` reports
   `AVAILABLE`, backend `sim`, calibration loaded, and watchdog active.
2. Start a browser session. Press a joint key and release it; the state should
   change by one configured step and a release sends a stop. Press **STOP ALL
   MOTION** and confirm further movement is rejected until a new session.
3. Run **Validate**, then **Run in simulation** for the supplied code. The
   server reports a preflight ID and final simulated state. `Run on real robot`
   remains disabled outside the `soarm` backend and always needs a matching
   preflight plus browser confirmation.
4. To test the watchdog in sim, start a session then close the browser tab or
   stop heartbeats for longer than `WATCHDOG_TIMEOUT_MS`; the node emits a
   watchdog event and calls stop. Start a new session only after inspection.
5. Shut down with Ctrl-C on the node; its lifecycle sends a gateway stop before
   disconnecting. For hardware, additionally use the physical emergency stop
   and remove servo power according to the local lab procedure.

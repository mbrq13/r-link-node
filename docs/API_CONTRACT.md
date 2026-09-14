# Cube #001 API contract

The node is an authenticated control API, not a public serial bridge. Every
motion request reaches the robot only through `SafetyGateway`.

| Endpoint | Purpose |
|---|---|
| `GET /health` | Node readiness, backend, calibration, watchdog and camera summary. |
| `GET /api/node/status` | Product/node metadata and current safe status. |
| `GET /api/robot` | Current measured robot state. |
| `POST /api/session/start` | Acquire the one active control session. |
| `POST /api/session/end` | Stop motion and invalidate the active session. |
| `POST /api/robot/stop` | Global software STOP for the authenticated session. |
| `POST /api/code/validate` | Parse the restricted robot language without motion. |
| `POST /api/code/run` | Simulation preflight, live simulation, or explicit real execution. |
| `POST /api/code/cancel` | Cancel code and stop session motion. |

The browser opens `WS /ws/session/{session_id}?token=...` after starting a
session. It sends heartbeats and finite teleoperation intent; the node returns
robot state, runner events, watchdog notifications and errors.

## Cartesian browser teleoperation

The cockpit's arrow controls send `{"type":"cartesian_step","direction":[x,y,z]}`.
Exactly one component must be `-1` or `1`; the node converts it to one bounded
TCP step in the base frame. It reads the measured joints, checks the configured
workspace, solves position-priority IK against the vendored MuJoCo model (URDF
joint ranges), checks the complete resulting joint vector against the physical
per-command horizon, and only then writes one coherent arm target. Translation
does not constrain gripper orientation.

This feature is enabled automatically for `sim` and `mock`, but **requires**
`CARTESIAN_TELEOP_ENABLED=true` for `ROBOT_BACKEND=soarm`. That is deliberate:
an Internet-exposed physical node must first be protected by Cloudflare Access.
The response includes requested/achieved TCP coordinates and `ik_error_mm`.
`gripper_step` is likewise finite and uses the configured gripper step size.

The static frontend lives in `r-link-web`. In production it uses HTTPS/WSS to
the node through Cloudflare Tunnel. Allow only its exact origin in
`ALLOWED_ORIGINS`.

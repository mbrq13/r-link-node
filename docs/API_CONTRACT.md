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

The static frontend lives in `r-link-web`. In production it uses HTTPS/WSS to
the node through Cloudflare Tunnel. Allow only its exact origin in
`ALLOWED_ORIGINS`.

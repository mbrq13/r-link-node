# R//LINK Node

**Supervised remote control for physical robots.** R//LINK connects a web interface to a node running beside a robot. The first node, **Cube #001**, controls a SO-ARM and exposes status, Cartesian teleoperation, and restricted program execution. The same runtime supports MuJoCo, a deterministic mock backend, and a physical arm through LeRobot/Feetech.

The public site and operator cockpit live in [r-link-web](https://github.com/mbrq13/r-link-web). This repository contains the node runtime, API, motion limits, and hardware setup guides.

![R//LINK Node control flow](docs/assets/control-plane.svg)

## Physical operation

[![Animated preview of Cube #001 remote teleoperation](https://raw.githubusercontent.com/mbrq13/r-link-web/main/docs/assets/teleoperation-preview.gif)](https://r-link.site/demo.html)

**[Watch the full operation video](https://r-link.site/demo.html)** · [Explore the web interface](https://github.com/mbrq13/r-link-web)

The recording shows a real session from a phone: workspace camera, XYZ and gripper controls, node status, and a visible stop action. Cube #001 is the first operated node; the repository does not claim a public fleet of robots.

## How it works

```mermaid
flowchart LR
    A[Operator in R//LINK Web] -->|HTTPS: status and session| B[Node API]
    A -->|WebSocket: heartbeat and commands| B
    C[MJPEG camera] -->|Observation video| A
    B --> D[Single session and watchdog]
    D --> E[SafetyGateway]
    E --> F[IK and motion limits]
    F --> G[MuJoCo / mock / physical SO-ARM]
    G -->|Measured state| B
    B -->|Restricted program| H[Validation and MuJoCo preflight]
    H -->|Authorized execution| E
```

- **Motion:** the browser requests finite Cartesian steps. The node solves IK, checks motion limits, and sends joint targets. The browser never writes to the servo bus.
- **Session:** one operator controls the node at a time. WebSocket loss, missed heartbeats, STOP, or session end stop motion through `SafetyGateway`.
- **Code:** only a small set of `robot.*` calls and `sleep()` is accepted. Physical execution requires validation, a MuJoCo preflight, and explicit confirmation.
- **Video:** the camera is published separately. Camera availability is visible in the web interface and does not grant motion authority.

Read the [operating and safety model](docs/CUBE_001.md) and [API contract](docs/API_CONTRACT.md) for implementation details.

## Quick start: node and web in simulation

Requirements: Python 3.10 or newer, [`uv`](https://docs.astral.sh/uv/), and a browser. The web interface needs the sibling repository.

```bash
git clone https://github.com/mbrq13/r-link-node.git
git clone https://github.com/mbrq13/r-link-web.git
cd r-link-node
uv sync --extra web --extra dev
cp .env.example .env
scripts/start-cube.sh
```

In another terminal, from the directory containing both repositories:

```bash
cd r-link-web
PUBLIC_API_URL=http://127.0.0.1:8000 \
PUBLIC_WS_URL=ws://127.0.0.1:8000 \
scripts/prepare-frontend-config.sh
scripts/start-frontend-dev.sh
```

Open `http://127.0.0.1:3000` and check node health at `http://127.0.0.1:8000/health`. The default `ROBOT_BACKEND=sim` runs MuJoCo. To see the same simulation instance controlled by the browser, set `SIM_VIEWER_ENABLED=true` in `.env` before starting the node. The keyboard command below starts a **separate** MuJoCo process.

## Local keyboard teleoperation

```bash
uv run r-link-teleop
```

| Keys | Action |
| --- | --- |
| `W/S`, `A/D`, `R/F` | Move the TCP along X, Y, and Z |
| `U/M`, `I/K`, `J/L` | Adjust roll, pitch, and yaw |
| `O/P` | Open and close the gripper |
| `T` | Toggle precision mode |
| `Space`, `Esc`, `N` | Hold, logical emergency stop, and rearm |
| `H`, `Q` | Return home and quit |

The controller enforces workspace, joint, speed, and acceleration limits. Its IK prioritizes XYZ because the SO-100 arm has five degrees of freedom. To inspect state in Viser or record a CSV episode:

```bash
uv run --extra viser r-link-teleop --viser --viser-port 8080
uv run r-link-teleop --record outputs/episode_001.csv
```

## Physical arm and remote deployment

The `soarm` backend needs a serial port configuration and an accessible physical stop. Direct joint motion and physical code execution require measured joint ranges. Cartesian only operation can be enabled separately with model limits and a per command physical horizon. The node stays on the robot host; Cloudflare Tunnel and Access provide a protected remote route. Follow these guides in order:

1. [Servo IDs and preparation](docs/SERVO_IDS_SO100.md) and [physical SO-100 setup](docs/REAL_SO100.md).
2. [Remote web operation](docs/REMOTE_WEB_DEMO.md) and [MJPEG camera](docs/CAMERA_MJPEG.md).
3. [LattePanda runbook](docs/LATTEPANDA_RUNBOOK.md) and [tunnel setup](cloudflare/README.md).

`ROBOT_BACKEND=soarm` never invents joint limits when calibration is missing. Physical Cartesian teleoperation requires `CARTESIAN_TELEOP_ENABLED=true` after the node endpoint is protected.

## Development and documentation

```bash
bash scripts/check.sh
```

This runs lint, tests, asset validation, and a reproducible headless MuJoCo session. The required model and meshes are included in `assets/vendor/so101/`, with [provenance and license details](assets/README.md).

- [Local controller architecture](docs/ARCHITECTURE.md)
- [Cube #001 operating model](docs/CUBE_001.md)
- [REST and WebSocket contract](docs/API_CONTRACT.md)
- [Technical research and references](docs/STATE_OF_ART.md)

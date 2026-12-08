# Remote web operation: Cube #001

The public page does not open USB or expose a serial port. The control route is:

```text
https://lab.r-link.site (Cloudflare Pages)
  → HTTPS / WebSocket
https://cube.r-link.site (Cloudflare Tunnel + Access)
  → http://127.0.0.1:8000 (robot host)
  → SafetyGateway → SO-100
```

## Start the physical node locally

Clear the workspace and keep motor power and the physical stop reachable. Do not run `r-link-teleop`, `inspect_so100_state.py`, MuJoCo, or another process that opens `/dev/ttyACM0` at the same time. The physical configuration uses the arm's own calibration and the limits in `teleop_so100_real.yaml`. Do not use the debugging profile or temporary commissioning profile for normal remote operation.

If you already measured an operating range profile for this arm, set `ROBOT_PROFILE_PATH`. Without that profile, the node may start **only** with `CARTESIAN_TELEOP_ENABLED=true`: restricted code and direct joint motion stay disabled. Browser arrows are checked against MuJoCo/URDF feasibility and a per command physical horizon. A temporary ± degree commissioning range is never treated as an operating range.

From the directory containing both repositories:

```bash
cd r-link-node

ROBOT_BACKEND=soarm \
SOARM_CONFIG_PATH="$PWD/configs/so100_real.yaml" \
TELEOP_CONFIG_PATH="$PWD/configs/teleop_so100_real.yaml" \
CARTESIAN_TELEOP_ENABLED=true \
CARTESIAN_STEP_M=0.004 \
MAX_COMMAND_DELTA=5.0 \
ALLOWED_ORIGINS="https://lab.r-link.site,https://r-link.site" \
uv run --extra real --extra web r-link-cube --host 127.0.0.1 --port 8000
```

When the measured profile is ready, add it to the same environment:

```bash
ROBOT_PROFILE_PATH="/PRIVATE/PATH/soarm-001-operating-profile.yaml"
```

`CARTESIAN_STEP_M=0.004` requests a 4 mm step. Do not raise `MAX_COMMAND_DELTA` for Internet access: it is an independent barrier between IK and the servo driver. The node should log `CARTESIAN WEB TELEOP ENABLED` and `NODE READY`. Check `curl http://127.0.0.1:8000/health` locally before starting the tunnel.

The `configs/teleop_so100_web_physical_demo.yaml` profile was used for supervised physical investigation with only a floor on the workspace Z axis. It still keeps URDF joint limits and the per servo horizon. Use it only with the arm under physical supervision.

## Cloudflare Tunnel and Access

1. In Cloudflare Zero Trust, create a **Self-hosted** application for `cube.r-link.site` with an *Allow* policy limited to authorized operators. Do this before starting the tunnel.
2. Create a tunnel on the robot host using `cloudflare/config.example.yml` as a template:

   ```yaml
   ingress:
     - hostname: cube.r-link.site
       service: http://127.0.0.1:8000
     - service: http_status:404
   ```

3. Run `cloudflared tunnel --config /path/to/config.yml run`. Do not open port 8000 on the router or bind the API to `0.0.0.0`.
4. From a phone with Access authorization, visit `https://cube.r-link.site/health`. It should first request Cloudflare Access login and then return JSON. Verify that an unauthorized visitor cannot reach the endpoint.

Cloudflare Access protects the public edge. The temporary Cube session token remains in browser memory, and the watchdog stops arm motion if heartbeats are lost.

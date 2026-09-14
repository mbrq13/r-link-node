# R//LINK node on LattePanda

This runbook moves the same R//LINK node that was validated on the development
computer to a LattePanda. Cloudflare Pages continues serving the frontend; the
LattePanda runs the node API, camera publisher, and Cloudflare Tunnel.

Do not run the development computer and LattePanda against the same physical
servo bus at the same time. Keep the existing USB adapter/controller, servo
bus, and dedicated 5 V motor supply; only move the USB cable to the LattePanda.

## 1. Update the two cloned repositories

Assume the repositories are in `~/R_LINK`. Adjust that prefix if needed.

```bash
cd ~/R_LINK/r-link-node
git pull --ff-only
source "$HOME/.local/bin/env"
uv sync --extra real --extra web
uv run r-link-validate-assets

cd ~/R_LINK/r-link-web
git pull --ff-only
```

`r-link-web` is source code for Cloudflare Pages; it does not need to run on
the LattePanda.

## 2. Prepare the local-only SO-100 configuration

`configs/so100_real.yaml` is intentionally ignored by Git because its serial
port belongs to the local machine. Create it only if it does not exist:

```bash
cd ~/R_LINK/r-link-node
test -f configs/so100_real.yaml || cp configs/so100_real.example.yaml configs/so100_real.yaml
```

Connect the same USB adapter/controller used on the development computer, then
identify its device path:

```bash
ls -l /dev/ttyACM* /dev/ttyUSB* 2>/dev/null
```

Edit the local configuration and set the discovered path. For example:

```bash
nano configs/so100_real.yaml
```

```yaml
port: /dev/ttyACM0
```

The committed `configs/robots/soarm-001/lerobot/soarm-001.json` applies only
to this same calibrated physical arm. Do not use it for another SO-100.

## 3. Read-only servo check

Replace the port if the previous step found another one. This command does not
write EEPROM, torque, goals, or motion targets:

```bash
cd ~/R_LINK/r-link-node

uv run --extra real python scripts/scan_so100_motor_ids.py \
  --port /dev/ttyACM0 \
  --expect-so100
```

Expected result:

```text
SO-100 bus verified: IDs 1, 2, 3, 4, 5, 6
```

If Linux reports permission denied:

```bash
sudo usermod -aG dialout "$USER"
sudo reboot
```

## 4. Terminal A — camera publisher

Find the C920 device:

```bash
v4l2-ctl --list-devices
```

Replace `/dev/video2` with the reported C920 device:

```bash
cd ~/R_LINK/r-link-node
source "$HOME/.local/bin/env"

CAMERA_DEVICE=/dev/video2 \
CAMERA_SIZE=1280x720 \
CAMERA_FPS=20 \
scripts/start_c920_mjpeg_stream.sh
```

In another terminal, confirm the local publisher before exposing it publicly:

```bash
curl http://127.0.0.1:8081/health
```

## 5. Terminal B — SO-100 node

Before running this command: clear the workspace, keep physical stop/power
reachable, and ensure no other process is using the serial adapter.

```bash
cd ~/R_LINK/r-link-node
source "$HOME/.local/bin/env"

ROBOT_BACKEND=soarm \
SOARM_CONFIG_PATH="$PWD/configs/so100_real.yaml" \
TELEOP_CONFIG_PATH="$PWD/configs/teleop_so100_web_physical_demo.yaml" \
CARTESIAN_TELEOP_ENABLED=true \
CARTESIAN_STEP_M=0.004 \
MAX_COMMAND_DELTA=5.0 \
WATCHDOG_TIMEOUT_MS=5000 \
CAMERA_ENABLED=true \
CAMERA_URL="https://camera.r-link.site/stream.mjpg" \
ALLOWED_ORIGINS="https://lab.r-link.site,https://r-link.site" \
uv run --extra real --extra web r-link-cube --host 127.0.0.1 --port 8000
```

Expected startup lines include:

```text
ROBOT BACKEND SOARM
CARTESIAN WEB TELEOP ENABLED step_mm=4.0
NODE READY backend=soarm
```

Verify the node from a third terminal:

```bash
curl http://127.0.0.1:8000/api/node/status
```

## 6. Verify physical web teleoperation locally

Open `https://lab.r-link.site`, start one session, and test in this order:

1. Tap `X +` once and release it.
2. Hold `X +` for less than one second, then release it.
3. Test `Y +`, `Y -`, `Z +`, and `Z -` one at a time.
4. Verify gripper open/close.

The browser keys and controls match:

```text
W / X+  = +X       S / X-  = -X
A / Y+  = +Y       D / Y-  = -Y
R / Z+  = +Z       F / Z-  = -Z
```

`MAX_COMMAND_DELTA=5.0` is a per-servo horizon in degrees, not a 5 mm TCP
limit. A `CARTESIAN HORIZON CLIPPED` log means the next actuator goal was
bounded and the held control continues approaching the same Cartesian target.
It is not a rejected web command.

## 7. Terminal C — Cloudflare Tunnel

Do this only after the local API and camera checks work. Stop the development
computer's Tunnel before moving `cube.r-link.site` and `camera.r-link.site` to
the LattePanda.

For a dashboard-managed Tunnel, create `r-link-lattepanda` in Cloudflare Zero
Trust and run the token command displayed by Cloudflare:

```bash
cloudflared tunnel run --token "PASTE_THE_CLOUDFLARE_TOKEN_HERE"
```

Never paste that token into Git, this document, or chat. Configure these public
hostnames in the Tunnel dashboard:

```text
cube.r-link.site    → http://127.0.0.1:8000
camera.r-link.site  → http://127.0.0.1:8081
```

Keep Cloudflare Access enabled for both hostnames. The browser at
`lab.r-link.site` is the UI; it never opens serial hardware directly.

## Normal shutdown

End the browser session first. Then stop node, camera publisher, and Tunnel
with `Ctrl+C`. A watchdog timeout intentionally stops physical motion if the
browser heartbeat disappears.

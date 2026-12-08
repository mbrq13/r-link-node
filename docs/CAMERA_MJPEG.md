# Remote camera: Cube #001

The current R//LINK video path uses MJPEG. It is straightforward, browser compatible, and separate from the SO-100 control process. It does not replace a low latency WebRTC stream.

The server returns `multipart/x-mixed-replace`: an open stream of images that updates in the browser. It is not a downloadable recording.

A Logitech C920 was detected on `/dev/video2` on the original host. Find the device path on your own machine before starting the publisher. The script binds the camera only to loopback:

```bash
cd r-link-node
CAMERA_DEVICE=/dev/video2 scripts/start_c920_mjpeg_stream.sh
```

Check local health before exposing it:

```bash
curl http://127.0.0.1:8081/health
```

The camera process does not open the servo bus. You can stop it with `Ctrl+C` without stopping the robot node.

## Cloudflare Tunnel and Access

Add a second ingress rule to the private tunnel configuration. Do not open port 8081 on the router.

```yaml
ingress:
  - hostname: cube.r-link.site
    service: http://127.0.0.1:8000
  - hostname: camera.r-link.site
    service: http://127.0.0.1:8081
  - service: http_status:404
```

Add DNS for the same tunnel and restart `cloudflared`:

```bash
cloudflared tunnel route dns YOUR_TUNNEL_NAME camera.r-link.site
```

Create a Cloudflare Zero Trust **Self-hosted** application for `camera.r-link.site` with the same *Allow* policy as `cube.r-link.site`. The operator should visit `https://camera.r-link.site/stream.mjpg` and complete Access in the same browser used for the lab.

## Connect video to Pages and the node

Set this Cloudflare Pages build variable:

```text
PUBLIC_CAMERA_URL=https://camera.r-link.site/stream.mjpg
```

Set these variables when starting the node:

```bash
CAMERA_ENABLED=true \
CAMERA_URL="https://camera.r-link.site/stream.mjpg" \
uv run --extra web r-link-cube --host 127.0.0.1 --port 8000
```

The frontend displays this URL in the observation panel. `CAMERA_URL` is status metadata for the node; the backend does not proxy or process the video stream.

## Future media path

A signaling endpoint such as `wss://…livekit.cloud` belongs to a LiveKit/WebRTC room, separate from the control API. A lower latency design could use:

```text
C920 → FFmpeg/GStreamer → WHIP or RTMP ingress → LiveKit room → browser
SO-100 → Node API / WebSocket → SafetyGateway
```

The node would issue a short lived room token per session. LiveKit keys must stay outside Pages. MJPEG keeps the current setup simple while camera framing, authentication, and interaction are validated.

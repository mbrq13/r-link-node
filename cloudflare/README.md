# Cloudflare Tunnel: Cube #001

The FastAPI process is deliberately bound to `127.0.0.1`; Cloudflare Tunnel is
the public ingress. This repository contains no tunnel token, credentials, or
domain name.

1. Start the backend locally: `scripts/start-cube.sh`.
2. Authenticate this host once: `cloudflared tunnel login`.
3. Create the named tunnel: `cloudflared tunnel create cube-001`.
4. Copy `config.example.yml` outside the repository (or to the ignored
   `cloudflare/config.yml`), then replace its UUID and credential-file path.
5. Route DNS: `cloudflared tunnel route dns cube-001 cube.YOUR_DOMAIN.example`.
6. Run it: `cloudflared tunnel --config /absolute/path/config.yml run cube-001`.

Verify `https://cube.YOUR_DOMAIN.example/health` before sharing the URL. Add
that exact HTTPS origin to `ALLOWED_ORIGINS` if the browser app is hosted on a
different Cloudflare Pages hostname. Do not use `*`, and put Cloudflare Access
or another authentication layer in front of any public deployment.

The commands match the locally installed `cloudflared tunnel --help` interface
(checked 2026-09-12); the account login, DNS zone, Access policy, and service
installation remain manual infrastructure actions.

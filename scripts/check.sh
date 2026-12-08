#!/usr/bin/env bash
set -euo pipefail

# ROS installations commonly inject Python 3.10 packages into PYTHONPATH,
# which can contaminate this project's Python 3.13 uv environment.
unset PYTHONPATH

uv run --extra dev --extra web ruff check src tests
uv run --extra dev --extra web pytest -q
uv run --extra dev --extra web r-link-validate-assets
uv run --extra dev --extra web r-link-teleop \
  --headless --steps 120 --no-realtime \
  --script w,w,w,r,r,a,o,o,p \
  --record outputs/smoke.csv

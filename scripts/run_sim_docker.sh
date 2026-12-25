#!/usr/bin/env bash
# Launch Lunqu Mine Simulation with GUI on Linux X11 or Windows WSL2 (WSLg).
set -euo pipefail

SCENARIO="${1:-complex_oil_rock}"
SLAM_MODE="${2:-fusion}"

if command -v xhost >/dev/null 2>&1; then
  xhost +local:docker >/dev/null 2>&1 || true
fi

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SCENARIO="${SCENARIO}" SLAM_MODE="${SLAM_MODE}" \
  docker compose -f "${REPO_ROOT}/docker/docker-compose.yml" up --build lunqu_sim_gui

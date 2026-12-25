#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
GEN="${REPO_ROOT}/ros2_ws/src/lunqu_mine_world/lunqu_mine_world/generate_mine_world.py"
SCENARIO_DIR="${REPO_ROOT}/ros2_ws/src/lunqu_mine_world/scenarios"
WORLD_DIR="${REPO_ROOT}/ros2_ws/src/lunqu_mine_world/worlds"

mkdir -p "${WORLD_DIR}"

for yaml_file in "${SCENARIO_DIR}"/*.yaml; do
  echo ">>> Generating mine world from $(basename "${yaml_file}")"
  python3 "${GEN}" --scenario "${yaml_file}" --out-dir "${WORLD_DIR}"
done

echo "All mine worlds generated into ${WORLD_DIR}"

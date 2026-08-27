#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")/.."
source scripts/common_runtime_env.sh

echo "[uav] Starting C++ UAV node"
echo "[uav] Node:"
echo "  - uav_core_node"

exec ros2 launch docklink_uav_cpp uav.launch.py

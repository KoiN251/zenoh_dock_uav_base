#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")/.."
source scripts/common_runtime_env.sh

echo "[dock] Starting C++ Dock nodes"
echo "[dock] Nodes:"
echo "  - dock_gpsd_bridge_node"
echo "  - dock_core_node"

exec ros2 launch docklink_dock_cpp dock.launch.py

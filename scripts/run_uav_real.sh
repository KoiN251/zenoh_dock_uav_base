#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/common_env.sh"

echo "[uav] Checking PX4 ROS 2 topics..."
echo "[uav] If topics are missing, check MicroXRCEAgent and PX4."

if timeout 3s ros2 topic list | grep -q '/fmu/out/vehicle_global_position'; then
  echo "[uav] Found /fmu/out/vehicle_global_position"
else
  echo "[uav][WARN] Missing /fmu/out/vehicle_global_position"
fi

if timeout 3s ros2 topic list | grep -q '/fmu/out/input_rc'; then
  echo "[uav] Found /fmu/out/input_rc"
else
  echo "[uav][WARN] Missing /fmu/out/input_rc"
fi

echo "[uav] Starting UAV real node:"
echo "      - uav_core_node"
echo ""

exec ros2 launch docklink_uav_cpp uav.launch.py

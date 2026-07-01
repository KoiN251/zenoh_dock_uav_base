#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")/.."
source scripts/common_runtime_env.sh

DOCK_IP="${1:-${DOCK_NETBIRD_IP:-100.87.209.105}}"

if ! command -v zenoh-bridge-ros2dds >/dev/null 2>&1; then
  echo "[uav-bridge][ERROR] zenoh-bridge-ros2dds not found"
  echo "Install zenoh-bridge-ros2dds first."
  exit 1
fi

echo "[uav-bridge] Connect to Dock: tcp/${DOCK_IP}:7447"
echo "[uav-bridge] Config: config/zenoh/uav_ros2dds_bridge.json5"

exec zenoh-bridge-ros2dds \
  -c config/zenoh/uav_ros2dds_bridge.json5 \
  -e "tcp/${DOCK_IP}:7447"

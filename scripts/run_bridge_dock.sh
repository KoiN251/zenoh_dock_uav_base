#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")/.."
source scripts/common_runtime_env.sh

if ! command -v zenoh-bridge-ros2dds >/dev/null 2>&1; then
  echo "[dock-bridge][ERROR] zenoh-bridge-ros2dds not found"
  echo "Install zenoh-bridge-ros2dds first."
  exit 1
fi

echo "[dock-bridge] Listen on tcp/0.0.0.0:7447"
echo "[dock-bridge] Config: config/zenoh/dock_ros2dds_bridge.json5"

exec zenoh-bridge-ros2dds -c config/zenoh/dock_ros2dds_bridge.json5

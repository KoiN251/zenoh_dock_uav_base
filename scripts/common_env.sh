#!/usr/bin/env bash
set -euo pipefail

# Tự xác định workspace từ vị trí file scripts/common_env.sh
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"

# ROS 2 Jazzy's setup files may reference variables that are unset when
# nounset is enabled, so temporarily disable it while loading the environment.
set +u
source /opt/ros/jazzy/setup.bash
if [ -f "$WS_DIR/install/setup.bash" ]; then
  source "$WS_DIR/install/setup.bash"
else
  echo "[WARN] $WS_DIR/install/setup.bash not found. Run colcon build first."
fi
set -u

# Domain nội bộ của hệ DockLink
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"

# Dùng LOCALHOST nếu bạn bridge qua Zenoh/rmw_zenoh riêng.
# Nếu muốn DDS trực tiếp qua LAN thì đổi thành SUBNET trong môi trường trước khi chạy.
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"

# Không khóa ROS chỉ trong localhost kiểu cũ.
unset ROS_LOCALHOST_ONLY

# Nếu bạn dùng rmw_zenoh_cpp trực tiếp thì chạy:
#   USE_RMW_ZENOH=1 ./scripts/run_dock_real.sh
if [ "${USE_RMW_ZENOH:-0}" = "1" ]; then
  export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_zenoh_cpp}"
fi

echo "[env] WS_DIR=$WS_DIR"
echo "[env] ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "[env] ROS_AUTOMATIC_DISCOVERY_RANGE=$ROS_AUTOMATIC_DISCOVERY_RANGE"
echo "[env] RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-default}"

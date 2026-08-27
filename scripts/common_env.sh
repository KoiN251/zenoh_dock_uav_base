#!/usr/bin/env bash
set -euo pipefail

# Resolve the workspace from the location of scripts/common_env.sh.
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

# Internal DockLink domain.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"

# Use LOCALHOST when bridging through Zenoh/rmw_zenoh.
# To use direct DDS over a LAN, set SUBNET in the environment before running.
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"

# Do not use the legacy ROS_LOCALHOST_ONLY restriction.
unset ROS_LOCALHOST_ONLY

# To use rmw_zenoh_cpp directly, run:
#   USE_RMW_ZENOH=1 ./scripts/run_dock_real.sh
if [ "${USE_RMW_ZENOH:-0}" = "1" ]; then
  export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_zenoh_cpp}"
fi

echo "[env] WS_DIR=$WS_DIR"
echo "[env] ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "[env] ROS_AUTOMATIC_DISCOVERY_RANGE=$ROS_AUTOMATIC_DISCOVERY_RANGE"
echo "[env] RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-default}"

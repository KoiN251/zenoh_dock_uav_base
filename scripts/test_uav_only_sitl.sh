#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/common_env.sh"

PIDS=()

cleanup() {
  echo ""
  echo "[uav-test] Cleaning up..."
  for pid in "${PIDS[@]:-}"; do
    if kill -0 "$pid" >/dev/null 2>&1; then
      kill "$pid" >/dev/null 2>&1 || true
    fi
  done
}
trap cleanup EXIT INT TERM

echo "[uav-test] This test assumes PX4 SITL + MicroXRCEAgent are running."
echo "[uav-test] Checking PX4 topics..."
timeout 5s ros2 topic list | grep '/fmu/out' || true

echo ""
echo "[uav-test] Starting uav_core_node..."
ros2 launch ctuav_uav_cpp uav.launch.py &
PIDS+=("$!")

sleep 3

echo ""
echo "==================== UAV GPS ===================="
timeout 5s ros2 topic echo /uav/uav_01/gps --once || echo "[WARN] No UAV GPS. Check PX4 /fmu/out/vehicle_global_position."

echo ""
echo "==================== UAV Status ===================="
timeout 5s ros2 topic echo /uav/uav_01/status --once || true

echo ""
echo "==================== Set UAV approaching ===================="
timeout 5s ros2 service call /uav/uav_01/set_status ctuav_link_interfaces/srv/SetLinkStatus "{status: 20, reason: 'test_approaching'}" || true
sleep 1
timeout 5s ros2 topic echo /uav/uav_01/status --once || true

echo ""
echo "==================== Set UAV wanna_takeoff ===================="
timeout 5s ros2 service call /uav/uav_01/set_status ctuav_link_interfaces/srv/SetLinkStatus "{status: 22, reason: 'test_wanna_takeoff'}" || true
sleep 1
timeout 5s ros2 topic echo /uav/uav_01/status --once || true

echo ""
echo "[uav-test] Press Ctrl+C to stop."
while true; do
  sleep 1
done

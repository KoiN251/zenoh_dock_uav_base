#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/common_env.sh"

PIDS=()

cleanup() {
  echo ""
  echo "[test] Cleaning up..."
  for pid in "${PIDS[@]:-}"; do
    if kill -0 "$pid" >/dev/null 2>&1; then
      kill "$pid" >/dev/null 2>&1 || true
    fi
  done
}
trap cleanup EXIT INT TERM

echo "[test] This test assumes PX4 SITL gz_x500 + MicroXRCEAgent are already running."
echo "[test] Example:"
echo "       Terminal 1: cd ~/PX4-Autopilot && make px4_sitl gz_x500"
echo "       Terminal 2: MicroXRCEAgent udp4 -p 8888"
echo ""

echo "[test] Checking PX4 topics..."
timeout 5s ros2 topic list | grep '/fmu/out' || true
echo ""

if timeout 3s ros2 topic list | grep -q '/fmu/out/vehicle_global_position'; then
  echo "[test] OK: /fmu/out/vehicle_global_position exists"
else
  echo "[test][WARN] PX4 global position topic not found."
  echo "[test][WARN] UAV GPS may not publish, but Dock fake GPS/status can still be tested."
fi

echo ""
echo "[test] Starting dock_core_node only. GPSD bridge is skipped; fake GPS will be published."
ros2 run docklink_dock_cpp dock_core_node \
  --ros-args --params-file "$WS_DIR/src/docklink_dock_cpp/config/dock.yaml" &
PIDS+=("$!")

sleep 1

echo "[test] Starting uav_core_node."
ros2 launch docklink_uav_cpp uav.launch.py &
PIDS+=("$!")

sleep 2

echo "[test] Starting fake Dock GPS at 10 Hz -> /dock/dock_01/gps_raw"
ros2 topic pub -r 10 /dock/dock_01/gps_raw docklink_interfaces/msg/LinkGps "{
interface_version: 1,
self_id: 'dock_01',
frame_id: 'wgs84',
source: 'fake_test',
stamp: {sec: 0, nanosec: 0},
seq: 1,
gps_ok: true,
fix_type: 3,
latitude_deg: 10.762622,
longitude_deg: 106.660172,
altitude_amsl_m: 20.0,
velocity_valid: true,
vel_n_m_s: 0.1,
vel_e_m_s: 0.0,
vel_d_m_s: 0.0,
climb_m_s: 0.0,
heading_valid: true,
heading_deg: 90.0,
eph_m: 0.5,
epv_m: 0.8,
reason: 'fake_gps'
}" >/tmp/docklink_fake_dock_gps.log 2>&1 &
PIDS+=("$!")

sleep 3

echo ""
echo "==================== TEST 1: Dock GPS output ===================="
timeout 5s ros2 topic echo /dock/dock_01/gps --once || echo "[FAIL] No /dock/dock_01/gps"

echo ""
echo "==================== TEST 2: Dock status ===================="
timeout 5s ros2 topic echo /dock/dock_01/status --once || echo "[FAIL] No /dock/dock_01/status"

echo ""
echo "==================== TEST 3: UAV status sees Dock peer ===================="
timeout 5s ros2 topic echo /uav/uav_01/status --once || echo "[FAIL] No /uav/uav_01/status"

echo ""
echo "==================== TEST 4: UAV GPS from PX4 ===================="
timeout 5s ros2 topic echo /uav/uav_01/gps --once || echo "[WARN] No /uav/uav_01/gps. Check PX4 SITL + MicroXRCEAgent."

echo ""
echo "==================== TEST 5: Set UAV approaching by service ===================="
timeout 5s ros2 service call /uav/uav_01/set_status docklink_interfaces/srv/SetLinkStatus "{status: 20, reason: 'test_approaching'}" || true
sleep 1
timeout 5s ros2 topic echo /uav/uav_01/status --once || true

echo ""
echo "==================== TEST 6: Set UAV wanna_takeoff by service ===================="
timeout 5s ros2 service call /uav/uav_01/set_status docklink_interfaces/srv/SetLinkStatus "{status: 22, reason: 'test_wanna_takeoff'}" || true
sleep 1
timeout 5s ros2 topic echo /uav/uav_01/status --once || true

echo ""
echo "==================== TEST 7: Set Dock contacted ===================="
timeout 5s ros2 service call /dock/dock_01/set_status docklink_interfaces/srv/SetLinkStatus "{status: 12, reason: 'test_contacted'}" || true
sleep 1
timeout 5s ros2 topic echo /dock/dock_01/status --once || true

echo ""
echo "[test] Done. Press Ctrl+C to stop nodes, or wait here."
while true; do
  sleep 1
done

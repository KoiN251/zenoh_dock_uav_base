#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/common_env.sh"

PIDS=()

cleanup() {
  echo ""
  echo "[dock-test] Cleaning up..."
  for pid in "${PIDS[@]:-}"; do
    if kill -0 "$pid" >/dev/null 2>&1; then
      kill "$pid" >/dev/null 2>&1 || true
    fi
  done
}
trap cleanup EXIT INT TERM

echo "[dock-test] Starting dock_core_node only..."
ros2 run docklink_dock_cpp dock_core_node \
  --ros-args --params-file "$WS_DIR/src/docklink_dock_cpp/config/dock.yaml" &
PIDS+=("$!")

sleep 1

echo "[dock-test] Publishing fake GPS raw at 10 Hz..."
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
vel_n_m_s: 0.0,
vel_e_m_s: 0.0,
vel_d_m_s: 0.0,
climb_m_s: 0.0,
heading_valid: false,
heading_deg: 0.0,
eph_m: 0.5,
epv_m: 0.8,
reason: 'fake_gps'
}" >/tmp/docklink_fake_dock_gps.log 2>&1 &
PIDS+=("$!")

sleep 2

echo ""
echo "==================== Dock GPS ===================="
timeout 5s ros2 topic echo /dock/dock_01/gps --once || true

echo ""
echo "==================== Dock Status ===================="
timeout 5s ros2 topic echo /dock/dock_01/status --once || true

echo ""
echo "[dock-test] Expected:"
echo "  /dock/dock_01/status.status = 11"
echo "  /dock/dock_01/status.gps_ok = true"
echo "  /dock/dock_01/status.reason = gps_ready"
echo ""
echo "[dock-test] Press Ctrl+C to stop."
while true; do
  sleep 1
done

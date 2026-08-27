#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")/.."

PIDS=()

cleanup() {
  echo "[dock-fake-all] stopping..."
  for pid in "${PIDS[@]:-}"; do
    kill "$pid" >/dev/null 2>&1 || true
  done
}
trap cleanup EXIT INT TERM

source scripts/common_runtime_env.sh

echo "[dock-fake-all] starting Zenoh bridge..."
./scripts/run_bridge_dock.sh &
PIDS+=("$!")

sleep 1

echo "[dock-fake-all] starting dock_core_node only..."
ros2 run docklink_dock_cpp dock_core_node \
  --ros-args --params-file src/docklink_dock_cpp/config/dock.yaml &
PIDS+=("$!")

sleep 1

echo "[dock-fake-all] publishing fake GPS to /dock/dock_01/gps_raw..."
ros2 topic pub -r 10 /dock/dock_01/gps_raw docklink_interfaces/msg/LinkGps "{
interface_version: 1,
self_id: 'dock_01',
frame_id: 'wgs84',
source: 'fake_gps',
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
}" &
PIDS+=("$!")

echo "[dock-fake-all] running."
echo "[dock-fake-all] check with:"
echo "  ros2 topic echo /dock/dock_01/status --once"
echo "  ros2 topic echo /dock/dock_01/gps --once"

wait -n

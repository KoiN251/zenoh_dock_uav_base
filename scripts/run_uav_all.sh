#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")/.."

DOCK_IP="${1:-${DOCK_NETBIRD_IP:-100.87.209.105}}"

PIDS=()

cleanup() {
  echo "[uav-all] stopping..."
  for pid in "${PIDS[@]:-}"; do
    kill "$pid" >/dev/null 2>&1 || true
  done
}
trap cleanup EXIT INT TERM

./scripts/run_bridge_uav.sh "$DOCK_IP" &
PIDS+=("$!")

sleep 1

./scripts/run_uav_cpp_real.sh &
PIDS+=("$!")

wait -n

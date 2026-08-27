#!/usr/bin/env bash
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WS_DIR"

mkdir -p config/zenoh scripts

# ============================================================
# Dock Zenoh ROS2DDS bridge config
# ============================================================

cat > config/zenoh/dock_ros2dds_bridge.json5 <<'EOF'
{
  // The Dock bridge runs in peer mode and listens on TCP.
  // The UAV connects to the Dock NetBird IP on port 7447.
  mode: "peer",

  listen: {
    endpoints: [
      "tcp/0.0.0.0:7447",
    ],
  },

  // Disable multicast scouting and use the explicit NetBird/TCP endpoint.
  scouting: {
    multicast: {
      enabled: false,
    },
  },

  plugins: {
    ros2dds: {
      // ROS_DOMAIN_ID shared by local ROS nodes and the local bridge.
      domain: 42,

      // Restrict DDS discovery to the local machine.
      // Remote Dock/UAV traffic goes through Zenoh/NetBird, not direct DDS multicast.
      ros_automatic_discovery_range: "LOCALHOST",

      // Route only the four topics used by this C++ project.
      // Avoid bridging /fmu/out/*, /rosout, /parameter_events, images, and other traffic.
      allow: {
        publishers: [
          "/dock/dock_01/gps",
          "/dock/dock_01/status",
          "/uav/uav_01/gps",
          "/uav/uav_01/status",
        ],
        subscribers: [
          "/dock/dock_01/gps",
          "/dock/dock_01/status",
          "/uav/uav_01/gps",
          "/uav/uav_01/status",
        ],
        service_servers: [],
        service_clients: [],
        action_servers: [],
        action_clients: [],
      },

      // Give GPS lower latency than status messages.
      pub_priorities: [
        "/dock/dock_01/gps=1:express",
        "/uav/uav_01/gps=1:express",
        "/dock/dock_01/status=2",
        "/uav/uav_01/status=2",
      ],
    },
  },
}
EOF

# ============================================================
# UAV Zenoh ROS2DDS bridge config
# ============================================================

cat > config/zenoh/uav_ros2dds_bridge.json5 <<'EOF'
{
  // The UAV bridge runs in peer mode.
  // The Dock TCP endpoint is supplied by scripts/run_bridge_uav.sh.
  mode: "peer",

  // Disable multicast scouting to ensure the NetBird endpoint is used.
  scouting: {
    multicast: {
      enabled: false,
    },
  },

  plugins: {
    ros2dds: {
      domain: 42,
      ros_automatic_discovery_range: "LOCALHOST",

      // Route only the four link topics; do not route PX4 /fmu/out/*.
      allow: {
        publishers: [
          "/dock/dock_01/gps",
          "/dock/dock_01/status",
          "/uav/uav_01/gps",
          "/uav/uav_01/status",
        ],
        subscribers: [
          "/dock/dock_01/gps",
          "/dock/dock_01/status",
          "/uav/uav_01/gps",
          "/uav/uav_01/status",
        ],
        service_servers: [],
        service_clients: [],
        action_servers: [],
        action_clients: [],
      },

      pub_priorities: [
        "/dock/dock_01/gps=1:express",
        "/uav/uav_01/gps=1:express",
        "/dock/dock_01/status=2",
        "/uav/uav_01/status=2",
      ],
    },
  },
}
EOF

# ============================================================
# Common env
# ============================================================

cat > scripts/common_runtime_env.sh <<'EOF'
#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"

source /opt/ros/jazzy/setup.bash

if [ -f "$WS_DIR/install/setup.bash" ]; then
  source "$WS_DIR/install/setup.bash"
else
  echo "[WARN] $WS_DIR/install/setup.bash not found. Did you build the workspace?"
fi

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"

# Use local discovery so ROS 2 DDS sees only nodes on the same machine.
# The Zenoh bridge connects the Dock and UAV over NetBird/4G.
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
unset ROS_LOCALHOST_ONLY

echo "[env] WS_DIR=$WS_DIR"
echo "[env] ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "[env] ROS_AUTOMATIC_DISCOVERY_RANGE=$ROS_AUTOMATIC_DISCOVERY_RANGE"
EOF

# ============================================================
# Run Dock bridge
# ============================================================

cat > scripts/run_bridge_dock.sh <<'EOF'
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
EOF

# ============================================================
# Run UAV bridge
# ============================================================

cat > scripts/run_bridge_uav.sh <<'EOF'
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
EOF

# ============================================================
# Run real Dock nodes only
# ============================================================

cat > scripts/run_dock_cpp_real.sh <<'EOF'
#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")/.."
source scripts/common_runtime_env.sh

echo "[dock] Starting C++ Dock nodes"
echo "[dock] Nodes:"
echo "  - dock_gpsd_bridge_node"
echo "  - dock_core_node"

exec ros2 launch docklink_dock_cpp dock.launch.py
EOF

# ============================================================
# Run real UAV node only
# ============================================================

cat > scripts/run_uav_cpp_real.sh <<'EOF'
#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")/.."
source scripts/common_runtime_env.sh

echo "[uav] Starting C++ UAV node"
echo "[uav] Node:"
echo "  - uav_core_node"

exec ros2 launch docklink_uav_cpp uav.launch.py
EOF

# ============================================================
# Optional: run Dock app + bridge together
# ============================================================

cat > scripts/run_dock_all.sh <<'EOF'
#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")/.."

PIDS=()

cleanup() {
  echo "[dock-all] stopping..."
  for pid in "${PIDS[@]:-}"; do
    kill "$pid" >/dev/null 2>&1 || true
  done
}
trap cleanup EXIT INT TERM

./scripts/run_bridge_dock.sh &
PIDS+=("$!")

sleep 1

./scripts/run_dock_cpp_real.sh &
PIDS+=("$!")

wait -n
EOF

# ============================================================
# Optional: run UAV app + bridge together
# ============================================================

cat > scripts/run_uav_all.sh <<'EOF'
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
EOF

chmod +x scripts/*.sh

echo "Created:"
echo "  config/zenoh/dock_ros2dds_bridge.json5"
echo "  config/zenoh/uav_ros2dds_bridge.json5"
echo "  scripts/common_runtime_env.sh"
echo "  scripts/run_bridge_dock.sh"
echo "  scripts/run_bridge_uav.sh"
echo "  scripts/run_dock_cpp_real.sh"
echo "  scripts/run_uav_cpp_real.sh"
echo "  scripts/run_dock_all.sh"
echo "  scripts/run_uav_all.sh"

# DockLink: ROS 2 Dock–UAV Telemetry Link

DockLink is a compact ROS 2 C++ project for exchanging GPS data and status between a ground Dock and a UAV over an IP network. It is designed as a personal robotics project and as a foundation for PX4, gpsd, ROS 2, and Zenoh experiments.

## Features

- Two C++ packages for the Dock and UAV using C++17 and ROS 2.
- Shared interfaces: `LinkGps`, `LinkStatus`, and `SetLinkStatus`.
- Dock GPS input from `gpsd`, including fix filtering and validity checks.
- UAV position, velocity, and RC input from PX4 ROS 2 topics.
- A common GPS message format for both data sources.
- GPS freshness and peer health monitoring with configurable timeouts.
- UAV status control through a local service or an RC channel.
- Zenoh ROS 2 DDS bridging with an explicit allowlist instead of exposing the complete ROS/PX4 graph.
- Real hardware, fake GPS, and PX4 SITL launch/test scripts.
- `systemd` autostart guide in [`autostart_systemd.md`](autostart_systemd.md).

## Current scope

The current version targets one Dock and one UAV. It does not yet implement reserve/release, multi-UAV scheduling, a safety controller, or flight-mode control. Status services are local ROS 2 services; the default Zenoh configuration does not bridge services or actions.

## Requirements

The project is intended for:

- Ubuntu 24.04 with ROS 2 Jazzy.
- `colcon`, `ament_cmake`, `rclcpp`, and `sensor_msgs`.
- A `px4_msgs` package compatible with the PX4 messages used by the UAV node.
- `gpsd` on the Dock computer when using real GPS hardware.
- `zenoh-bridge-ros2dds` when connecting the Dock and UAV over a network.
- PX4 SITL and `MicroXRCEAgent` for UAV/SITL testing.

Check the environment before running:

```bash
command -v ros2
command -v colcon
command -v zenoh-bridge-ros2dds   # required only for Zenoh operation
ros2 pkg prefix px4_msgs         # required for the UAV package
```

## Installation and build

```bash
git clone <YOUR_REPOSITORY_URL> docklink_cpp_ws
cd docklink_cpp_ws

source /opt/ros/jazzy/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y

colcon build --symlink-install
source install/setup.bash
```

If `px4_msgs` is not available, install a PX4-compatible version before building. Verify it with `ros2 pkg prefix px4_msgs`.

For every new terminal:

```bash
cd docklink_cpp_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

## Quick start without hardware

Run the Dock core with fake GPS data. This does not require `gpsd`:

```bash
./scripts/test_dock_only_fake_gps.sh
```

To run the fake Dock together with its Zenoh bridge:

```bash
./scripts/run_dock_fake_all.sh
```

The test scripts keep the processes alive so that topics can be inspected. Stop them with `Ctrl+C`.

## Running with real hardware

### Dock

Make sure `gpsd` is running and listening on TCP port `2947`:

```bash
sudo systemctl restart gpsd
./scripts/run_dock_real.sh
```

### UAV

Make sure PX4 and Micro XRCE Agent are publishing `/fmu/out/...` topics:

```bash
./scripts/run_uav_real.sh
```

### Run the application and Zenoh bridge together

On the Dock computer:

```bash
./scripts/run_dock_all.sh
```

On the UAV computer, pass the Dock VPN/internal IP address:

```bash
DOCK_NETBIRD_IP=100.x.y.z ./scripts/run_uav_all.sh
# or
./scripts/run_uav_all.sh 100.x.y.z
```

The default address in the script is only an example. Pass the real address through the environment or the command line.

## PX4 SITL testing

Start PX4 SITL and `MicroXRCEAgent` first, then run:

```bash
./scripts/test_uav_only_sitl.sh
```

To test both nodes on one machine with fake Dock GPS:

```bash
./scripts/test_single_machine_sitl.sh
```

The tests cover GPS, status, peer visibility, and status transition services. If PX4 topics are unavailable, the fake Dock path can still be tested independently.

## Topics and services

Default interfaces:

| Component | Interface | Purpose |
| --- | --- | --- |
| Dock | `/dock/dock_01/gps_raw` | Valid raw GPS from gpsd |
| Dock | `/dock/dock_01/gps` | GPS accepted by the Dock core |
| Dock | `/dock/dock_01/status` | Dock status |
| UAV | `/uav/uav_01/gps` | UAV GPS and velocity from PX4 |
| UAV | `/uav/uav_01/status` | UAV status and Dock peer health |
| UAV | `/target/gps` | Dock GPS converted to `sensor_msgs/NavSatFix` |
| Both | `/<role>/<id>/set_status` | Local status service |

Status constants are defined in `docklink_interfaces/msg/LinkStatus.msg`. Dock statuses use values `10–12`; UAV statuses use values `20–22`.

Inspect the system with:

```bash
ros2 topic list
ros2 topic echo /dock/dock_01/status
ros2 topic echo /uav/uav_01/status
ros2 interface show docklink_interfaces/msg/LinkGps
ros2 interface show docklink_interfaces/msg/LinkStatus
```

Example: set the UAV to approaching:

```bash
ros2 service call /uav/uav_01/set_status docklink_interfaces/srv/SetLinkStatus \
  "{status: 20, reason: 'manual_approaching'}"
```

## System architecture

```text
gpsd ──TCP/2947──> dock_gpsd_bridge_node ──> dock_core_node
                                                │
                                                ├─ /dock/dock_01/gps
                                                └─ /dock/dock_01/status
                                                        │
                         local DDS + Zenoh bridge │ VPN/TCP
                                                        ▼
PX4 topics ───────────> uav_core_node <──────── /dock/... topics
  global position          │
  local velocity           ├─ /uav/uav_01/gps
  RC input                 ├─ /uav/uav_01/status
                          └─ /target/gps
```

### Project layers

1. `docklink_interfaces`: shared message/service contracts without business logic.
2. `docklink_dock_cpp`: gpsd connection, GPS validation, freshness tracking, and Dock status.
3. `docklink_uav_cpp`: PX4 input handling, UAV GPS/status publishing, and Dock GPS conversion to `NavSatFix`.
4. `config/zenoh`: peer transport configuration between the two computers.
5. `scripts`: environment setup, node/bridge launch, fake data, and tests.

## Zenoh overview

Each computer continues to use ROS 2 DDS locally. `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` keeps local discovery local, while `zenoh-bridge-ros2dds` connects the selected ROS 2 topics over the network:

```text
Dock ROS nodes ──DDS local──> Dock Zenoh bridge
                                  │ listen tcp:7447
                                  │ VPN/IP network
                                  ▼
                           UAV Zenoh bridge
                                  │ DDS local
                                  ▼
                              UAV ROS node
```

- The Dock bridge runs in `peer` mode and listens on `tcp/0.0.0.0:7447`.
- The UAV bridge runs in `peer` mode and connects to `tcp/<DOCK_IP>:7447`.
- Multicast scouting is disabled so the topology is explicit and suitable for VPN/4G links.
- `domain: 42` must match on both bridges and the local ROS 2 nodes.
- The `allow` lists route only the four Dock/UAV GPS and status topics.
- GPS topics use `express` priority; status topics use a lower priority.
- Services and actions are not bridged by default. A set-status command affects only the computer where that service exists.

Edit the Zenoh configuration here:

- `config/zenoh/dock_ros2dds_bridge.json5`
- `config/zenoh/uav_ros2dds_bridge.json5`

## Configuration

The main YAML configuration files are:

- `src/docklink_dock_cpp/config/dock.yaml`: Dock/UAV IDs, gpsd, topics, and GPS timeout.
- `src/docklink_uav_cpp/config/uav.yaml`: IDs, PX4 topics, peer timeout, and RC takeoff threshold.

After changing YAML values, a rebuild is usually not required when using `--symlink-install`; restart the node instead. When changing IDs or topics, update the Zenoh allowlists and test commands as well.

## Highlights for a personal Git repository

- Clear layers: shared interfaces → C++ nodes → transport bridge → operational scripts.
- A common GPS model for two different sources: `gpsd` and PX4.
- Input validation, fix-type checks, freshness timeouts, peer health, and altitude fallback.
- An intentional network design: local DDS and an explicit Zenoh allowlist without exposing the full PX4 graph.
- Hardware, fake-data, and PX4 SITL paths.
- A small status state machine and local services for integration.
- All-in-one scripts and `systemd` autostart for edge-computer deployment.
- C++17 and standard ROS 2 `ament_cmake` packages that can be extended to multiple vehicles.

## Limitations and future work

- The gpsd bridge uses a lightweight parser for TPV JSON messages and currently supports IPv4.
- The default identity model is one Dock and one UAV.
- There is no application-level authentication/encryption; run Zenoh over a VPN or a trusted network.
- Possible next steps include multi-UAV namespaces, dedicated QoS profiles, stronger reconnect/backoff handling, diagnostics, `launch_testing`, and mission/landing management.

## License

Apache-2.0. Update the maintainer, email address, repository URL, and license details before publishing your personal fork.

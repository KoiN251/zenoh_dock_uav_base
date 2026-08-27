# DockLink systemd autostart

This guide configures DockLink to start automatically after boot. Each computer uses one all-in-one service; the main script manages the Zenoh bridge and the corresponding ROS 2 nodes.

## 1. Service model

```text
network-online.target
        │
        ├─ netbird.service       (if using a VPN)
        ├─ gpsd.service          (Dock)
        └─ docklink-*.service
                ├─ Zenoh bridge
                └─ ROS 2 nodes
```

The Dock runs `scripts/run_dock_all.sh`. The UAV runs `scripts/run_uav_all.sh <DOCK_IP>`. Do not create a separate Zenoh service if the bridge is already started by these scripts.

## 2. Preparation

Replace these values with the values for your computer:

```text
WORKSPACE_DIR=/home/your-user/docklink_cpp_ws
RUN_USER=your-user
DOCK_IP=100.x.y.z
ROS_DOMAIN_ID=42
```

Build and run the scripts manually before enabling autostart:

```bash
cd /home/your-user/docklink_cpp_ws
chmod +x scripts/*.sh
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
./scripts/run_dock_all.sh           # on the Dock
./scripts/run_uav_all.sh 100.x.y.z  # on the UAV
```

If manual startup still fails, fix the environment or scripts first. The Dock needs `gpsd`; the UAV needs PX4/MicroXRCEAgent; both computers need `zenoh-bridge-ros2dds`.

## 3. Dock service

Create the unit file:

```bash
sudo nano /etc/systemd/system/docklink-dock-all.service
```

Use this content:

```ini
[Unit]
Description=DockLink Dock application
After=network-online.target netbird.service gpsd.socket gpsd.service
Wants=network-online.target netbird.service gpsd.socket gpsd.service
Requires=netbird.service
StartLimitIntervalSec=300
StartLimitBurst=30

[Service]
Type=simple
User=your-user
Group=your-user
WorkingDirectory=/home/your-user/docklink_cpp_ws

Environment=ROS_DOMAIN_ID=42
Environment=ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
Environment=RMW_IMPLEMENTATION=rmw_fastrtps_cpp

ExecStartPre=/usr/bin/test -x /home/your-user/docklink_cpp_ws/scripts/run_dock_all.sh
ExecStartPre=/bin/sleep 5
ExecStart=/home/your-user/docklink_cpp_ws/scripts/run_dock_all.sh

Restart=always
RestartSec=5
TimeoutStartSec=60
KillSignal=SIGINT
KillMode=control-group

[Install]
WantedBy=multi-user.target
```

If the computer does not use NetBird, remove `netbird.service` from `After` and `Wants`, and remove `Requires=netbird.service`. If the Dock does not use gpsd, remove `gpsd.socket gpsd.service` from `After` and `Wants`.

## 4. UAV service

Create the unit file:

```bash
sudo nano /etc/systemd/system/docklink-uav-all.service
```

Use this content:

```ini
[Unit]
Description=DockLink UAV application
After=network-online.target netbird.service
Wants=network-online.target netbird.service
Requires=netbird.service
StartLimitIntervalSec=300
StartLimitBurst=30

[Service]
Type=simple
User=your-user
Group=your-user
WorkingDirectory=/home/your-user/docklink_cpp_ws

Environment=ROS_DOMAIN_ID=42
Environment=ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
Environment=RMW_IMPLEMENTATION=rmw_fastrtps_cpp
Environment=DOCK_NETBIRD_IP=100.x.y.z

ExecStartPre=/usr/bin/test -x /home/your-user/docklink_cpp_ws/scripts/run_uav_all.sh
ExecStartPre=/bin/sleep 5
ExecStart=/home/your-user/docklink_cpp_ws/scripts/run_uav_all.sh ${DOCK_NETBIRD_IP}

Restart=always
RestartSec=5
TimeoutStartSec=60
KillSignal=SIGINT
KillMode=control-group

[Install]
WantedBy=multi-user.target
```

`ExecStart` supports systemd environment expansion, but replacing `${DOCK_NETBIRD_IP}` with the actual IP is clearer for a fixed deployment, for example `100.87.209.105`.

If the UAV application depends on another service, such as precision landing, add that service to `After` and `Wants` after confirming its real unit name. Use `Requires` only when the UAV application must stop if that dependency fails.

## 5. Enable, start, and inspect

```bash
sudo systemctl daemon-reload

sudo systemctl enable docklink-dock-all.service
sudo systemctl restart docklink-dock-all.service
sudo systemctl status docklink-dock-all.service --no-pager -l
sudo journalctl -u docklink-dock-all.service -n 150 --no-pager -l
```

On the UAV:

```bash
sudo systemctl daemon-reload
sudo systemctl enable docklink-uav-all.service
sudo systemctl restart docklink-uav-all.service
sudo systemctl status docklink-uav-all.service --no-pager -l
sudo journalctl -u docklink-uav-all.service -n 150 --no-pager -l
```

Follow logs in real time:

```bash
sudo journalctl -u docklink-dock-all.service -f
sudo journalctl -u docklink-uav-all.service -f
```

## 6. Post-boot checks

```bash
ps -ef | grep -E "run_bridge|run_dock_all|run_uav_all|zenoh-bridge-ros2dds|dock_core|uav_core" | grep -v grep

source /opt/ros/jazzy/setup.bash
source /home/your-user/docklink_cpp_ws/install/setup.bash
ros2 topic list | grep -E "dock|uav"
ros2 topic echo /dock/dock_01/status --once
ros2 topic echo /uav/uav_01/status --once
```

On the Dock, verify that gpsd is listening on `2947`. On the UAV, verify that PX4 `/fmu/out/...` topics exist. If peer topics are missing, check the IP address, firewall port `7447`, VPN, and both bridge logs.

## 7. Disable or remove autostart

```bash
sudo systemctl disable --now docklink-dock-all.service
sudo systemctl disable --now docklink-uav-all.service
```

When migrating from older services, stop and disable them to avoid duplicate nodes or Zenoh bridges:

```bash
systemctl list-units --type=service --all | grep -E "docklink|zenoh|gpsd"
```

## 8. Troubleshooting

```bash
# Service and dependency errors
sudo systemctl status docklink-dock-all.service --no-pager -l
sudo journalctl -xeu docklink-dock-all.service --no-pager -l

# Bridge connection errors
sudo journalctl -u docklink-uav-all.service -n 300 --no-pager | grep -E "bridge|connect|7447|route"

# Service marked failed after repeated restarts
sudo systemctl reset-failed docklink-dock-all.service
sudo systemctl reset-failed docklink-uav-all.service
```

Debug one layer at a time: start the local ROS 2 node, inspect topics, start the Dock bridge, verify port `7447`, start the UAV bridge, and only then enable the all-in-one services.

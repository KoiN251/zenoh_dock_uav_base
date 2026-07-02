# CTUAV Autostart bằng systemd

Tài liệu này hướng dẫn cấu hình autostart cho hệ thống **CTUAV Dock** và **CTUAV UAV** bằng `systemd`.

Mục tiêu:

- Mỗi thiết bị chỉ dùng **1 service all-in-one**.
- Không chạy trùng các service bridge/client cũ.
- `run_dock_all.sh` và `run_uav_all.sh` tự quản lý các process con bên trong, ví dụ Zenoh bridge và ROS node.
- Service khởi động sau network và NetBird để tránh lỗi boot sớm.
- Service tự restart nếu script chính bị chết.

---

## 1. Kiến trúc service

### Dock

```text
network-online.target
    ↓
netbird.service
    ↓
gpsd.socket / gpsd.service
    ↓
ctuav-dock-all.service
        ├── run_dock_all.sh
        ├── zenoh-bridge-ros2dds
        └── dock node
```

### UAV

```text
network-online.target
    ↓
netbird.service
    ↓
precision_landing.service  (optional)
    ↓
ctuav-uav-all.service
        ├── run_uav_all.sh
        ├── zenoh-bridge-ros2dds
        └── uav_core_node
```

> Lưu ý: Không tạo service riêng cho Zenoh bridge nếu bridge đã được chạy bên trong `run_dock_all.sh` hoặc `run_uav_all.sh`.

---

## 2. Thông tin đường dẫn

### Dock

```text
User:              ctuav
Group:             ctuav
Workspace:         /home/ctuav/ctuav_link_cpp_ws
Run script:        /home/ctuav/ctuav_link_cpp_ws/scripts/run_dock_all.sh
Service name:      ctuav-dock-all.service
ROS_DOMAIN_ID:     42
RMW:               rmw_fastrtps_cpp
```

### UAV

```text
User:              k
Group:             k
Workspace:         /home/k/ctuav_link_cpp_ws
Run script:        /home/k/ctuav_link_cpp_ws/scripts/run_uav_all.sh
Service name:      ctuav-uav-all.service
ROS_DOMAIN_ID:     42
RMW:               rmw_fastrtps_cpp
```

Nếu đường dẫn thực tế khác, sửa lại `WorkingDirectory`, `ExecStartPre` và `ExecStart` trong file service.

---

## 3. Kiểm tra script chạy tay trước

### Dock

```bash
cd /home/ctuav/ctuav_link_cpp_ws
chmod +x scripts/run_dock_all.sh
./scripts/run_dock_all.sh
```

Dừng bằng `Ctrl+C`.

### UAV

```bash
cd /home/k/ctuav_link_cpp_ws
chmod +x scripts/run_uav_all.sh
./scripts/run_uav_all.sh
```

Dừng bằng `Ctrl+C`.

Nếu chạy tay còn lỗi thì sửa script/code trước, chưa nên bật autostart.

---

## 4. Tắt các service cũ để tránh chạy trùng

### Dock

Nếu trước đây đã tạo service riêng cho bridge/core, tắt chúng:

```bash
sudo systemctl stop ctuav-dock-bridge.service
sudo systemctl stop ctuav-dock-core.service

sudo systemctl disable ctuav-dock-bridge.service
sudo systemctl disable ctuav-dock-core.service
```

### UAV

Nếu trước đây đã tạo service riêng cho bridge/client/request, tắt chúng:

```bash
sudo systemctl stop ctuav-uav-bridge.service
sudo systemctl stop ctuav-uav-client.service
sudo systemctl stop ctuav-uav-request.service

sudo systemctl disable ctuav-uav-bridge.service
sudo systemctl disable ctuav-uav-client.service
sudo systemctl disable ctuav-uav-request.service
```

### Kiểm tra còn process cũ không

```bash
ps -ef | grep -E "run_bridge|run_ros|run_dock_all|run_uav_all|zenoh-bridge-ros2dds|dock_|uav_" | grep -v grep
```

Nếu còn process cũ chạy trùng, dừng lại trước khi enable service mới.

---

## 5. Tạo service Dock all-in-one

Tạo file:

```bash
sudo nano /etc/systemd/system/ctuav-dock-all.service
```

Nội dung:

```ini
[Unit]
Description=CTUAV Dock All-in-One Application
After=network-online.target netbird.service gpsd.socket gpsd.service
Wants=network-online.target netbird.service gpsd.socket gpsd.service
Requires=netbird.service
StartLimitIntervalSec=300
StartLimitBurst=30

[Service]
Type=simple
User=ctuav
Group=ctuav
WorkingDirectory=/home/ctuav/ctuav_link_cpp_ws

Environment=ROS_DOMAIN_ID=42
Environment=ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
Environment=RMW_IMPLEMENTATION=rmw_fastrtps_cpp

ExecStartPre=/usr/bin/test -x /home/ctuav/ctuav_link_cpp_ws/scripts/run_dock_all.sh
ExecStartPre=/bin/sleep 5

ExecStart=/home/ctuav/ctuav_link_cpp_ws/scripts/run_dock_all.sh

Restart=always
RestartSec=5
TimeoutStartSec=60
KillSignal=SIGINT
KillMode=control-group

[Install]
WantedBy=multi-user.target
```

### Ghi chú

- `gpsd.socket` và `gpsd.service` được thêm vì Dock thường cần GPS.
- Nếu Dock không dùng gpsd, có thể bỏ `gpsd.socket gpsd.service` khỏi `After=` và `Wants=`.
- `KillMode=control-group` giúp systemd dừng cả script chính và process con.
- `KillSignal=SIGINT` giúp script nhận tín hiệu tương tự `Ctrl+C`.

---

## 6. Tạo service UAV all-in-one

Tạo file:

```bash
sudo nano /etc/systemd/system/ctuav-uav-all.service
```

Nội dung:

```ini
[Unit]
Description=CTUAV UAV All-in-One Application
After=network-online.target netbird.service precision_landing.service
Wants=network-online.target netbird.service precision_landing.service
Requires=netbird.service
StartLimitIntervalSec=300
StartLimitBurst=30

[Service]
Type=simple
User=k
Group=k
WorkingDirectory=/home/k/ctuav_link_cpp_ws

Environment=ROS_DOMAIN_ID=42
Environment=ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
Environment=RMW_IMPLEMENTATION=rmw_fastrtps_cpp

ExecStartPre=/usr/bin/test -x /home/k/ctuav_link_cpp_ws/scripts/run_uav_all.sh
ExecStartPre=/bin/sleep 5

ExecStart=/home/k/ctuav_link_cpp_ws/scripts/run_uav_all.sh

Restart=always
RestartSec=5
TimeoutStartSec=60
KillSignal=SIGINT
KillMode=control-group

[Install]
WantedBy=multi-user.target
```

### Nếu UAV không cần precision landing

Nếu `run_uav_all.sh` không cần `precision_landing.service`, sửa `[Unit]` thành:

```ini
[Unit]
Description=CTUAV UAV All-in-One Application
After=network-online.target netbird.service
Wants=network-online.target netbird.service
Requires=netbird.service
StartLimitIntervalSec=300
StartLimitBurst=30
```

### Nếu precision landing là bắt buộc

Nếu UAV application bắt buộc cần precision landing chạy thành công, thêm vào `Requires=`:

```ini
Requires=netbird.service precision_landing.service
```

---

## 7. Bật network-online

Nếu máy dùng NetworkManager:

```bash
sudo systemctl enable NetworkManager-wait-online.service
```

Kiểm tra NetBird service:

```bash
systemctl list-unit-files | grep -i netbird
systemctl list-units | grep -i netbird
```

Nếu tên service không phải `netbird.service`, sửa lại trong file `.service`.

---

## 8. Enable và start service

### Dock

```bash
chmod +x /home/ctuav/ctuav_link_cpp_ws/scripts/run_dock_all.sh

sudo systemctl daemon-reload
sudo systemctl enable ctuav-dock-all.service
sudo systemctl restart ctuav-dock-all.service
```

### UAV

```bash
chmod +x /home/k/ctuav_link_cpp_ws/scripts/run_uav_all.sh

sudo systemctl daemon-reload
sudo systemctl enable ctuav-uav-all.service
sudo systemctl restart ctuav-uav-all.service
```

---

## 9. Kiểm tra trạng thái

### Dock

```bash
systemctl status ctuav-dock-all.service --no-pager -l
journalctl -u ctuav-dock-all.service -n 150 --no-pager -l
```

Xem realtime:

```bash
journalctl -u ctuav-dock-all.service -f
```

### UAV

```bash
systemctl status ctuav-uav-all.service --no-pager -l
journalctl -u ctuav-uav-all.service -n 150 --no-pager -l
```

Xem realtime:

```bash
journalctl -u ctuav-uav-all.service -f
```

---

## 10. Kiểm tra process

### Dock

```bash
ps -ef | grep -E "run_dock_all|zenoh-bridge-ros2dds|dock" | grep -v grep
```

Kỳ vọng:

```text
bash /home/ctuav/ctuav_link_cpp_ws/scripts/run_dock_all.sh
zenoh-bridge-ros2dds ...
dock node ...
```

### UAV

```bash
ps -ef | grep -E "run_uav_all|zenoh-bridge-ros2dds|uav_core_node" | grep -v grep
```

Kỳ vọng:

```text
bash /home/k/ctuav_link_cpp_ws/scripts/run_uav_all.sh
zenoh-bridge-ros2dds ...
uav_core_node ...
```

---

## 11. Kiểm tra ROS topic

### Dock

```bash
source /opt/ros/jazzy/setup.bash
source /home/ctuav/ctuav_link_cpp_ws/install/setup.bash

export ROS_DOMAIN_ID=42
unset ROS_LOCALHOST_ONLY
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

ros2 node list
ros2 topic list | grep -E "dock|uav"
```

### UAV

```bash
source /opt/ros/jazzy/setup.bash
source /home/k/ctuav_link_cpp_ws/install/setup.bash

export ROS_DOMAIN_ID=42
unset ROS_LOCALHOST_ONLY
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

ros2 node list
ros2 topic list | grep -E "dock|uav"
```

Kỳ vọng các topic chính:

```text
/dock/dock_01/gps
/dock/dock_01/status
/uav/uav_01/gps
/uav/uav_01/status
```

---

## 12. Test sau reboot

Trên từng thiết bị:

```bash
sudo reboot
```

Sau khi boot lại:

### Dock

```bash
systemctl status ctuav-dock-all.service --no-pager -l
journalctl -u ctuav-dock-all.service -n 150 --no-pager -l
```

### UAV

```bash
systemctl status ctuav-uav-all.service --no-pager -l
journalctl -u ctuav-uav-all.service -n 150 --no-pager -l
```

---

## 13. Debug khi service lỗi

### Xem lỗi chi tiết

```bash
journalctl -xeu ctuav-dock-all.service --no-pager -l
journalctl -xeu ctuav-uav-all.service --no-pager -l
```

### Reset failed nếu bị start-limit-hit

```bash
sudo systemctl reset-failed ctuav-dock-all.service
sudo systemctl reset-failed ctuav-uav-all.service
```

### Restart lại

```bash
sudo systemctl restart ctuav-dock-all.service
sudo systemctl restart ctuav-uav-all.service
```

---

## 14. Lỗi thường gặp

### 14.1. Service báo file không executable

Log có thể báo:

```text
ExecStartPre=/usr/bin/test -x ... failed
```

Sửa:

```bash
chmod +x /home/ctuav/ctuav_link_cpp_ws/scripts/run_dock_all.sh
chmod +x /home/k/ctuav_link_cpp_ws/scripts/run_uav_all.sh
```

### 14.2. Sai path workspace

Kiểm tra:

```bash
ls -l /home/ctuav/ctuav_link_cpp_ws/scripts/run_dock_all.sh
ls -l /home/k/ctuav_link_cpp_ws/scripts/run_uav_all.sh
```

Nếu file nằm ở path khác, sửa `WorkingDirectory`, `ExecStartPre`, `ExecStart`.

### 14.3. Service cũ còn chạy trùng

Kiểm tra:

```bash
systemctl list-units "ctuav-*.service" --all
ps -ef | grep -E "ctuav|zenoh|dock|uav" | grep -v grep
```

Tắt service cũ:

```bash
sudo systemctl disable <old-service-name>
sudo systemctl stop <old-service-name>
```

### 14.4. Zenoh warning `Scouting delay elapsed before start conditions are met`

Nếu service vẫn `active (running)` và route/topic vẫn được tạo, đây thường không phải lỗi chết. Kiểm tra bằng:

```bash
journalctl -u ctuav-uav-all.service -n 300 --no-pager -l | grep -E "Remote bridge|Route|announces|retires"
journalctl -u ctuav-dock-all.service -n 300 --no-pager -l | grep -E "Remote bridge|Route|announces|retires"
```

### 14.5. Không thấy topic remote

Kiểm tra NetBird:

```bash
systemctl status netbird.service --no-pager -l
netbird status
```

Kiểm tra cả Dock và UAV đều dùng:

```text
ROS_DOMAIN_ID=42
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

---

## 15. Gợi ý cho script `run_*_all.sh`

Trong script all-in-one nên có trap để dừng process con sạch khi systemd stop service:

```bash
#!/usr/bin/env bash
set -euo pipefail

PIDS=()

cleanup() {
  echo "[all] stopping..."
  for pid in "${PIDS[@]:-}"; do
    kill -INT "$pid" 2>/dev/null || true
  done
  wait || true
}
trap cleanup INT TERM EXIT

# Start process 1
# command_1 &
# PIDS+=("$!")

# Start process 2
# command_2 &
# PIDS+=("$!")

wait
```

Cách này giúp `systemctl stop` không để lại process con như `zenoh-bridge-ros2dds`.

---

## 16. Đưa vào Git

Gợi ý lưu file này vào repo:

```text
docs/autostart_systemd.md
```

Commit:

```bash
git add docs/autostart_systemd.md
git commit -m "docs: add systemd autostart guide for dock and uav"
git push
```

---

## 17. Tài liệu tham khảo

- systemd.service: https://www.freedesktop.org/software/systemd/man/systemd.service.html
- systemd.unit: https://www.freedesktop.org/software/systemd/man/systemd.unit.html
- ROS 2 Jazzy RMW implementations: https://docs.ros.org/en/jazzy/Installation/RMW-Implementations.html
- ROS 2 multiple RMW implementations: https://docs.ros.org/en/jazzy/How-To-Guides/Working-with-multiple-RMW-implementations.html

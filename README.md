# DockLink: ROS 2 Dock–UAV Telemetry Link

DockLink là một project ROS 2 C++ nhỏ gọn để trao đổi GPS và trạng thái giữa một trạm Dock và một UAV qua mạng IP. Project phù hợp làm nền tảng cá nhân để nghiên cứu robot, PX4, gpsd, ROS 2 và Zenoh.

## Tính năng chính

- Hai package C++ cho Dock và UAV, dùng C++17 và ROS 2.
- Package interface dùng chung với `LinkGps`, `LinkStatus` và `SetLinkStatus`.
- Dock đọc GPS từ `gpsd`, lọc fix tối thiểu rồi phát lại dữ liệu hợp lệ.
- UAV đọc vị trí/vận tốc/RC từ PX4 ROS 2 và chuyển thành message thống nhất.
- Theo dõi freshness của GPS và trạng thái peer bằng timeout.
- Trạng thái UAV có thể điều khiển qua service hoặc tự kích hoạt từ một kênh RC.
- Zenoh ROS 2 DDS bridge chỉ route đúng các topic cần thiết, tránh phát tán toàn bộ graph ROS/PX4.
- Có script chạy thật, chạy fake GPS và kiểm thử với PX4 SITL.
- Có hướng dẫn chạy tự động bằng `systemd` trong [`autostart_systemd.md`](autostart_systemd.md).

## Phạm vi hiện tại

Phiên bản hiện tại tập trung vào mô hình một Dock và một UAV cố định. Chưa có cơ chế reserve/release, điều phối nhiều UAV, safety controller hoặc điều khiển flight mode. Các service set status chỉ dùng trong ROS 2 nội bộ; cấu hình Zenoh mặc định không bridge service/action.

## Yêu cầu

Đã kiểm thử theo hướng triển khai sau:

- Ubuntu 24.04 và ROS 2 Jazzy.
- `colcon`, `ament_cmake`, `rclcpp`, `sensor_msgs`.
- `px4_msgs` tương thích với các message PX4 mà node sử dụng.
- `gpsd` trên máy Dock nếu dùng GPS thật.
- `zenoh-bridge-ros2dds` nếu cần kết nối Dock–UAV qua mạng.
- PX4 SITL và `MicroXRCEAgent` nếu chạy test UAV/SITL.

Kiểm tra các công cụ trước khi chạy:

```bash
command -v ros2
command -v colcon
command -v zenoh-bridge-ros2dds   # chỉ bắt buộc khi dùng Zenoh
ros2 pkg prefix px4_msgs         # chỉ bắt buộc cho node UAV
```

## Cài đặt và build

```bash
git clone <URL_REPOSITORY_CUA_BAN> docklink_cpp_ws
cd docklink_cpp_ws

source /opt/ros/jazzy/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y

colcon build --symlink-install
source install/setup.bash
```

Nếu `px4_msgs` chưa có trong môi trường ROS 2, hãy cài package PX4 tương thích trước khi build. Có thể xác nhận bằng `ros2 pkg prefix px4_msgs`.

Mỗi terminal mới cần nạp môi trường:

```bash
cd docklink_cpp_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

## Chạy nhanh không cần phần cứng

Test Dock với GPS giả, không cần `gpsd`:

```bash
./scripts/test_dock_only_fake_gps.sh
```

Hoặc chạy Dock fake kèm Zenoh bridge để thử topology mạng:

```bash
./scripts/run_dock_fake_all.sh
```

Các script test sẽ giữ process chạy để bạn quan sát topic. Dừng bằng `Ctrl+C`.

## Chạy với phần cứng thật

### Dock

Đảm bảo `gpsd` đang chạy và lắng nghe cổng TCP `2947`:

```bash
sudo systemctl restart gpsd
./scripts/run_dock_real.sh
```

### UAV

Đảm bảo PX4 và Micro XRCE Agent đang publish các topic `/fmu/out/...`:

```bash
./scripts/run_uav_real.sh
```

### Chạy application và Zenoh bridge cùng nhau

Trên máy Dock:

```bash
./scripts/run_dock_all.sh
```

Trên máy UAV, truyền IP VPN/IP nội bộ của Dock:

```bash
DOCK_NETBIRD_IP=100.x.y.z ./scripts/run_uav_all.sh
# hoặc
./scripts/run_uav_all.sh 100.x.y.z
```

Địa chỉ mặc định trong script chỉ là giá trị mẫu; nên truyền địa chỉ thật bằng biến môi trường hoặc tham số dòng lệnh.

## Kiểm thử với PX4 SITL

Khởi động PX4 SITL và `MicroXRCEAgent` trước, sau đó chạy:

```bash
./scripts/test_uav_only_sitl.sh
```

Để kiểm thử cả hai node trên một máy, trong đó GPS Dock được giả lập:

```bash
./scripts/test_single_machine_sitl.sh
```

Các test kiểm tra GPS, status, quan sát peer và service chuyển trạng thái. Nếu topic PX4 không tồn tại, phần Dock fake vẫn có thể được kiểm tra độc lập.

## Topic và service

Với cấu hình mặc định:

| Thành phần | Giao diện | Ý nghĩa |
| --- | --- | --- |
| Dock | `/dock/dock_01/gps_raw` | GPS thô hợp lệ từ gpsd |
| Dock | `/dock/dock_01/gps` | GPS Dock đã được core xác nhận |
| Dock | `/dock/dock_01/status` | Trạng thái Dock |
| UAV | `/uav/uav_01/gps` | GPS/vận tốc từ PX4 |
| UAV | `/uav/uav_01/status` | Trạng thái UAV và sức khỏe peer Dock |
| UAV | `/target/gps` | Dock GPS chuyển sang `sensor_msgs/NavSatFix` |
| Cả hai | `/<role>/<id>/set_status` | Set status cục bộ |

Các hằng số status được định nghĩa trong `docklink_interfaces/msg/LinkStatus.msg`: Dock dùng nhóm `10–12`, UAV dùng nhóm `20–22`.

Xem dữ liệu nhanh:

```bash
ros2 topic list
ros2 topic echo /dock/dock_01/status
ros2 topic echo /uav/uav_01/status
ros2 interface show docklink_interfaces/msg/LinkGps
ros2 interface show docklink_interfaces/msg/LinkStatus
```

Ví dụ set status UAV:

```bash
ros2 service call /uav/uav_01/set_status docklink_interfaces/srv/SetLinkStatus \
  "{status: 20, reason: 'manual_approaching'}"
```

## Cấu trúc hệ thống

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
  input RC                 ├─ /uav/uav_01/status
                          └─ /target/gps
```

### Các lớp trong project

1. `docklink_interfaces`: định nghĩa contract message/service, không chứa business logic.
2. `docklink_dock_cpp`: kết nối gpsd, kiểm tra GPS freshness và phát status Dock.
3. `docklink_uav_cpp`: nhận dữ liệu PX4, phát GPS/status UAV, chuyển GPS Dock thành `NavSatFix`.
4. `config/zenoh`: cấu hình kết nối peer giữa hai máy.
5. `scripts`: chuẩn hóa môi trường, chạy node/bridge, fake data và test.

## Zenoh hoạt động như thế nào

Mỗi máy vẫn chạy ROS 2 DDS nội bộ. Biến `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` giữ discovery local, còn `zenoh-bridge-ros2dds` làm nhiệm vụ nối graph ROS 2 qua mạng:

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

- Bridge Dock chạy `peer` mode và listen `tcp/0.0.0.0:7447`.
- Bridge UAV chạy `peer` mode và connect tới `tcp/<DOCK_IP>:7447`.
- Multicast scouting bị tắt để topology rõ ràng và phù hợp mạng VPN/4G.
- `domain: 42` phải giống nhau ở hai bridge và các ROS node local.
- `allow` chỉ cho phép bốn topic GPS/status của Dock và UAV đi qua mạng.
- GPS được đặt priority `express`, status có priority thấp hơn.
- Service/action không được bridge trong cấu hình mặc định; lệnh set status chỉ có tác dụng trên máy nơi service tồn tại.

Có thể chỉnh allowlist và endpoint tại:

- `config/zenoh/dock_ros2dds_bridge.json5`
- `config/zenoh/uav_ros2dds_bridge.json5`

## Cấu hình

Hai file YAML là điểm chỉnh chính:

- `src/docklink_dock_cpp/config/dock.yaml`: ID Dock/UAV, gpsd, topic và timeout GPS.
- `src/docklink_uav_cpp/config/uav.yaml`: ID, topic PX4, timeout peer và ngưỡng RC takeoff.

Sau khi sửa YAML, không cần rebuild nếu file được cài bằng symlink; chỉ cần khởi động lại node. Khi đổi tên ID hoặc topic, hãy cập nhật đồng thời allowlist Zenoh và lệnh test.

## Điểm nổi bật để giới thiệu trên Git

- Kiến trúc phân lớp rõ: interface → node C++ → transport bridge → script vận hành.
- Chuẩn hóa GPS từ hai nguồn khác nhau (`gpsd` và PX4) thành một message chung.
- Có kiểm tra dữ liệu hợp lệ, fix type, timestamp freshness, peer health và fallback altitude.
- Thiết kế mạng có chủ đích: DDS chỉ local, Zenoh route có allowlist, không expose toàn bộ PX4 graph.
- Hỗ trợ cả hardware path, fake-data path và PX4 SITL path.
- Có service và status state machine tối giản để module khác tích hợp.
- Có script all-in-one và systemd autostart, thuận tiện triển khai trên edge computer.
- Code C++17, package ROS 2 chuẩn `ament_cmake`, dễ mở rộng sang nhiều phương tiện.

## Giới hạn và hướng phát triển

- GPSD bridge hiện dùng parser JSON tối giản cho bản tin TPV và hỗ trợ IPv4.
- Mô hình định danh mặc định là một Dock–một UAV.
- Chưa có authentication/encryption riêng ở tầng application; nên đặt Zenoh trên VPN hoặc mạng tin cậy.
- Có thể phát triển tiếp: multi-UAV namespace, QoS profile riêng, reconnect/backoff nâng cao, diagnostics, test tự động bằng `launch_testing` và quản lý mission/landing.

## License

Apache-2.0. Hãy cập nhật maintainer, email, URL repository và thông tin license nếu bạn fork project cho mục đích phát hành cá nhân.

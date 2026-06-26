# CTUAV Dock-UAV Link C++ MVP

Scope:

- 1 Dock - 1 UAV cố định.
- Không reserve/release.
- Hai bên gửi GPS và Status liên tục.
- Dock GPS lấy từ gpsd bridge node.
- UAV GPS lấy từ PX4 VehicleGlobalPosition.
- UAV velocity lấy từ PX4 VehicleLocalPosition.
- UAV WANNA_TAKEOFF lấy từ PX4 InputRc theo YAML.

## Topics

Dock publish:

```bash
/dock/dock_01/gps
/dock/dock_01/status

# ctuav_link_cpp_ws

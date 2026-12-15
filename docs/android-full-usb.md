# Android Full USB — T0 baseline

Ngày chốt baseline: 2026-12-15. Phạm vi phần mềm là luồng live SLAM và single-goal Nav2 trên nhánh riêng `feat/android-full-usb`. Không nạp firmware, ARM, gửi lệnh xe hoặc thử phần cứng trong mốc này.

## Git và cấu hình đối chứng

- HEAD ban đầu: `e13e7a85d4685886d48d37a1d304962dbe3e797e` (`origin/simplify`). Worktree riêng sạch trước khi sửa; không có diff baseline.
- `origin/main`: `63117ad5041ae0d31af532a1cb2e2d77d0e38e91`.
- `origin/feat/rviz-map-home`: `69f46c3e0e5d4b603df5e90d558bb77f3c857d60`.
- `feat/note20-hybrid-usb-wifi` / `782d97c` không có trong refs hay object database đã fetch. Dùng số liệu 5 Hz odom và khoảng 5.7 Hz heartbeat collision trong kế hoạch làm hồi quy; không suy diễn hành vi callback hybrid chưa có trong repo.
- `config/robot/robot_params_real.yaml` SHA256: `d7e52d033a2a7b59138aeef987056b330501cf6247267a2d4922d8b0b368854e`. Calibration, ngưỡng pin và YAML thật không bị sửa.
- Manifest trong `ros2_ws/src`: `vehicle_bringup`, `vehicle_control`, `vehicle_dashboard_gateway`, `vehicle_description`, `vehicle_lidar`, `vehicle_localization`, `vehicle_mppi_critics`, `vehicle_navigation`, `vehicle_operator_interfaces`, `vehicle_robot_link`, `vehicle_rviz_control`, `vehicle_simulation`.
- Interface hiện có được sinh từ `vehicle_operator_interfaces/CMakeLists.txt`: `ConfirmDisarm`, `GuardedVelocity`, `CollisionSample`.

## Luồng hiện tại được xác nhận trong source

```text
ORCD v4 qua UDP/Wi-Fi
  DriveSession → DriveBridge → /odom + odom→base_footprint + /robot/drive_state

Radar TCP + HTTP odom → LiDAR/odom nodes → /scan_raw, /odom
  /scan_raw → footprint filter → /scan → SLAM Toolbox → /map

RViz guarded goal → Nav supervisor → /robot/nav2/navigate_to_pose
  controller → verified velocity → guarded smoother → collision authority
  → guarded monitor → /cmd_vel_navigation → DriveBridge → ORCD CMD
```

- `DriveLinkService` chỉ mở UDP khi Wi-Fi đã kết nối; khi mất Wi-Fi, dừng socket, hủy session và thay session mailbox. Session hiện có xác thực HMAC, challenge/join, STOP, lease, source và STATE.
- Firmware `main.cpp` có một runtime Serial writer trong `usb_task`, nhưng `LidarConsole::poll_rx` vẫn đọc giao thức dòng trên cùng Serial; queued log và telemetry cũng dùng Serial. USB-only phải tắt consumer/producers xung đột, giữ motor/IMU/I2C ở control task và chỉ một owner CDC.
- Odom trên nền hiện tại được phát bởi `DriveBridge`/odom node; không lấy odometry từ callback LiDAR. ROS giữ một `odom→base_footprint` động và một mount TF tĩnh.
- Nav2 single-goal đi qua supervisor và guarded velocity chain. Collision monitor dùng `OdomAlignedScan`; pose TF cũ hơn 150 ms bị từ chối. Operator lease, firmware lease/watchdog, PS4 interlock và STOP vẫn là authority an toàn.
- Robot mapping hiện khởi tạo transport mạng. USB-only cần profile riêng trong cùng launch để không tạo drive bridge, odometry hoặc nguồn vận tốc thứ hai.
- `tools/simulation/generate_map_from_world.py` là map generator được kiểm tra. Không chạy hay sửa generator ở baseline.

## Môi trường và kiểm thử baseline

| Kiểm tra | Kết quả | Bằng chứng / giới hạn |
|---|---|---|
| PlatformIO native | PASS | `pio test -e native`: 382/382 test đạt trên baseline. |
| Firmware `s3_serial` | PASS | `pio run -e s3_serial`; RAM 88,412/327,680 byte (27.0%), flash 874,089/3,342,336 byte (26.2%). SHA256 `firmware.bin`: `eb5b6f8ea08dba20c2d9acc5c71f6c63b9b02bca65deb169d606345a2edff1ae`. Artifact là build tạm, không được nạp. |
| ROS toolchain | PASS | Ubuntu 24.04.5 amd64, ROS 2 Jazzy, Python 3.12.3, colcon-core 0.21.3; không phải WSL hay ARM64/PRoot. `ros-jazzy-nav2-collision-monitor` là `1.3.14-1noble.20261105.142218`. |
| `colcon list --names-only` | PASS | Liệt kê đủ 12 package trong manifest. |
| `rosdep check` toàn workspace | BLOCKED | Sau khi cài dependency cho P0 còn thiếu 8 key thuộc mô phỏng/ros2_control: `ros-jazzy-controller-manager`, `ros-jazzy-hardware-interface`, `ros-jazzy-joint-state-broadcaster`, `ros-jazzy-mecanum-drive-controller`, `ros-jazzy-ros2-control`, `ros-jazzy-gz-ros2-control`, `ros-jazzy-ros-gz-bridge`, `ros-jazzy-ros-gz-sim`. ROS container chạm giới hạn dung lượng khi cài toàn bộ dependency; phần thiếu không nằm trong USB live-mapping runtime. |
| ROS build lõi | PARTIAL | 9 package lõi build đạt: `vehicle_description`, `vehicle_mppi_critics`, `vehicle_operator_interfaces`, `vehicle_lidar`, `vehicle_localization`, `vehicle_rviz_control`, `vehicle_navigation`, `vehicle_robot_link`, `vehicle_dashboard_gateway`. Bỏ qua `vehicle_control`/`vehicle_simulation` do thiếu ROS-Gazebo/ros2_control; `vehicle_bringup` cần hai package đó trong ament index nên build thất bại trước khi compile. |
| ROS tests | PARTIAL | 6 package đã chạy 619 test; colcon báo 3 failures và 3 skipped. Hai assertion `vehicle_navigation.test_use_sim_time` lỗi vì `vehicle_bringup` chưa được cài; đây là hệ quả của package bị chặn khỏi build, không phải lỗi USB mới. `vehicle_bringup` chưa chạy test. |
| ESP32-S3 USB-only, Termux/PRoot, Note20 và xe thật | NOT RUN | Target `s3_usb_only` chưa tồn tại ở baseline. Không có Android/board/xe trong cloud. H0–H3 cần chủ xe thực hiện. |

## Recovery và quyết định phạm vi

Baseline được giữ ở commit gốc của nhánh riêng; checkout `AGV-Car` và `AGV-Car-baseline` không bị sửa. Tại H0, rollback phần mềm bằng SHA tương thích đã ghi và firmware backup có hash trước khi chủ xe nạp. Không tự chọn Wi-Fi làm fallback sau USB loss. Tiếp tục T1–T8 theo P0 single-goal; P1 giữ ngoài phạm vi. Các cổng phần cứng H0–H3 vẫn là BLOCKED cho tới khi có bằng chứng tại chỗ.

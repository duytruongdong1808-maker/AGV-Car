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

## T8 — USB-only qualification và bàn giao

### Phạm vi của các công cụ

- `scripts/test/validate_usb_only.py` chỉ chạy fixture fake ORC và byte codec ORCU dùng trong repo. Không nhận thiết bị USB, địa chỉ host, khóa, ARM hay lệnh motor. Key fixture sinh ngẫu nhiên, không được ghi vào artifact. File JSONL/summary mới tạo ở mode `0600`, từ chối `/dev/*` và symlink. Mặc định artifact nằm trong `$HOME/agv-usb-evidence/<SHA>/`.
- `scripts/test/usb_sensor_window.py` chỉ subscribe các topic cố định và tra TF; không có publisher, service điều khiển, USB hay socket mạng. Chỉ bắt đầu cửa sổ sau khi thấy đúng một publisher cho từng topic; phải thu đủ ít nhất 60 giây và mẫu bắt buộc. Tốc độ được đặt tên `observed_hz` vì đây là tốc độ DDS subscriber nhận được, không phải phép đo độc lập ở publisher. `stop_latency_ms` là thời gian từ collision revoke đến lệnh zero quan sát trong ROS; không phải thời gian PWM hoặc xe dừng vật lý.
- Mọi fixture offline chỉ chứng minh logic software trên host. Chúng không thay cho firmware target, ARM64/PRoot, USB CDC thật, hay H1–H3.

### C1 — Lệnh kiểm tra

Chạy tại repo root trên bản SHA cần kiểm tra. `stationary` yêu cầu tối thiểu 60 giây giả lập; `load` yêu cầu 600 giây. `fault-matrix` chạy 20 tình huống C2. Trên archive, đặt `AGV_RELEASE_SHA` bằng SHA trong tên thư mục giải nén để artifact giữ đúng danh tính nguồn.

```bash
python3 scripts/test/validate_usb_only.py --fixture stationary --duration 60
python3 scripts/test/validate_usb_only.py --fixture stationary --duration 600 --profile load
python3 scripts/test/validate_usb_only.py --fixture fault-matrix
bash scripts/test/acceptance_minimal_nav.sh
```

Trước khi chạy `acceptance_minimal_nav.sh`, đọc script: nó khởi động Gazebo với `ROS_DOMAIN_ID=187`, localhost discovery và process group riêng; nó không được dùng trong khi robot thật cùng ROS discovery đang chạy. Gazebo regression không phải USB acceptance.

Trên điện thoại, sau khi mapping/SLAM/Nav2 đã sẵn sàng và các topic có một publisher, dùng observer trong terminal ROS. Chạy ít nhất ba cửa sổ 60 giây sau warm-up, gồm RViz tắt/bật, rồi một cửa sổ 10 phút có tải. Lưu JSONL cục bộ và giữ nội dung riêng tư khi chia sẻ.

```bash
python3 ../scripts/test/usb_sensor_window.py \
  --seconds 60 --output "$HOME/usb-window-$(date +%s).jsonl"
```

Kỳ vọng review cho thiết bị là scan gần 5 Hz, STATE/odom gần 20 Hz, gap odom tối đa dưới 120 ms và pose `odom→base` tại scan không cũ quá 150 ms. Đây là ngưỡng đánh giá; không thay đổi timeout, tốc độ, duty hoặc bảo vệ để làm bài đo đạt. Nếu thiếu TF, lifecycle, lease, samples, discovery, hoặc có nonzero sau revoke, dừng nghiệm thu và giữ nguyên artifact để chẩn đoán.

### H0 — Đóng gói và chuẩn bị rollback

Tạo source cho điện thoại và source firmware thành hai archive riêng từ cùng SHA sạch. Không chép `build/`, `install/`, binary x86_64, hay file secrets cục bộ. Archive firmware dưới đây chứa source và example header; nó không phải firmware đã build hay đã được duyệt để nạp.

```powershell
$rev = git rev-parse --short HEAD
$phoneArchive = "../agv-usb-$rev.tar.gz"
$firmwareArchive = "../agv-firmware-source-$rev.tar.gz"
if (Test-Path -LiteralPath $phoneArchive) { throw 'Phone archive already exists' }
if (Test-Path -LiteralPath $firmwareArchive) { throw 'Firmware archive already exists' }
git archive --format=tar.gz --output="$phoneArchive" HEAD -- `
  ros2_ws/src config/robot tests/fixtures/usb_link `
  scripts/test/acceptance_minimal_nav.sh scripts/test/acceptance_headless.sh `
  scripts/test/validate_minimal_nav.py scripts/test/fixtures/minimal_nav_world.sdf `
  scripts/test/validate_usb_only.py scripts/test/test_validate_usb_only.py `
  scripts/test/usb_sensor_window.py docs/android-full-usb.md
if ($LASTEXITCODE -ne 0) { throw 'Phone source archive failed' }
git archive --format=tar.gz --output="$firmwareArchive" HEAD -- `
  firmware/esp32_mecanum_controller config/robot
if ($LASTEXITCODE -ne 0) { throw 'Firmware source archive failed' }
Get-FileHash -Algorithm SHA256 -LiteralPath $phoneArchive
Get-FileHash -Algorithm SHA256 -LiteralPath $firmwareArchive
```

Trên Linux, liệt kê và giải nén cả hai vào thư mục rỗng; kiểm SHA256, giữ nguyên cấu trúc, xác nhận `usb_callback.sh` có mode `100755`, fixture files có trong source package, và không có `wifi_secrets.h`, `drive_link_secrets.h`, key thật hoặc binary firmware. Chủ xe lưu bản đang chạy và hash backup trước khi tự build/nạp. Chỉ nạp khi đã xác minh board/partition và quy trình rollback; không erase toàn bộ hay đoán offset. Provision bí mật riêng trên thiết bị cục bộ, không commit hoặc gửi archive chứa bí mật.

Termux nhận source package theo SHA vào thư mục riêng. Cài dependencies khi còn mạng; build ROS Jazzy trong Ubuntu 24.04 ARM64 PRoot trên điện thoại, không dùng overlay build từ Cloud amd64. Dùng đúng version `nav2_collision_monitor` 1.3.14 nếu vẫn là dependency của SHA. Kiểm interface type support, `ros2 launch ... --show-args`, callback executable và checksum trước khi rời mạng.

```bash
# Termux: chạy sau khi chép archive vào Download; so SHA256 với manifest đã nhận.
termux-setup-storage
pkg update && pkg install python libusb termux-api
read -r -p 'Release SHA: ' REV
ARCHIVE="$HOME/storage/downloads/agv-usb-$REV.tar.gz"
sha256sum "$ARCHIVE"
ROOT_AGV="$HOME/agv-usb-$REV"
mkdir "$ROOT_AGV" && tar -xzf "$ARCHIVE" -C "$ROOT_AGV"
test -x "$ROOT_AGV/ros2_ws/src/vehicle_lidar/vehicle_lidar/usb_callback.sh"
proot-distro login ubuntu --shared-tmp --bind "$ROOT_AGV:/root/agv-usb"
```

```bash
# Ubuntu PRoot: một lần cài/build trên Note20, lúc còn mạng.
cd /root/agv-usb/ros2_ws
source /opt/ros/jazzy/setup.bash
dpkg --print-architecture
dpkg-query -W ros-jazzy-nav2-collision-monitor
colcon list --names-only
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install \
  --executor parallel --parallel-workers 2 --packages-up-to vehicle_bringup \
  --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
ros2 pkg prefix vehicle_bringup
ros2 pkg prefix vehicle_robot_link
python3 -c 'from vehicle_operator_interfaces.srv import ConfirmDisarm; from rclpy.type_support import check_for_type_support; check_for_type_support(ConfirmDisarm)'
ros2 launch vehicle_bringup robot_mapping.launch.py --show-args
```

### H1 — Cold start offline khi xe đứng yên

Sau H0, ngắt laptop, tắt Wi-Fi và dữ liệu di động, xác nhận OTG/cáp data và nguồn riêng nếu cần. Termux là chủ CDC duy nhất; không chạy serial monitor hay một relay thứ hai. PS4 giữ neutral, xe đứng yên, operator observe-only và chưa ARM. Khởi động một relay, một USB-only launch, rồi kiểm `/robot/drive_state`, `/robot/hardware_status`, `/odom`, `/scan_raw`, `/scan`, TF, collision sample và lifecycle. Chỉ đo khi mapping/nav graph ổn định. Thu ba cửa sổ 60 giây và một cửa sổ 10 phút như trên; sau đó kiểm mất LiDAR/USB khi disarmed. Reconnect không được tự ARM, bật LiDAR hay phát goal.

```bash
# Terminal A — Termux gốc. Không chạy serial monitor hoặc relay khác.
read -r -p 'Release SHA: ' REV
cd "$HOME/agv-usb-$REV"
export PYTHONPATH="$PWD/ros2_ws/src/vehicle_lidar"
termux-x11 :0 &
termux-usb -l
python3 -m vehicle_lidar.usb_bridge serve-full
```

```bash
# Terminal B — mở một Ubuntu PRoot session và source ROS.
read -r -p 'Release SHA: ' REV
proot-distro login ubuntu --shared-tmp --bind "$HOME/agv-usb-$REV:/root/agv-usb"
cd /root/agv-usb/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=91 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export DISPLAY=:0 QT_QPA_PLATFORM=xcb
ros2 launch vehicle_bringup robot_mapping.launch.py \
  transport:=usb_only observe_only:=true drive:=true nav2:=true \
  gateway:=true slam:=true rviz:=true mirror_scan:=false \
  mirror_scan_left_right:=true
```

Chỉ chạy một launch. Ở terminal ROS riêng cùng PRoot, source cùng overlay/domain rồi kiểm các topic/TF và chạy sensor observer. Chỉ chủ xe thao tác Start LiDAR sau khi đã xác nhận trạng thái/lease observe-only và toàn bộ gate readiness.

### H2 — Dừng và phục hồi có kiểm soát

Chỉ sau H1 và do chủ xe thực hiện tại chỗ, trên rig có chặn cơ khí/phương tiện cắt nguồn độc lập. Kiểm battery, calibration, neutral, E-stop, lease, PS4 source, pose/map/scan, collision clear và Nav2 active. Thử STOP khi ARM pending và mission active; xác nhận zero, cancel, firmware disarm, không có lệnh trễ hay auto-resume. Không cố ý rút cáp khi xe chạy tự do. Ghi riêng lệnh cuối, phản hồi firmware, PWM-safe và thời gian dừng vật lý bằng thiết bị đo phù hợp.

### H3 — Một goal từ RViz trên điện thoại

Chỉ sau H2, tại khu vực trống và có người giữ nút cắt nguồn. Xác nhận đúng một goal qua panel guarded của RViz; không gọi backend action trực tiếp. Ghi SHA, UUID/status accepted→executing→result, pose cuối qua TF, tolerance runtime, collision/lifecycle/lease, `/cmd_vel_navigation`, odometry và bag tối thiểu. Thành công chỉ khi backend báo `SUCCEEDED`, sai số pose nằm trong goal checker đang chạy, xe thực sự đến đích rồi dừng, lệnh về zero và không xuất hiện nonzero muộn. Ghi ảnh/map và quan sát vật lý. Gọi `prepare_shutdown` theo runbook sau khi disarm; bất kỳ thiếu bằng chứng, STOP, stale TF, lease/source mất hoặc hành vi lạ nào đều kết thúc lượt và yêu cầu chẩn đoán.

### Trạng thái T8 trong Cloud

Các archive và fixture evidence dưới đây được tạo từ code commit `360f3716adc22460aea5417cb86c7fda9b799045`; commit tiếp theo chỉ ghi lại checksum/runbook. `release-manifest.json` và `SHA256SUMS` tổng hợp tất cả hash. Đây là source package để review/build; không có firmware binary.

| Artifact | SHA256 |
|---|---|
| [Phone source archive](</workspace/AGV-Car-full-usb-release/360f371/agv-usb-360f371.tar.gz>) | `6442692444785502f0e23660458b09230a1a3593c40b5a3ce54b00433937a3d4` |
| [Firmware source archive](</workspace/AGV-Car-full-usb-release/360f371/agv-firmware-source-360f371.tar.gz>) | `0a4aab3081dc9493ea4f26ca3d306f896e3d40781e46117bc5f1b7411bd9e706` |
| [Release manifest](</workspace/AGV-Car-full-usb-release/360f371/release-manifest.json>) | `41cd66dbbfbd7764add1a56938b58d09d3f66b56526452b6a0c28cef87d28803` |
| [SHA256SUMS](</workspace/AGV-Car-full-usb-release/360f371/SHA256SUMS>) | `5610b7ee519a590f96b8e0d8f16b2289d74cbda660fee7b73c892f4f1317a97f` |
| [Stationary 60 s summary](</workspace/AGV-Car-full-usb-release/360f371/evidence/agv-usb-t8-360f371-stationary.summary.json>) | `10ecd4fa6af6078128a6b7bde82033ee50f785005e92ef993c2e61a6b737fdf8` |
| [Simulated load 600 s summary](</workspace/AGV-Car-full-usb-release/360f371/evidence/agv-usb-t8-360f371-load-600s.summary.json>) | `61817a11de7bf78178e182f9964c897a0b9e320a5e775fec999dca2f63bb83bd` |
| [C2 fault matrix summary](</workspace/AGV-Car-full-usb-release/360f371/evidence/agv-usb-t8-360f371-fault-matrix.summary.json>) | `217f8d20c828db85dcad3c912eb5ad24f9960b2740b89572a715cb261f72a67a` |

| Mốc | Trạng thái | Bằng chứng và giới hạn |
|---|---|---|
| Python T8, wire/transport regression | PASS | `py_compile`; 35 pytest gồm harness, wire và transport. |
| ROS package build/test đã chọn | PASS | `vehicle_lidar`, `vehicle_robot_link`, `vehicle_dashboard_gateway` build; XML hiện tại ghi 231 + 175 + 190 test, không lỗi/failure/skip. |
| Stationary fixture 60 giây | PASS | 1.200 STATE, 1.200 HW, 300 scan; 20/20/5 Hz giả lập; zero drop/gap/reorder; disarmed; key vector 7 accepted/1 rejected. Đây là fake ORC, không có ROS graph. |
| C2 fault matrix | PASS | 20/20 fixture cases; mỗi dòng ghi source SHA, platform và firmware SHA `NOT RUN`. Không phải phép thử board/rig. |
| Simulated 10-minute load profile | PASS | 12.000 STATE, 12.000 HW, 3.000 scan; clock giả lập 600 giây. Phép tính tải nhỏ trong fixture không đại diện CPU/thermal của Android hoặc ROS. |
| Sensor observer thật | NOT RUN | Chỉ `--help` đã kiểm. Không có Note20 hoặc graph/USB thật trong Cloud. |
| Gazebo minimal-nav C1 | BLOCKED | Script thoát vì `vehicle_bringup` không có trong ament index; workspace build cũng thiếu `nav2_mppi_controller`. |
| Native PlatformIO | PASS (lần chạy T5) | 408/408; đây là firmware source hiện tại nhất. T6–T8 không thay đổi firmware. Cloud hiện không có PlatformIO CLI (`pio: command not found`) nên không chạy lại ở T8. |
| ESP32-S3 `s3_usb_only` build | BLOCKED ở source T5 mới nhất | T2 build `s3_usb_only` và `s3_serial` đạt, nhưng firmware source đã đổi tại T4/T5. T4 build lại bị chặn khi cài toolchain; không có target build sau các thay đổi T5. CLI hiện không cài. Gói bàn giao chỉ là source; chủ xe cần build source đúng SHA trước khi chuẩn bị firmware. |
| WSL clean build, Android ARM64/PRoot, H0–H3 | NOT RUN / BLOCKED | Cần toolchain và Note20/board/xe của chủ xe. Không flash, ARM, hoặc điều khiển robot từ Cloud. |

T8 chưa được công nhận hoàn tất về release vì C1 target build/Gazebo, Android ARM64/PRoot và H0–H3 còn thiếu. Không gọi Full USB hoàn tất khi chưa có bằng chứng H3.


### Điều kiện tương thích của bản sửa sau 50a269d

Dùng source ROS và firmware `s3_usb_only` từ cùng bản phát hành. Bản sửa yêu cầu
capability STATE proof ở USB BOOT_CAPS. Chuỗi phiên bản ORCD v4 không đủ để
nhận diện hai bản USB tương thích. Cập nhật hash của cả hai archive khi tạo bản
phát hành. Bảng SHA cũ ở trên lưu bằng chứng Cloud theo commit 360f371.

Trong H1, `observe_only:=true` cho phép lấy lease để bật/tắt LiDAR khi xe đứng
yên. Start lái và bàn giao nguồn bị chặn. Khi Start LiDAR, kiểm tra link, pin,
phần cứng, PWM và quyền sở hữu trước. Sau ACK, chờ firmware báo RUN cùng scan
hợp lệ. Đo lại khi LiDAR chạy đứng yên trong ít nhất 60 s, ghi cả khoảng hụt
scan/STATE và watchdog. Hãy giữ nguyên điều kiện H2/H3 trong runbook.

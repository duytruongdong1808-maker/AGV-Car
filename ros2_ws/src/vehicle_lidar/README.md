# LDS02RR trên ORC K2 — M4/A1 (giắc A0–A1)

Dashboard radar được mang từ project `lidar-home-test`, giữ giao diện và các
chế độ xem vòng mới nhất/giữ vệt/xoay hình. Firmware hub dùng driver và scan
aggregation từ cùng project. Đây là xem scan; chưa phải SLAM hoặc bản đồ.

## Wiring và khóa nguồn

| LDS02RR | ORC hub |
| --- | --- |
| TX, logic 3,3 V | Chân A1/GPIO2 trên đầu nối ghi A0-A1, UART1 RX, 115200 8N1 |
| RX | Không nối; firmware không gán UART TX |
| MOT+/MOT− | M4, cầu H điều khiển bởi PWM GPIO14 / DIR GPIO13 |
| VCC cảm biến | Nguồn 5 V phù hợp; xác nhận điện áp/dòng trước khi nối |
| GND | GND chung |

M4 dùng chung pin danh định **7,4 V**; trạng thái nguồn pin 7,4 V bật đã được
xác nhận. Host bridge chỉ chấp nhận firmware ORC_K2 `orc-lds02rr-7` với RX GPIO2,
M4/PWM GPIO14 và DIR GPIO13. PID mặc định 5 Hz; khuyến nghị vận hành 5–6 Hz.
Trần duty bench vẫn 100%.
Cáp hiện tại đưa TX
vào chân A1/GPIO2 trên đầu nối có nhãn A0-A1; firmware v3 đọc RX GPIO1 nên
không nhận dữ liệu từ cáp này. Firmware v1/v2 dùng PWM8/DIR7 và cũng bị từ chối.
Cập nhật cả firmware lẫn host bridge, rồi kiểm tra hello/status readback báo v7
và mapping mới trước khi vận hành. Tên đầu nối A0-A1 vẫn giữ nguyên; mapping host
chỉ chọn chân A1/GPIO2 cho TX. Xác nhận pin bật chưa chứng minh motor tương thích
với nguồn M4.

Tốc độ dữ liệu cũng bị giới hạn bởi UART: một scan đủ gồm 90 packet × 22 byte,
UART 115200 baud 8N1 có thông lượng tối đa xấp xỉ 5,82 scan/giây. Firmware và
host nhận target 5–6 Hz cho cả PID đã hiệu chuẩn lẫn profile bench; cấu hình
bench vẫn công bố `motor_power_validated=false`. Ở 6 Hz, một scan đủ cần 11.880
byte/giây, vượt thông lượng UART 11.520 byte/giây, nên có thể thiếu packet và
không bảo đảm đủ 360 điểm. Nếu ba packet đo hợp lệ mới báo trên 6,5 Hz trải qua
ít nhất 300 ms, firmware tự STOP. Packet cũ không làm tăng dwell; mất packet
vẫn dùng watchdog 1,5 giây hiện có. Ngưỡng 6,5 Hz là bảo vệ phần mềm, chưa xác
minh tốc độ hoặc độ ổn định trên thiết bị thật.

Calibration thực
`kMeasuredLidarMaxDuty` trong `include/vehicle_measurements.h` vẫn bằng **0**.
Firmware v7 dùng `motor_control=pid`, mục tiêu mặc định 5 Hz, khuyến nghị 5–6 Hz,
`kLidarMotorBenchOverride=true`, `kLidarFixedFullDuty=false` và `max_duty=1.0`.
START rõ ràng cho PID điều chỉnh tới mục tiêu với trần duty 100%.
`motor_power_validated=false` vẫn được công bố: pin đã bật/xác nhận 7,4 V,
nhưng tương thích điện của motor và điện áp tại motor khi tải chưa được xác minh.
Host chỉ chấp nhận metadata PID bench đúng v7/RX2/PWM14/DIR13 và target 5–6 Hz.
PID đã hiệu chuẩn vẫn có trần tối đa 80%; PID bench tường minh có trần 100%
nhưng luôn công bố `motor_power_validated=false` và không tự xác nhận tương thích nguồn.

Boot/reconnect luôn STOP; chỉ chạy sau lệnh START rõ ràng. Muốn khóa lại, đặt
`kLidarMotorBenchOverride=false` rồi build/nạp lại. Không có lệnh từ dashboard
hoặc serial để nâng trần, sửa calibration hay bật override. Không áp mức 80%
của bench nguồn 5 V sang M4. Mục tiêu hiện tại 5 Hz phù hợp tốc độ tham khảo
của subsystem LDS, nhưng scan đầy đủ vẫn cần được xác minh bằng dữ liệu thật.
Cần xác minh rating motor, điện áp pin đầy, cực tính và dòng trên thiết bị thật.
Watchdog dừng nếu tốc độ không đạt 75% mục tiêu sau 10 giây; giới hạn trên
riêng dừng lượt chạy sau ba packet đo mới báo trên 6,5 Hz trong ít nhất 300 ms.

Không nối VCC LiDAR vào điện áp pin hoặc đầu ra M4. Xác định nhãn/thứ tự chân
giắc A0 thực tế trước khi cắm; bảng trên là mapping tín hiệu, không chỉ hướng giắc.

## Chạy dashboard trên Windows

Dashboard chính tại `dashboard/` tự khởi động cầu radar khi chạy `npm run dev`
nếu cổng cấu hình còn trống. Không tự kết nối COM hoặc chạy motor. Tab LiDAR
xác nhận giao diện radar đã tải và báo hướng khắc phục nếu không tải được.
Khi dùng bản static/preview, vẫn chạy cầu riêng bằng lệnh bên dưới.

Tại root repo:

```powershell
python -m pip install pyserial
& '.\Start Radar.ps1'
```

Mở http://127.0.0.1:8768, chọn COM và Kết nối. Kết nối chỉ gửi STOP,
hello/status và bật stream; không tự chạy motor. Nút START hiển thị mức thực
khi hub báo đúng profile và PWM sẵn sàng. Dừng server bằng Ctrl-C. Đóng băng hình không dừng motor.
Lượt chạy do USB khởi động sẽ yêu cầu STOP sau 4 giây nếu giao diện ngắt.
Lượt chạy PS4 dùng freshness tay cầm và không bị watchdog giao diện gia hạn
hoặc dừng; STOP rõ ràng từ web vẫn dừng được mọi lượt chạy.

Windows mode dành cho radar riêng. Để dùng đồng thời radar và ROS trong WSL,
chạy toàn bộ backend trong WSL như dưới đây; không nối TCP từ Windows bridge
sang WSL vì kiểm tra freshness dùng cùng miền đồng hồ monotonic.

## Dashboard và RViz dùng chung USB trong Ubuntu/WSL

Trên WSL dùng Ubuntu 24.04, ROS 2 Jazzy, `python3-serial` và `ros-jazzy-rviz2`.
Chuyển đúng USB hub sang WSL theo
[Microsoft USB/IP](https://learn.microsoft.com/en-us/windows/wsl/connect-usb).
Xác định BUSID/thiết bị hiện tại, không dùng số COM/BUSID lịch sử.

```bash
source /opt/ros/jazzy/setup.bash
cd /mnt/d/mecanum-autonomous-robot/ros2_ws
colcon build --symlink-install --packages-select vehicle_lidar
source install/setup.bash
ros2 run vehicle_lidar radar --port /dev/ttyACM0
```

Thay `/dev/ttyACM0` bằng thiết bị đã nhận diện, ưu tiên `/dev/serial/by-id/...`.
Dashboard mở tại http://127.0.0.1:8768. Terminal thứ hai:

```bash
source /opt/ros/jazzy/setup.bash
cd /mnt/d/mecanum-autonomous-robot/ros2_ws
source install/setup.bash
ros2 launch vehicle_lidar lidar.launch.py
```

Radar server là tiến trình duy nhất mở USB và chuyển scan qua TCP localhost
8769. ROS node chỉ đọc TCP. **Không chạy thêm `usb_bridge serve` hoặc serial
monitor khi radar đang giữ USB.** Chỉ có scan live sau khi firmware v7 đã được
chủ động nạp, hello/status readback xác nhận A1/GPIO2 và M4/PWM14/DIR13, wiring
đúng và người dùng bấm START. Firmware v3 với RX GPIO1 không nhận được TX từ
cáp đang dùng; firmware v1/v2 còn dùng mapping PWM8/DIR7, firmware v3/v4 có
mapping/mode cũ, v5 PID 5Hz bench, v6 fixed100. Host v7 từ chối v1-v6.
Mức pin 7,4 V đã được xác nhận bật, nhưng chưa xác nhận tương thích điện của
motor hoặc điện áp tại motor khi tải.

`max_duty=1.0` và phản hồi GPIO/I2C cho biết mức lệnh/đầu ra được xác nhận;
chúng không xác nhận tốc độ motor hay chất lượng scan. Chi tiết kết nối phân biệt
frame nhận đủ 90 packet với packet thiếu/lỗi, checksum, thứ tự packet và số điểm
có khoảng cách. Đủ packet không đồng nghĩa 360 tia có phản hồi: bề mặt/tường
không trả về điểm hợp lệ là bình thường. Giao diện không nội suy hoặc lấp khoảng
trống bằng dữ liệu cũ. `measurement_packets` đếm packet qua checksum, header và
index hợp lệ; bộ đếm này và bộ đếm CRC hiển thị riêng, và cả hai vẫn không chứng
minh rằng laser trả khoảng cách dùng được. Bộ đếm parser/index cũng hiển thị
riêng khi firmware cung cấp.
`last_run_duty_raw` và `last_run_pwm_hz` giữ giá trị lần chạy gần nhất sau STOP. Watchdog
startup/packet/tốc độ và heartbeat host 4 giây vẫn hoạt động.

## Probe, capture và replay không tự start

```bash
ros2 run vehicle_lidar usb_bridge --port /dev/ttyACM0 probe
ros2 run vehicle_lidar usb_bridge --port /dev/ttyACM0 status
# Headless thay cho radar; mặc định không START:
ros2 run vehicle_lidar usb_bridge --port /dev/ttyACM0 serve \
  --record-jsonl capture.jsonl --record-csv capture.csv
# Radar replay, không mở USB, nút điều khiển motor bị vô hiệu hóa:
ros2 run vehicle_lidar radar --replay capture.jsonl
```

Radar live cũng nhận `--record-jsonl` và `--record-csv`. Capture ghi file ở worker
nền với hàng đợi tối đa 8 scan; khi đĩa chậm, scan cũ nhất trong hàng đợi bị bỏ
để giữ dữ liệu mới. `capture_dropped_scans` chỉ đếm scan bị bỏ do hàng đợi đầy;
`capture_error` và `capture_pending` báo lỗi ghi file và scan còn chờ. Các trường
này hiển thị tình trạng capture trong `/api/state`; CLI báo capture chưa đầy đủ ra
stderr và trả mã lỗi nếu có scan bị bỏ hoặc lỗi ghi file. Thời điểm capture là
lúc scan vào hàng đợi, không phải lúc ghi xong xuống đĩa; thông tin này không
đồng bộ đầy đủ đồng hồ USB của firmware với đồng hồ host. JSONL giữ nhãn nguồn để
replay đổi session/sequence khi lặp bản ghi mà không bị coi là scan cũ; giao diện
hiển thị REPLAY, không gán nó là dữ liệu USB live. RViz nhận cùng TCP.

Các lệnh firmware: `hello`, `status`, `ping`, `start`, `stop`, `target 5..6`,
`stream ros`, `stream off`. Không cung cấp lệnh probe motor hoặc mở khóa nguồn.
`probe` của host chỉ đọc hello. Profile mặc định là `ORC_K2`; profile N16R8 cũ
vẫn được nhận khi chọn rõ `--expected-board S3_N16R8`.

## Geometry và timing

- `/scan`: `sensor_msgs/LaserScan`, QoS sensor data / Best Effort; frame `lidar_link`.
- 360 ô theo callback driver LDS02RR (`cw=true`), không đảo góc thêm lần nữa.
- mm → m; zero/unknown → NaN. `16.383 m` chỉ là trần mã hóa, chưa xác minh tầm đo.
- `header.stamp` ước lượng từ thời gian nhận/trễ hàng đợi và scan span;
  `time_increment=0`. Chỉ dùng bring-up đứng yên trước khi kiểm timing lúc di chuyển.
- RViz dùng Fixed Frame `lidar_link`, không dựng TF vị trí lắp giả. Launch mặc định
  `use_sim_time=false`; `rviz:=false` cho chạy headless.
- Node chỉ publish scan mới nhất, bỏ duplicate/stale, ngừng publish khi mất TCP,
  rồi tự kết nối lại. Reconnect không tự START motor.

## Kiểm tra

```bash
python3 -m pytest ros2_ws/src/vehicle_lidar/test -q
colcon test --packages-select vehicle_lidar --event-handlers console_direct+
colcon test-result --verbose
```

Hướng dẫn bench và mapping PWM xem
`firmware/esp32_mecanum_controller/docs/hardware/lidar-m4-a0.md` từ root repo.

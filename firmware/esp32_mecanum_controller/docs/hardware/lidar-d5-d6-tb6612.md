# LDS02RR — Grove D5/D6 + TB6612 ngoài

Firmware `orc-lds02rr-8`, control revision **3**, thay đường M4/A0–A1 cũ.
Người dùng đã xác nhận LiDAR chạy ổn định trên hub với cách đấu dưới đây.

## Đấu dây

| Điểm nguồn/tín hiệu | Nối tới |
| --- | --- |
| Grove D5/D6 dây vàng = D5 / GPIO8 | PWMA của TB6612 |
| TX LiDAR, logic 3,3 V | Grove D5/D6 dây trắng = D6 / GPIO9, UART1 RX 115200 8N1 |
| Cổng D3/D4 | Không dùng: dây vàng đo 0 V khi GPIO6 đang HIGH |
| Grove GND (đen) | Mass chung |
| Grove nguồn (đỏ) | Không nối; bọc cách điện |
| Pin dự phòng USB +5 V | VM TB6612 + VCC LiDAR + IN module ổn áp 5 V → 3,3 V |
| OUT 3,3 V module ổn áp | VCC + STBY + AIN1 của TB6612 |
| AIN2 + BIN1 + BIN2 + PWMB của TB6612 | GND |
| AO1 / AO2 | MOT+ / MOT− của LiDAR qua giắc hiện có |
| Tất cả GND | Hub + TB6612 + LiDAR + pin dự phòng + module ổn áp |

Laptop cấp nguồn hub qua USB. Không nối song song +5 V pin dự phòng với
nguồn hub. Không nối AO2 vào GND, không cấp pin robot 7–12 V cho LiDAR.
Xác nhận đúng cổng D5/D6, màu dây và OUT=3,3 V trước khi đấu khi đã ngắt nguồn.

Trên hub ORC, nhãn cổng Grove không khớp hoàn toàn pinout Yolo UNO: ở cổng
D3/D4, GPIO6 lên HIGH nhưng dây vàng D3 vẫn 0 V. Chỉ dùng chân đã đo xác nhận.

## Firmware

- Chỉ mở UART1 RX GPIO9; không mở UART phụ ở A0/GPIO1 hoặc đọc A1/GPIO2.
- GPIO8 (dây vàng D5/D6) điều khiển một đầu PWMA, 10 kHz / 11 bit, LEDC
  timer1/channel2. Đo bằng firmware dò tạm (GPIO8 HIGH, GPIO9 nháy 1 Hz) cho
  thấy dây vàng D5 = GPIO8 và dây trắng D6 = GPIO9.
  AIN1/STBY và AIN2 được đấu cố định; `dir_gpio=-1` không phải chân cần cắm.
- Không khởi tạo PWM GPIO14/13 của M4, không gửi lệnh START/STOP M4 qua I2C.
  Channel3 được để trống. Thư viện vẫn có thể xử lý STOP toàn bộ cổng của hub.
- M3 băng tải giữ GPIO5/4, timer0/channel0/1; bốn bánh giữ M1/M2/E1/E2.
- Giữ PID mặc định 5 Hz, target 5–6 Hz, checksum, ghép scan, nút tròn PS4,
  heartbeat, packet/startup watchdog và liên động lỗi. Boot/reconnect là STOP;
  diagnostic không chạy motor. Sau STOP phải có START mới.
- Giữ calibration `kMeasuredLidarMaxDuty=0` và bench override hiện có; chưa
  ghi nhận điện áp/dòng hay duty của bộ nguồn mới là đã đo. Trần duty bench là
  **100%** (`kBenchMaxDuty`, 5 V trên VM); `max_duty=1.0` vẫn mô tả quyền bench.
  Profile tốc độ thực tế giới hạn **80%** ở cả PID và callback, báo riêng bằng
  `speed_duty_ceiling=0.8`. START bắt đầu **50%**, tăng tuyến tính tới 80%
  trong tối đa **1000 ms** nếu chưa có feedback tốc độ hợp lệ. Khi có feedback,
  kết thúc ramp và seed I về 50% (hoặc trần thấp hơn), rồi PID bám target 5 Hz.
  Không giữ cố định 80% sau packet đầu; `kLidarFixedRunningDuty=0`.
  PID chống windup khi sai số đẩy đầu ra sâu hơn vào bão hòa; không tích phân
  lại tốc độ cũ khi thiếu sample. Ramp không tính vào I, không tự lặp lại khi
  đã vào PID. Nếu 80% vẫn không kéo motor, startup watchdog 7 s sẽ STOP.
  Xem [báo cáo cơ chế mới](lidar-soft-start-report.md) và test native.
- Lỗi LEDC là lỗi cục bộ (`pwm_fault`), không đánh dấu mất Motor Driver V2.
- PCNT phản hồi **pad GPIO8**, không đo RPM motor và không đo AIN1/AIN2.

`hello/status` phải báo `firmware=orc-lds02rr-8`,
`firmware_control_revision=3`, `rx_gpio=9`, `pwm_gpio=8`, `dir_gpio=-1`,
`motor_port=D5`, `motor_driver=TB6612FNG`, `motor_bus_required=false`.
Host `vehicle_lidar` (radar/dashboard, ROS bridge) chỉ chấp nhận đúng danh tính
v8 này với trần bench 1,0 và từ chối firmware v1–v7 (M4/A1). Khởi động lại
backend radar sau khi cập nhật. Không có dữ liệu RX phụ/I2C motor ở bản này.

## Kiểm tra

Build `s3_serial`, `s3_diagnostic`, `s3_wheel_test`, chạy unit test firmware,
và metadata; test `vehicle_lidar` và preflight cho host.
Sau khi đấu dây: kiểm STOP lúc boot, kiểm hello/status, START thủ công và
quan sát packet/scan, sau đó STOP và xác nhận motor dừng thật.

Lịch sử M4/A1 cũ được giữ trong [tài liệu cũ](lidar-m4-a0.md).

## Hub reset liên tục sau lỗi I2C

Nếu log khởi động lặp lại `Wire ... Error 263` rồi `task_wdt ... orc_control`,
bus I2C (GPIO11/12: Motor Driver V2 0x54, PS4 0x55, IMU 0x68) không trả lời.
Thường do tắt pin chính khi hub vẫn cắm USB: Motor Driver V2 mất nguồn hoặc
một thiết bị giữ SDA/SCL ở mức thấp. Tắt pin và rút USB vài giây, bật pin
trước rồi cắm USB. Nạp `s3_i2c_scan` để xem mức SDA/SCL và địa chỉ đang trả lời.

# LDS02RR — Grove D3/D4 + TB6612 ngoài

Firmware `orc-lds02rr-8`, control revision **3**, thay đường M4/A0–A1 cũ.
Đây là cấu hình phần mềm theo sơ đồ được chọn; chưa xác minh trên hub thực tế.

## Đấu dây

| Điểm nguồn/tín hiệu | Nối tới |
| --- | --- |
| Grove D3 / GPIO6 (vàng theo cáp OhStem) | PWMA của TB6612 |
| TX LiDAR, logic 3,3 V | Grove D4 / GPIO7 (trắng), UART1 RX 115200 8N1 |
| Grove GND (đen) | Mass chung |
| Grove nguồn (đỏ) | Không nối; bọc cách điện |
| Pin dự phòng USB +5 V | VM TB6612 + VCC LiDAR + IN module ổn áp 5 V → 3,3 V |
| OUT 3,3 V module ổn áp | VCC + STBY + AIN1 của TB6612 |
| AIN2 + BIN1 + BIN2 + PWMB của TB6612 | GND |
| AO1 / AO2 | MOT+ / MOT− của LiDAR qua giắc hiện có |
| Tất cả GND | Hub + TB6612 + LiDAR + pin dự phòng + module ổn áp |

Laptop cấp nguồn hub qua USB. Không nối song song +5 V pin dự phòng với
nguồn hub. Không nối AO2 vào GND, không cấp pin robot 7–12 V cho LiDAR.
Xác nhận đúng cổng D3/D4, màu dây và OUT=3,3 V trước khi đấu khi đã ngắt nguồn.

## Firmware

- Chỉ mở UART1 RX GPIO7; không mở UART phụ ở A0/GPIO1 hoặc đọc A1/GPIO2.
- GPIO6 điều khiển một đầu PWMA, 10 kHz / 11 bit, LEDC timer1/channel2.
  AIN1/STBY và AIN2 được đấu cố định; `dir_gpio=-1` không phải chân cần cắm.
- Không khởi tạo PWM GPIO14/13 của M4, không gửi lệnh START/STOP M4 qua I2C.
  Channel3 được để trống. Thư viện vẫn có thể xử lý STOP toàn bộ cổng của hub.
- M3 băng tải giữ GPIO5/4, timer0/channel0/1; bốn bánh giữ M1/M2/E1/E2.
- Giữ PID mặc định 5 Hz, target 5–6 Hz, checksum, ghép scan, nút tròn PS4,
  heartbeat, packet/startup watchdog và liên động lỗi. Boot/reconnect là STOP;
  diagnostic không chạy motor. Sau STOP phải có START mới.
- Giữ calibration `kMeasuredLidarMaxDuty=0` và bench override hiện có; chưa
  ghi nhận điện áp/dòng hay duty của bộ nguồn mới là đã đo. Trần duty bench là
  **70%** (`kBenchMaxDuty`, khoảng 3,5 V trung bình trên VM 5 V); `max_duty=0.7`.
- Lỗi LEDC là lỗi cục bộ (`pwm_fault`), không đánh dấu mất Motor Driver V2.
- PCNT phản hồi **pad GPIO6**, không đo RPM motor và không đo AIN1/AIN2.

`hello/status` phải báo `firmware=orc-lds02rr-8`,
`firmware_control_revision=3`, `rx_gpio=7`, `pwm_gpio=6`, `dir_gpio=-1`,
`motor_port=D3`, `motor_driver=TB6612FNG`, `motor_bus_required=false`.
Host `vehicle_lidar` (radar/dashboard, ROS bridge) chỉ chấp nhận đúng danh tính
v8 này với trần bench 0,7 và từ chối firmware v1–v7 (M4/A1). Khởi động lại
backend radar sau khi cập nhật. Không có dữ liệu RX phụ/I2C motor ở bản này.

## Kiểm tra

Build `s3_serial`, `s3_diagnostic`, `s3_wheel_test`, chạy unit test firmware,
và metadata; test `vehicle_lidar` và preflight cho host. Chưa nạp hoặc xác nhận khả năng quay/scan trên phần cứng.
Sau khi đấu dây: kiểm STOP lúc boot, kiểm hello/status, START thủ công và
quan sát packet/scan, sau đó STOP và xác nhận motor dừng thật.

Lịch sử M4/A1 cũ được giữ trong [tài liệu cũ](lidar-m4-a0.md).

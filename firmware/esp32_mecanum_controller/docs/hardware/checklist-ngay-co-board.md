# Ngày Đầu Có Board - ORC K2 Hardware Bringup

Tài liệu này áp dụng cho ORC K2 / OhStem Yolo Uno Control Hub dùng ESP32-S3.
Wiring constants thuộc `include/hardware_map.h`; mọi số đo xe thuộc
`include/vehicle_measurements.h`. Không điền giá trị danh nghĩa hoặc ước lượng
để mở khóa motor hay odometry.

## Phase 1: USB Serial và I2C chung

- Kết nối Control Hub với laptop bằng USB và xác nhận log từ
  `Serial.begin(115200)`.
- I2C của Yolo Uno / ORC Hub dùng **SDA = GPIO11**, **SCL = GPIO12**, tần số
  **100 kHz**.
- Trên shared I2C bus này, Motor Driver V2 dùng địa chỉ `0x54`, PS4 Receiver
  dùng `0x55`, và MPU6050 onboard có thể là `0x68` hoặc `0x69`.

### IMU onboard

MPU6050 đã tích hợp sẵn trên ORC Control Hub; không cần cắm module MPU6050 bên
ngoài và không cần tìm GPIO IMU riêng. Firmware truy cập IMU qua shared I2C
bus ở trên. Dùng `s3_diagnostic` để xác nhận thiết bị phản hồi trước khi thực
hiện calibration.

## Phase 2: Motor Driver V2 và wheel mapping

Motor chính không được điều khiển bằng ESP32 PWM/DIR GPIO. M1/M2/E1/E2 là các
logical port của Motor Driver V2 và được firmware truy cập qua I2C:

```text
ESP32-S3
    |
    | I2C GPIO11 / GPIO12
    v
Motor Driver V2 @ 0x54
    |
    +-- M1
    +-- M2
    +-- E1
    +-- E2
```

Wheel mapping đã xác nhận:

```text
M1 -> Front Left
M2 -> Front Right
E1 -> Rear Left + encoder
E2 -> Rear Right + encoder
```

E1/E2 encoder được đọc thông qua Motor Driver V2 qua I2C, không dùng PCNT GPIO
trên ESP32. Không thay đổi `kWheelDirection` theo ví dụ của board khác: cực
tính phải được xác nhận bằng `s3_wheel_test` trên chính chassis này.

## Phase 3: Encoder và calibration

Chỉ dùng `s3_diagnostic` để đọc encoder khi chưa hoàn tất quy trình an toàn;
diagnostic không điều khiển motor. Với chassis được nâng an toàn, dùng
`s3_wheel_test` cùng quy trình ARM/killswitch đã được phê duyệt để xác định
hướng quay và encoder polarity.

Chỉ cập nhật các hằng số đo trong `vehicle_measurements.h` sau bench
calibration thực tế:

- `kMeasuredWheelBaseXM`, `kMeasuredWheelBaseYM`,
  `kMeasuredEffectiveWheelRadiusM`, `kMeasuredEncoderTicksPerWheelRev`
- `kMeasuredE1EncoderPolarity`, `kMeasuredE2EncoderPolarity`
- `kMeasuredGyroZPolarity`, `kMeasuredGyroZBiasRadps`,
  `kMeasuredGyroZBiasValid`

Các sentinel `0`/`false` là intentional safety locks và phải giữ nguyên đến
khi số đo được xác minh trên xe thật.

## Phase 4: LiDAR (hoãn)

LiDAR chưa phải phần cứng đã xác nhận của firmware. Không khởi tạo UART LiDAR
hoặc thêm GPIO dự đoán vào runtime. Xem
[`lidar-future.md`](lidar-future.md) trước khi phần cứng LiDAR được xác nhận.

## Roadmap command interface (chưa triển khai)

PS4 hiện tạo Twist command trực tiếp trong firmware. Một giao diện ROS 2 sau
này có thể theo luồng sau, nhưng không phải implementation hiện tại:

```text
Nav2 /cmd_vel
    ->
ROS 2 serial bridge
    ->
USB serial
    ->
ESP32
    ->
ControlLoop
    ->
Mecanum
    ->
Motor Driver V2
```

## Build và test

```bash
cd firmware/esp32_mecanum_controller
pio test -e native
pio run -e s3_serial
pio run -e s3_diagnostic
pio run -e s3_wheel_test
```

Upload chỉ thực hiện sau khi bench review và xác nhận phần cứng.

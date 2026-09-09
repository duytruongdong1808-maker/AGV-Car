# Ngày Đầu Có Board - ORC K2 Hardware Bringup

Khi nhận ESP32-S3 control hub, làm các bước dưới đây **theo thứ tự**. Wiring
constants thuộc `hardware_map.h`; mọi số đo xe thuộc
`include/vehicle_measurements.h`. Không điền giá trị danh nghĩa hoặc giá trị
ước lượng để mở khóa motor.

## Phase 1: USB Serial + I2C

### Bước 1.1: Xác định USB Serial pins (debug)
- Sử dụng: USB cable kết nối ORC hub tới laptop
- Mục tiêu: Verify serial output từ `Serial.begin(115200)` trong setup()
- Kết quả:
  - USB tự động → COM port (Windows) hoặc /dev/ttyUSB* (Linux)
  - **Ghi chú**: ORC board thường cấu hình USB UART tự động, không cần đo
  - **Loại bỏ**: MOTOR_*_PWM_PIN (sẽ đo ở bước 2)

### Bước 1.2: I2C IMU pins (MPU-6050 hay tương tự)
- Sử dụng: Multimeter hoặc scope để tìm I2C CLK/SDA trên ORC schematic
- Thông thường: GPIO 47 (SCL), GPIO 48 (SDA) trên ESP32-S3 mặc định
- Xác nhận:
  ```bash
  # Trong Arduino IDE hoặc PlatformIO:
  # i2cdetect 0x68 (MPU-6050 default address)
  ```
- Cập nhật:
  - `IMU_I2C_SDA_PIN` (hw_map.h)
  - `IMU_I2C_SCL_PIN` (hw_map.h)
  - `IMU_I2C_ADDR` (nếu chip khác, ví dụ MPU-9250)

### LiDAR chưa được lắp

Không khởi tạo UART LiDAR và không điền GPIO dự đoán trong giai đoạn này. Khi
có thiết bị thật, làm theo `docs/hardware/lidar-future.md`.

## Phase 2: Motor PWM + Direction

### Bước 2.1: Tra cứu ORC control hub motor port mapping
- Mục tiêu: Tìm GPIO cho mỗi DC motor port (0, 1, 2, 3)
- Cách: Đọc ORC sơ đồ khối hoặc GitHub issues
- Thông thường: 2 pins per motor (PWM + direction)
  - Port 0 → GPIO ? (PWM) + GPIO ? (DIR)
  - Port 1 → GPIO ? + GPIO ?
  - Port 2 → GPIO ? + GPIO ?
  - Port 3 → GPIO ? + GPIO ?
- Cập nhật:
  - `MOTOR_0_PWM_PIN`, `MOTOR_0_DIR_PIN`
  - `MOTOR_1_PWM_PIN`, `MOTOR_1_DIR_PIN`
  - `MOTOR_2_PWM_PIN`, `MOTOR_2_DIR_PIN`
  - `MOTOR_3_PWM_PIN`, `MOTOR_3_DIR_PIN`

### Bước 2.2: Kiểm tra PWM khối (LEDC)
- Chuẩn bị: Đặt một động cơ nhỏ (hoặc LED) trên port 0 PWM + GND
- Mã test:
  ```cpp
  ledcSetup(0, 20000, 10);  // Channel 0, 20 kHz, 10-bit
  ledcAttachPin(MOTOR_0_PWM_PIN, 0);
  ledcWrite(0, 512);  // 50% duty
  ```
- Kết quả:
  - LED sáng hoặc motor quay → GPIO chính xác, channel 0 OK
  - Không gì xảy ra → kiểm tra GPIO, chip enable
- Cập nhật:
  - `LEDC_PWM_CHANNEL_0` (thường là 0, 1, 2, 3 tương ứng với motor)
  - Nếu dùng channel khác, cập nhật `LEDC_PWM_CHANNEL_1/2/3`

### Bước 2.3: Kiểm tra direction pin
- Chuẩn bị: Nối motor với hệ thống PWM + direction
- Mã:
  ```cpp
  pinMode(MOTOR_0_DIR_PIN, OUTPUT);
  digitalWrite(MOTOR_0_DIR_PIN, HIGH);  // Forward
  // ...
  digitalWrite(MOTOR_0_DIR_PIN, LOW);   // Reverse
  ```
- Kết quả: Motor đảo chiều khi toggle DIR pin
- Cập nhật: Lưu ý về cực tính (forward = HIGH hay LOW?)

## Phase 3: Encoders

### Bước 3.1: Xác nhận đúng cổng encoder
- E1 là bánh **sau-trái**, E2 là bánh **sau-phải** trên Motor Driver V2.
- Đây là encoder logical trên I2C; không tìm hoặc điền GPIO/PCNT ESP32 cho hai
  bánh này. M1/M2 là bánh trước và không có encoder.
- Chỉ dùng `s3_diagnostic`; firmware diagnostic không bao giờ điều khiển motor.

### Bước 3.2: Calibrate encoder ticks per wheel revolution
- Nạp `s3_diagnostic`, đặt chassis trên giá an toàn và gửi `RESET_ENCODERS`.
- Gửi `STATUS`, quay **một bánh bằng tay chính xác 10 vòng**, rồi gửi `STATUS`
  lần nữa. Tính `abs(delta E1 hoặc E2) / 10`; không dùng con số nominal trong
  datasheet hoặc comment.
- Đối chiếu cả E1 và E2. Nếu chênh lệch đáng kể, dừng calibration và kiểm tra
  cơ khí/encoder trước khi chọn một giá trị chung.
- Chỉ sau khi có kết quả bench mới điền
  `kMeasuredEncoderTicksPerWheelRev`.

### Bước 3.3: Xác định encoder polarity
- Dùng wheel-test có chassis được nâng và quy trình ARM/killswitch riêng để
  xác định hướng quay canonical, hoặc dùng quy trình bench đã được người phụ
  trách phê duyệt.
- Đọc dấu delta E1/E2 khi bánh quay theo canonical positive wheel velocity.
- Điền `kMeasuredE1EncoderPolarity` và `kMeasuredE2EncoderPolarity` là `+1`
  hoặc `-1`. Để `0` nếu chưa đo; odometry sẽ giữ trạng thái not-ready.

## Phase 4: Motor Electrical

### Bước 4.1: Đo điện áp motor thực tế
- Chuẩn bị: Pin LiPo 2S (8.4V) kết nối, motor nằm trên bàn (không tải)
- Mã: Set PWM duty 100%
- Đo:
  - Điện áp input (pin) → **MOTOR_VOLTAGE_MAX_V**
  - Điện áp output (cực motor) → **MOTOR_VOLTAGE_NOMINAL_V** (thường ~90% input)
- Cập nhật:
  - `MOTOR_VOLTAGE_MAX_V` (expect ~8.4V)
  - `MOTOR_VOLTAGE_NOMINAL_V` (expect ~7.5V)
  - `MOTOR_VOLTAGE_MIN_V` (expect ~7.0V)

### Bước 4.2: Xác định motor deadband
- Mục tiêu: Tìm PWM duty tối thiểu để motor quay
- Mã: Tăng dần duty từ 0% → 100%, đánh dấu khi motor bắt đầu quay
- Kết quả: Deadband thường ~15-25% cho motor DC 6V
- Cập nhật: `MOTOR_DEADBAND_DUTY`

## Phase 5: IMU Calibration

### Bước 5.1: Tĩnh IMU offset
- **Điều kiện**: Đặt robot trên bàn phẳng, không cử động
- Nạp `s3_diagnostic`, giữ robot đứng yên và gửi `GYRO_BIAS`. Lệnh lấy 100
  mẫu gyro-z, in bias đề xuất bằng rad/s và độ lệch chuẩn; nó không ghi source.
- Chỉ sau khi xác nhận trục z, đơn vị và tư thế đứng yên mới điền
  `kMeasuredGyroZBiasRadps` và đặt `kMeasuredGyroZBiasValid = true`.

### Bước 5.2: Xác định hướng gyro z
- Dùng một lần quay chassis có hướng biết trước, đối chiếu dấu gyro-z với dấu
  CCW canonical. Điền `kMeasuredGyroZPolarity` là `+1` hoặc `-1`.
- Để `0` nếu chưa xác nhận. Gyro bias hợp lệ nhưng thiếu polarity vẫn không
  làm odometry chuyển sang ready.

### Bước 5.3: Lưu calibration (chỉ sau khi review)
- `SAVE_CALIBRATION CONFIRM` chỉ chấp nhận calibration đã validate đầy đủ.
- Bản firmware hiện tại dùng interface/store testable và chưa bật backend NVS
  persistent trên ESP32; lệnh không sửa source và không được xem là đã lưu
  qua reboot cho tới khi backend NVS được nghiệm thu.

### Bước 5.4: Xác định scale factors (nếu cần)
- Thường không cần nếu dùng default MPU-6050 scale (±250°/s, ±2g)
- Chỉ cần nếu ORC đã cấu hình khác ±500°/s hay ±4g
- Cập nhật:
  - `GYRO_SCALE` (°/s per LSB)
  - `ACCEL_SCALE` (m/s² per LSB)

## Phase 6: Chassis Geometry

### Bước 6.1: Đo kích thước khung
- **Công cụ**: Thước dây hoặc thước cuộn
- **Phương pháp**:
  1. Đo từ tâm bánh trái tới tâm bánh phải → **chassis_width** (trừ bánh radius)
  2. Đo từ tâm bánh trước tới tâm bánh sau → **chassis_length**
  
- Cập nhật số đo thật vào:
  - `kMeasuredWheelBaseXM = chassis_length / 2`
  - `kMeasuredWheelBaseYM = chassis_width / 2`
- Không chép các estimate 0.25 m/0.20 m hoặc track width nominal vào file.
  - `WHEEL_BASE_X_M = CHASSIS_LENGTH / 2`
  - `WHEEL_BASE_Y_M = CHASSIS_WIDTH / 2`

### Bước 6.2: Đo kích thước footprint (tùy chọn)
- Mục tiêu: Collision envelope cho Nav2
- Bao gồm: Wheel protrusion, ngoài khung
- Cập nhật:
  - `footprint_half_length`
  - `footprint_half_width`

### Bước 6.3: Đo bán kính bánh hiệu dụng
- **Cách 1** (Manual):
  1. Quay bánh 10 vòng bằng tay
  2. Đo quãng đường xe đi → chu vi hiệu dụng
  3. Tính: bán kính = chu vi / 2π
  
- **Cách 2** (Odometry):
  1. Chạy robot tới một mốc cách 1m
  2. Kiểm tra odometry: nếu báo <1m → bán kính quá nhỏ (tăng)
  3. Lặp cho đến khi match
  
- Cập nhật: `WHEEL_RADIUS_M` (expect ~0.030 m cho bánh 60mm)

## Phase 7: PID Tuning (Dòng điều khiển)

### Bước 7.1: Thiết lập PID ban đầu
- **Phương pháp**: Ziegler-Nichols hoặc manual trial-and-error
- **Ban đầu**: Kp=0.5, Ki=0.1, Kd=0.05
- Mã test:
  ```cpp
  target_velocity = 0.5 m/s
  measured_velocity = (from encoder)
  output = pid.compute(target, measured, dt);
  motor.set_velocity(output);
  ```

### Bước 7.2: Điều chỉnh Kp (đáp ứng)
- Tăng Kp → phản ứng nhanh hơn (nhưng rung lắc)
- Giảm Kp → đáp ứng chậm (nhưng ổn định)
- Mục tiêu: Phản ứng nhanh (~200ms) mà không rung lắc

### Bước 7.3: Điều chỉnh Ki (tracking lỗi lâu dài)
- Tăng Ki → loại bỏ lỗi static tốt hơn
- Giảm Ki → tránh overshoot khi bảo hộ thay đổi
- Mục tiêu: Steady-state error < 5% mà không bão hòa

### Bước 7.4: Điều chỉnh Kd (damping)
- Tăng Kd → giảm rung lắc nhưng nhạy với nhiễu
- Giảm Kd → đơn giản hơn nhưng có thể rung
- Mục tiêu: Smooth step response (settle trong < 300ms)

- Cập nhật:
  - `PID_KP`
  - `PID_KI`
  - `PID_KD`

## Phase 8: LiDAR (hoãn)

Xe hiện chưa có LiDAR. Parser LD19/LD06 được giữ lại để nâng cấp sau, nhưng
firmware không khởi tạo UART hoặc đọc cảm biến. Xem
`docs/hardware/lidar-future.md` trước khi bổ sung phần cứng.

## Tóm tắt calibration và khóa an toàn

Drive chỉ có thể rời `calibration-locked` khi bốn số đo metric sau là số đo
thật: `kMeasuredWheelBaseXM`, `kMeasuredWheelBaseYM`, bán kính hiệu dụng và
ticks/vòng. Odometry chỉ chuyển `ready` khi thêm đủ ba polarity và gyro bias
đã xác nhận. Các sentinel bằng `0`/`false` phải được giữ nguyên cho tới khi
bench calibration hoàn thành; không dùng giá trị danh nghĩa để vượt khóa.

Runtime state được in định kỳ: `diagnostic`, `calibration-locked`, `ready`,
`driving` hoặc `fault/disconnected`. Stop reason vẫn được in riêng để phân
biệt timeout 0.5 s, mất tay cầm và thiếu calibration.

## Build + Test

```bash
# Biên dịch cho native (unit test)
cd firmware/esp32_mecanum_controller
pio test -e native

# Build cả ba image; upload chỉ thực hiện sau khi bench review
pio run -e s3_serial
pio run -e s3_diagnostic
pio run -e s3_wheel_test
```

## Ghi Chú Bảo Trì

- Mỗi phase cập nhật **ĐỀN MỘT** hằng số (hoặc nhóm liên quan)
- Commit sau mỗi phase: `git commit -m "feat(hw): measured [phase name] on real board"`
- Nếu cần điều chỉnh lại: tăng tiếp (ví dụ Kp 0.5 → 0.6), không giảm xuống dưới giá trị cuối cùng

## Liên Hệ Bảo Hành

- Nếu board bị lỗi: Kiểm tra pin 5V, GND trước
- Nếu motor không quay: Kiểm tra LRA supply (GPIO cho direction) và LEDC frequency
- Nếu encoder sai: Đối chiếu A/B phase, kiểm tra PCNT overflow (32-bit)

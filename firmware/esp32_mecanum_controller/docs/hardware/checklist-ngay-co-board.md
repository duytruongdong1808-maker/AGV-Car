# Ngày Đầu Có Board - ORC K2 Hardware Bringup

Khi nhận ESP32-S3 control hub, làm các bước dưới đây **theo thứ tự**. Mỗi bước điền vào một hằng số trong `firmware/esp32_mecanum_controller/include/hardware_map.h`.

## Phase 1: Tìm Chân GPIO (USB Serial + I2C + UART)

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

### Bước 1.3: UART LiDAR pins
- Sử dụng: UART1 (hoặc UART2 nếu UART1 dùng cho debug)
- Kết nối: LiDAR RX (trên LiDAR) → GPIO TX (trên ORC), LiDAR TX → GPIO RX
- Xác nhận: Thiết lập serial monitor @ 230400 baud, xem raw bytes từ LiDAR (0x54 0x2C header)
- Cập nhật:
  - `LIDAR_UART_NUM`
  - `LIDAR_UART_RX_PIN`
  - `LIDAR_UART_TX_PIN`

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

### Bước 3.1: Xác định encoder pins
- Mục tiêu: Tìm A, B pins (quadrature) cho motor 0 và motor 1
- Cách: Đo trực tiếp tín hiệu hoặc tra cứu sơ đồ
- Thông thường: GPIO ? (phase A), GPIO ? (phase B)
- Cập nhật:
  - `ENCODER_0_A_PIN`, `ENCODER_0_B_PIN`
  - `ENCODER_1_A_PIN`, `ENCODER_1_B_PIN`
  - `PCNT_UNIT_0` = 0 (quanh decoder unit 0)
  - `PCNT_UNIT_1` = 1 (quanh decoder unit 1)

### Bước 3.2: Calibrate encoder ticks per wheel revolution
- **Cách 1** (Tay):
  1. Cơ chế: Quay bánh 0 bằng tay **chính xác 10 vòng** (đếm)
  2. Code: Đọc PCNT counter
  3. Tính: `ENCODER_TICKS_PER_WHEEL_REV = counter / 10`
  
- **Cách 2** (Motor):
  1. Chạy motor 0 tại duty D% trong 1 giây
  2. Đọc PCNT delta ticks
  3. Tính: `ENCODER_TICKS_PER_WHEEL_REV ≈ ticks * vận_tốc_ref / (distance_traveled / radius)`
  
- Cập nhật: `ENCODER_TICKS_PER_WHEEL_REV` (ticks/rev bao gồm gearbox)

### Bước 3.3: Xác định encoder polarity
- Mục tiêu: Nếu motor quay tới, encoder ticks có tăng hay giảm?
- Mã:
  ```cpp
  int32_t ticks_before = PCNT counter;
  delay(1000);  // Motor chạy tối đa 1 giây
  int32_t ticks_after = PCNT counter;
  if (ticks_after > ticks_before) motor_forward = true;
  ```
- Cập nhật: Nếu lùi thì có thể thêm `-1` multiplier khi tính velocity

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
- Mã:
  ```cpp
  for (int i = 0; i < 100; i++) {
      ImuData d = imu.read();
      gyro_sum[x,y,z] += d.gyro_[x,y,z];
      accel_sum[x,y,z] += d.accel_[x,y,z];
  }
  gyro_bias = gyro_sum / 100;
  accel_bias = (accel_sum / 100) - [0, 0, 9.81];  // Loại bỏ gravity
  ```
- Cập nhật:
  - `GYRO_BIAS_X/Y/Z_DPS`
  - `ACCEL_BIAS_X/Y/Z_MS2`

### Bước 5.2: Xác định scale factors (nếu cần)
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
  
- Cập nhật:
  - `CHASSIS_LENGTH_M` (expect ~0.25 m)
  - `CHASSIS_WIDTH_M` (expect ~0.20 m)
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

## Phase 8: LiDAR (Tùy chọn, nếu có)

### Bước 8.1: Kết nối LD19 hoặc LD06
- **Kết nối**: UART TTL 230400 8N1
- **Cấp nguồn**: Thường 5V (check datasheet)
- Xác nhận:
  ```bash
  screen /dev/ttyUSB1 230400
  # Nên thấy dòng binary: 0x54 0x2C ...
  ```

### Bước 8.2: Kiểm tra parser
- Mã test:
  ```cpp
  for (int b : raw_frame_bytes) {
      if (lidar_parser.feed_byte(b, out_scan)) {
          printf("Frame OK: %d points\n", out_scan.num_points);
      }
  }
  ```

## Tóm tắt Thay đổi

Sau khi hoàn thành tất cả 8 phase:
1. `git diff firmware/esp32_mecanum_controller/include/hardware_map.h` → không còn sentinel
2. `git diff config/robot/robot_params_real.yaml` → không còn 0.0
3. Tất cả hằng số phải > 0 (hoặc lựa chọn trong phạm vi hợp lệ)

## Build + Test

```bash
# Biên dịch cho native (unit test)
wsl.exe -d Ubuntu-24.04 -- bash -lc 'cd /mnt/d/mecanum-autonomous-robot && \
  source ~/.venv-pio/bin/activate && \
  cd firmware/esp32_mecanum_controller && \
  pio test -e native'

# Biên dịch cho ESP32-S3 (nếu board ready)
wsl.exe -d Ubuntu-24.04 -- bash -lc 'cd /mnt/d/mecanum-autonomous-robot && \
  source ~/.venv-pio/bin/activate && \
  cd firmware/esp32_mecanum_controller && \
  pio run -e s3_serial && \
  pio run -e s3_serial -t upload'
```

## Ghi Chú Bảo Trì

- Mỗi phase cập nhật **ĐỀN MỘT** hằng số (hoặc nhóm liên quan)
- Commit sau mỗi phase: `git commit -m "feat(hw): measured [phase name] on real board"`
- Nếu cần điều chỉnh lại: tăng tiếp (ví dụ Kp 0.5 → 0.6), không giảm xuống dưới giá trị cuối cùng

## Liên Hệ Bảo Hành

- Nếu board bị lỗi: Kiểm tra pin 5V, GND trước
- Nếu motor không quay: Kiểm tra LRA supply (GPIO cho direction) và LEDC frequency
- Nếu encoder sai: Đối chiếu A/B phase, kiểm tra PCNT overflow (32-bit)

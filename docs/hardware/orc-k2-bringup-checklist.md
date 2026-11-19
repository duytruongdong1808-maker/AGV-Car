# Ngày Đầu Có Board - ORC K2 Hardware Bring-up

Đây là tài liệu hardware canonical cho ORC K2 / OhStem Yolo Uno Control Hub.
M1/M2/E1/E2 là logical port của Motor Driver V2, không phải ESP32 PWM, DIR,
PCNT hay encoder GPIO. Không thay đổi sentinel để chạy thử.

## Wiring đã xác nhận

```text
ESP32-S3 -- I2C GPIO11 (SDA), GPIO12 (SCL), 100 kHz --> Motor Driver V2 @ 0x54
                                                          |- M1: front-left
                                                          |- M2: front-right
                                                          |- E1: rear-left + encoder
                                                          `- E2: rear-right + encoder
```

- PS4 receiver dùng cùng bus, địa chỉ `0x55`.
- MPU6050 onboard dùng cùng bus, địa chỉ `0x68` hoặc `0x69`.
- Không probe M1/M2/E1/E2 như PWM GPIO. E1/E2 encoder được đọc qua Motor
  Driver V2 trên I2C.
- LDS02RR dùng UART1 RX GPIO9, PWM GPIO8 qua TB6612 ngoài trên Grove D5/D6
  (`firmware/esp32_mecanum_controller/include/hardware_map.h`). Dùng nguồn ngoài
  ổn áp 5 V cho LiDAR/TB6612, tuyệt đối không dùng rail pin; mục tiêu mặc định
  5 Hz, phạm vi 5–6 Hz theo
  `firmware/esp32_mecanum_controller/docs/hardware/lidar-specification.md`.
  Xem [mapping và bài thử LiDAR](../../firmware/esp32_mecanum_controller/docs/hardware/lidar-specification.md).
- Trước LiDAR START đầu tiên, xác định tải trên M4, kiểm tra định mức và che chắn.
  M4 GPIO14 IN1 HIGH / GPIO13 IN2 LOW (full on) khi LiDAR chạy, độc lập trần PWM
  LiDAR; cả hai LOW khi boot và LiDAR emergency stop
  (`firmware/esp32_mecanum_controller/src/drivers/local_motor_pwm.h`,
  `firmware/esp32_mecanum_controller/src/lidar_io/lidar_runtime.cpp`).

## Quy trình an toàn

1. Upload `s3_diagnostic`, xác nhận I2C device và đọc encoder. Image này không
   điều khiển motor.
2. Nâng chassis, dùng `s3_wheel_test`, nhập `ARM` rồi chỉ một port `1`–`4` để
   xác nhận chiều quay và encoder polarity. Bất kỳ input nào là kill switch.
3. Đo 10 vòng lăn thực tế để lấy bán kính hiệu dụng; đo hai nửa wheelbase.
   Giữ ba giá trị drive geometry ở `0.0` đến khi kết quả được review và cập nhật.
4. Chỉ sau bench review mới đo encoder scale, polarity E1/E2 và gyro bias.

## Nơi ghi calibration

Geometry thực chỉ ghi trong
[`config/robot/robot_params_real.yaml`](../../config/robot/robot_params_real.yaml):

- `wheel_radius`, `wheel_base_x`, `wheel_base_y`

PlatformIO generate
`firmware/esp32_mecanum_controller/include/robot_config.h` từ YAML trong mọi
build. Giá trị `0.0` là safety sentinel; YAML geometry chưa đo sẽ khóa motor.
Ảnh `s3_serial` không cho phép drive cho đến khi cả ba geometry này đã đo và
được ghi lại; `s3_wheel_test` vẫn dùng được riêng để map port khi nâng chassis.

Các calibration đặc thù firmware còn lại ghi trong
[`vehicle_measurements.h`](../../firmware/esp32_mecanum_controller/include/vehicle_measurements.h):

- `kMeasuredEncoderTicksPerWheelRev`
- `kMeasuredE1EncoderPolarity`, `kMeasuredE2EncoderPolarity`
- `kMeasuredGyroZPolarity`, `kMeasuredGyroZBiasRadps`,
  `kMeasuredGyroZBiasValid`

`hardware_map_is_valid()` chỉ mở drive khi wiring hợp lệ, YAML geometry đã đo
và encoder scale hợp lệ. Giá trị nominal hoặc estimated không được mở khóa
motor.

## Build và test

```bash
cd firmware/esp32_mecanum_controller
pio test -e native
pio run -e s3_diagnostic
pio run -e s3_wheel_test
pio run -e s3_serial
```

Chỉ upload sau khi đã review bench. `s3_diagnostic` luôn stop motor;
`s3_wheel_test` yêu cầu chassis được nâng và killswitch sẵn sàng.

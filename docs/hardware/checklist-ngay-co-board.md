# Hardware Bring-Up Checklist (Ngày Có Board)

When you have the ORC Control Hub (ESP32-S3) in hand, follow this checklist in order.
Each item fills a corresponding constant in `firmware/esp32_mecanum_controller/include/hardware_map.h`.

## Phase 1: Identify GPIO Pins

**Scope**: Mecanum wheel motors (4 DC) and encoders (2 motor units)

### Motor 0 (Front-Left)
- [ ] Connect power (6V GND) to one motor port on ORC hub
- [ ] Use multimeter (DC mode) to probe PWM pin while sweeping pio upload
  - Measure voltage ripple at ~20 kHz
  - Record GPIO number → `MOTOR_0_PWM_PIN`
- [ ] Find direction control pin (should toggle between 0V and 3.3V in code)
  - Record GPIO → `MOTOR_0_DIR_PIN`

### Motor 1 (Front-Right)
- [ ] Repeat Motor 0 procedure
  - Record → `MOTOR_1_PWM_PIN`, `MOTOR_1_DIR_PIN`

### Motor 2 (Rear-Left)
- [ ] Repeat Motor 0 procedure (no encoder feedback for this motor)
  - Record → `MOTOR_2_PWM_PIN`, `MOTOR_2_DIR_PIN`

### Motor 3 (Rear-Right)
- [ ] Repeat Motor 0 procedure
  - Record → `MOTOR_3_PWM_PIN`, `MOTOR_3_DIR_PIN`

### Encoders (Only motors 0 and 1)

Motor 0 encoder (quadrature A, B):
- [ ] Connect encoder outputs to GPIO pins
- [ ] Spin motor slowly by hand while logging GPIO state
  - Identify which GPIO toggles fastest (A channel)
  - Record → `ENCODER_0_A_PIN`
  - Identify B channel (90° phase lag expected)
  - Record → `ENCODER_0_B_PIN`

Motor 1 encoder:
- [ ] Repeat above
  - Record → `ENCODER_1_A_PIN`, `ENCODER_1_B_PIN`

## Phase 2: Measure Drivetrain Geometry

**Scope**: Chassis and wheel dimensions

### Wheel Radius (Effective)
- [ ] Place one wheel on a flat surface
- [ ] Mark a point on wheel rim with tape or marker
- [ ] Rotate wheel exactly **10 full revolutions** by hand (watch mark return to same spot)
- [ ] Measure distance wheel moved on ground (use meter stick)
- [ ] Divide by 10 → circumference
- [ ] Divide by 2π → **effective wheel radius**
- [ ] Record (meters) → `WHEEL_RADIUS_M` in hardware_map.h
- [ ] Also update `config/robot/robot_params_real.yaml` → `wheel_radius`

### Chassis Geometry
- [ ] Measure **front axle center-to-center** distance (motor 0 to motor 1)
  - Record (meters) → `CHASSIS_WIDTH_M`
  - Then `WHEEL_BASE_Y_M = CHASSIS_WIDTH_M / 2`
- [ ] Measure **rear axle center-to-center** distance (motor 2 to motor 3)
  - Should match front measurement for mecanum to work properly
- [ ] Measure **front-to-rear** distance (motor 0/1 axle line to motor 2/3 axle line)
  - Record (meters) → `CHASSIS_LENGTH_M`
  - Then `WHEEL_BASE_X_M = CHASSIS_LENGTH_M / 2`

## Phase 3: Encoder Calibration

**Scope**: Encoder tick count per wheel revolution (includes gearbox)

**Setup**:
```
- Leave all motors wired, encoder only
- Connect USB serial to ESP32-S3
- Compile and upload: pio run -e s3_serial -t upload
- Open serial monitor (115200 baud)
```

### For Motor 0
- [ ] Spin wheel **exactly 10 revolutions** by hand (slow and steady)
- [ ] Watch serial output for PCNT (pulse counter) tick accumulation
  - Should see steady increment in multiples of ~11 (typical for 11 PPR * gear ratio)
  - Note the total count: let's call it `N`
- [ ] Calculate: `ENCODER_TICKS_PER_WHEEL_REV = N / 10`
- [ ] Record in hardware_map.h
  - *Note: This is used by both motor 0 and motor 1 (assumed same)*

## Phase 4: Motor Control

**Scope**: PWM duty cycle saturation and deadband

### Motor Deadband
- [ ] With motor stopped, slowly increase PWM duty from 0%
  - At what duty does wheel start to turn? (overcomes friction + cogging)
  - Typical: 15-25% for 6V DC motor
- [ ] Record percentage / 100 → `MOTOR_DEADBAND_DUTY`
- [ ] Note this in comments (expected ~0.15-0.25)

### Motor Voltage Characterization (optional but recommended)
- [ ] Connect LiPo battery (2S, ~8.4V nominal) to ORC hub
- [ ] Measure bus voltage at motor connectors (should be ~8.0-8.4V under no load)
- [ ] Record → `MOTOR_VOLTAGE_MAX_V`
- [ ] Load motor to rated current (stall, or near max speed against resistance)
- [ ] Measure voltage drop under load
- [ ] Record → `MOTOR_VOLTAGE_MIN_V`
- [ ] Record nominal (halfway) → `MOTOR_VOLTAGE_NOMINAL_V`

## Phase 5: IMU Calibration (if used)

**Scope**: I2C address, scale factors, bias offsets

### I2C Detection
- [ ] Connect IMU module (MPU-6050 or variant) to ORC I2C (SDA=GPIO48, SCL=GPIO47)
- [ ] Run ESP32 i2cdetect tool (or simple scan firmware)
  - Should see a device at address 0x68 (default) or 0x69 (alternate)
- [ ] Record → `IMU_I2C_ADDR`

### Gyro/Accel Bias (Stationary, level surface)
- [ ] Power on and let sit still for 30 seconds (temperature stable)
- [ ] Capture 100 consecutive IMU samples (raw LSBs)
- [ ] Compute mean: this is the **bias**
  - Gyro: expected ±2°/s drift
  - Accel: expected ±0.5 m/s² offset (accounting for gravity)
- [ ] Record values → `GYRO_BIAS_*`, `ACCEL_BIAS_*`
  - Convert from LSBs using scale factors below

### Scale Factors (from MPU datasheet or empirical)
- [ ] Check OhStem firmware or MPU initialization code for chosen ranges
  - Typical: gyro ±250°/s, accel ±2g (default)
  - **Compute**: 250 / 32768 = 0.00763 °/s per LSB (gyro)
  - **Compute**: 9.81 / 16384 = 0.000599 m/s² per LSB (accel)
- [ ] Record → `GYRO_SCALE`, `ACCEL_SCALE`

## Phase 6: PID Tuning (Velocity Loop)

**Scope**: Motor speed controller gains

### Manual Step Response (Ziegler-Nichols)
- [ ] Set initial Kp=0.5, Ki=0.0, Kd=0.0
- [ ] Issue command: +1.0 m/s forward (one encoder-equipped motor)
- [ ] Observe step response:
  - Does motor accelerate to setpoint smoothly?
  - Any overshoot?
  - Any ringing?
- [ ] Tune iteratively:
  - **Too slow**: increase Kp
  - **Overshoot**: add Kd
  - **Steady-state error**: add Ki
- [ ] Record final values → `PID_KP`, `PID_KI`, `PID_KD`

**Note**: PID tuning is iterative and may span multiple sessions.
Record measurements and date in git commits for traceability.

## Phase 7: LiDAR (if added later)

**Scope**: UART pins and baud rate verification

### UART Configuration
- [ ] Connect LD19/LD06 module to ORC UART2 (RX, TX, GND)
  - Measure: which GPIO is RX? → `LIDAR_UART_RX_PIN`
  - Which is TX? → `LIDAR_UART_TX_PIN`
- [ ] Verify baud rate (should be 230400)
  - Capture serial trace: should see 0x54 0x2C frames at ~5-10 Hz
- [ ] Record → `LIDAR_UART_RX_PIN`, `LIDAR_UART_TX_PIN`

## Summary: Update hardware_map.h

After completing all phases, **all sentinel values should be replaced**:
- GPIO pins (not 255)
- Encoder ticks (not 0.0f)
- Wheel radius (not 0.0f)
- Chassis geometry (not 0.0f)
- PID gains (not 0.0f)

**Validation**: Run the firmware; it will check `hardware_map_is_valid()` at startup.
If any sentinel remains, motors are locked until you fill it.

## Commit & Test

After Phase 6:
```bash
cd firmware/esp32_mecanum_controller
# Update hardware_map.h with all measurements
# Compile and test on hardware:
pio run -e s3_serial -t upload
# Monitor output to verify kinematics, encoder reading, odometry
```

Expected signs of success:
- /cmd_vel commands cause wheels to move in correct direction
- Odometry X position increases with forward motion
- Yaw (theta) increases with counter-clockwise rotation
- Failsafe stops motors if no command received for 0.5 seconds

# ESP32 mecanum controller

PlatformIO firmware for the physical ORC K2 control hub based on the OhStem
Yolo Uno ESP32-S3. This firmware is intentionally kept separate from the ROS 2
simulation stack.

## Responsibilities

The firmware currently owns:

- physical PS4 teleoperation;
- OhStem Motor Driver V2 control over I2C;
- encoder and IMU acquisition;
- mecanum kinematics and local odometry support;
- serial diagnostics and telemetry;
- optional read-only Wi-Fi status.

Wi-Fi is **telemetry only**. It does not accept motion commands. A ROS-to-ESP32
hardware bridge is not implemented yet, so the physical drivetrain is not
currently driven by ROS 2 `/cmd_vel`.

## Hardware profile

The active board profile is defined by `boards/yolo_uno.json` and the main
hardware mapping is in `include/hardware_map.h`.

Important defaults include:

- I2C SDA: GPIO 11
- I2C SCL: GPIO 12
- Motor Driver V2 address: `0x54`
- PS4 receiver address: `0x55`
- MPU6050 address: `0x68` or `0x69`
- control loop: 50 Hz

Wheel ports and direction signs must be verified on the real chassis before
normal driving.

## Build environments

| Environment | Purpose |
| --- | --- |
| `native` | Host-side unit tests |
| `s3_serial` | Normal PS4 teleoperation firmware |
| `s3_diagnostic` | Read-only hardware discovery and diagnostics |
| `s3_wheel_test` | One-wheel-at-a-time mapping test |

From this directory:

```bash
pio test -e native
pio run -e s3_serial
pio run -e s3_diagnostic
pio run -e s3_wheel_test
```

Upload and monitor the normal image with:

```bash
pio run -e s3_serial -t upload
pio device monitor
```

The serial monitor runs at 115200 baud.

## Calibration and safety

Real-vehicle geometry is generated from
`../../../config/robot/robot_params_real.yaml`. Firmware-specific calibration
records are kept in `include/vehicle_measurements.h`.

Do not treat nominal simulation geometry as measured real hardware data.
Calibration gates are deliberately used to prevent incomplete measurements from
silently becoming valid odometry or motion configuration.

For physical bring-up, follow:

- `../../../docs/hardware/orc-k2-bringup-checklist.md`
- `docs/hardware/orc-platformio-profile.md`

The wheel mapping image is deliberately conservative: lift the chassis, type
`ARM`, then select one port (`1` to `4`). Each command produces only a
short low-speed pulse and disarms afterwards.

## Wi-Fi telemetry

To enable optional Wi-Fi status:

```bash
cp include/wifi_secrets.example.h include/wifi_secrets.h
```

Fill in the 2.4 GHz network credentials in the ignored
`include/wifi_secrets.h`.

The firmware exposes read-only health/status data. Motion control remains local
to the physical controller.

## Key source files

```text
include/hardware_map.h          I2C addresses, wheel ports and safety limits
include/vehicle_measurements.h  measured encoder/IMU calibration
include/telemetry.h             telemetry snapshot contract
include/wifi_telemetry.h        read-only Wi-Fi service
src/main.cpp                    normal firmware entry point
src/wheel_test.cpp              guarded wheel-port mapping utility
platformio.ini                  build environments
```

For repository-wide ROS 2 build, simulation and acceptance instructions, see
the root `README.md`.

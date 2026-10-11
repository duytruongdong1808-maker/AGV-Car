# ESP32 mecanum controller

PlatformIO firmware for the physical ORC K2 control hub based on the OhStem
Yolo Uno ESP32-S3. This firmware is intentionally kept separate from the ROS 2
simulation stack.

## Responsibilities

The firmware currently owns:

- physical PS4 teleoperation;
- independent PS4 L2/R2 trigger control of the M3 conveyor;
- OhStem Motor Driver V2 control over I2C;
- encoder and IMU acquisition;
- mecanum kinematics and local odometry support;
- serial diagnostics and telemetry;
- optional Wi-Fi status and mode-gated, low-speed gesture control.

## Hub status LED

The Yolo Uno's onboard RGB NeoPixel uses GPIO45; GPIO48 is the separate D13
LED. The firmware updates the RGB LED only when its status color changes.

| Color | Status |
| --- | --- |
| Green | Ready |
| Cyan | Driving |
| Purple | Camera control mode |
| Yellow | Calibration locked, no controller, or degraded IMU/odometry |
| Red | Motor driver fault, expired heartbeat, or unavailable loop watchdog |
| Blue | Read-only diagnostic mode |

The Wi-Fi service exposes read-only status plus low-speed hand gesture commands
for the dashboard demo. PS4 is the default mode and remains the higher-priority
local controller. The service does not bridge ROS 2 `/cmd_vel` to the physical
drivetrain.

## Hardware profile

The active board profile is defined by `boards/yolo_uno.json` and the main
hardware mapping is in `include/hardware_map.h`.

Important defaults include:

- I2C SDA: GPIO 11
- I2C SCL: GPIO 12
- Motor Driver V2 address: `0x54`
- PS4 receiver address: `0x55`
- MPU6050 address: `0x68` or `0x69`
- M3 PWM inputs: GPIO5 (D2) and GPIO4 (A3)
- M4 PWM inputs: GPIO8 (A7) and GPIO7 (A6), initialized at zero speed
- control loop: 50 Hz

Wheel ports and direction signs must be verified on the real chassis before
normal driving.

The conveyor uses Motor Driver V2 M3 (`0x04`), local ESP32 PWM, and PS4 L2/R2 triggers with a
12% deadzone. L2 reverses; R2 feeds forward; pressing both stops the belt.
The vendored driver requires all four M3/M4 PWM pins in its constructor;
an I2C acknowledgement alone does not confirm that M3 receives PWM.
Verify its polarity on the bench and follow
`docs/hardware/orc-platformio-profile.md` before operating the conveyor.

Drive mapping uses the left stick for translation: leftY maps to forward or
reverse `vx`, and leftX maps to `vy = -leftX` (left strafe is positive).
Translation axes have independent 12% deadzones and their combined vector is
capped at 0.35 m/s, including diagonals. RightX maps to `wz = -rightX` with a
1.20 rad/s limit; translation and yaw can be commanded together. RightY has
no actuation mapping.

The physical chassis mixer uses logical wheel signs `(+,-,-,+)` for left
strafe, relative to the verified forward direction of each wheel. Forward
remains `(+,+,+,+)` and left yaw remains `(-,+,-,+)`. This corrects mirrored
horizontal and diagonal travel without changing the PS4 axis conventions;
encoder odometry uses the matching lateral sign.

## Source layout

The PlatformIO project keeps ownership boundaries explicit:

| Path | Contents and ownership |
| --- | --- |
| `src/` | Firmware entry points and hardware/runtime integration. |
| `include/` | Project-wide public headers, board mappings, and generated configuration. |
| `lib/<module>/` | Project-owned reusable headers grouped by module (`mecanum`, `odometry`, `control_loop`, etc.). |
| `test/` | Host-side GoogleTest cases for project-owned modules. |
| `lib/OhStemRobotics/` | Vendored OhStemRobotics implementation; do not edit during normal firmware work. |
| `variants/` and `boards/` | Board definition and Arduino pin variant. |
| `scripts/build/` | Build-time generation helpers. |
| `.pio/` | PlatformIO build/dependency output; generated and not source. |

Project-owned module headers use qualified include paths such as
`mecanum/mecanum.h` to make the owning module clear. The vendored library keeps
its upstream-style includes.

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

Boot output includes the ESP reset reason and loop task watchdog registration.
The firmware requires the existing 5-second ESP32 task watchdog with panic
enabled; if loop-task registration or feeding fails, motor commands stay
disabled. In the `s3_diagnostic` image, `WDT_STALL` blocks the loop task for
6 seconds so the expected task-watchdog reset and next boot's reset reason can
be checked with the chassis wheels lifted.

## Runtime CPU and RAM telemetry

The `s3_serial` image adds a `CPU` and two `RAM` lines to the one-second
Serial Monitor status report. CPU percentages estimate busy time per ESP32-S3
core from microsecond idle-time samples; they are not per-task profiles.
Internal RAM usage combines linked `.data`/`.bss` with the
byte-addressable internal heap. PSRAM usage reports the PSRAM heap; the current
firmware has no statically placed PSRAM data.

Each memory percentage uses the application-managed static data/BSS plus heap
as its capacity. System-reserved and instruction-only memory are excluded.
`GET /status` includes the same readings under `resources`; the dashboard shows
them on Diagnostics when connected directly to ESP32 telemetry.

## Calibration and safety

Real-vehicle geometry is generated from
`../../../config/robot/robot_params_real.yaml`. Firmware-specific calibration
records are kept in `include/vehicle_measurements.h`.

`include/robot_config.h` is generated output, not a hand-edited source file.
The YAML under `config/robot/` is the source of truth; change that file and
let the PlatformIO pre-build generator refresh the header. Measured drivetrain
and sensor values remain separate in `include/vehicle_measurements.h` and must
only be updated from real calibration results.

The real profile uses the restored user-confirmed values: `wheel_radius = 0.030`,
`wheel_base_x = 0.085`, and `wheel_base_y = 0.120` metres. The normal `s3_serial`
image remains motor-locked if any of these values is reset to `0.0`. The separately gated
`s3_wheel_test` image is still available for lifted-chassis port mapping.

Do not treat nominal simulation geometry as measured real hardware data.
Calibration gates are deliberately used to prevent incomplete measurements from
silently becoming valid odometry or motion configuration.

For physical bring-up, follow:

- `../../../docs/hardware/orc-k2-bringup-checklist.md`
- `docs/hardware/orc-platformio-profile.md`

The wheel mapping image is deliberately conservative: lift the chassis, type
`ARM`, then select one port (`1` to `4`). Each command produces only a
short low-speed pulse and disarms afterwards.

## Wi-Fi status and gesture drive

To enable optional Wi-Fi status:

```bash
cp include/wifi_secrets.example.h include/wifi_secrets.h
```

Fill in the SSID in the ignored `include/wifi_secrets.h`. The Wi-Fi password
may be empty for temporary bench testing. Generate a private token with
`openssl rand -hex 32` and set it as `ORC_GESTURE_API_TOKEN` in that ignored
header. Gesture mode, arm, and command routes stay disabled if the token is
missing or shorter than 32 characters. `/gesture/stop` remains unauthenticated.
Set the same token as `ROBOT_GESTURE_API_TOKEN` in `dashboard/.env.local`; the
Vite server proxy adds it to upstream requests, so it is not compiled into the
browser bundle. Use secured or isolated Wi-Fi because the bearer token travels
over plain HTTP; keep the robot stationary or lift its wheels during testing.

The serial console reports the Wi-Fi state and IP every 10 seconds. Set
`VITE_ROBOT_BASE_URL` in `dashboard/.env.local` to the printed IP if
`orc-k2.local` does not resolve on the PC, then restart the dashboard.

The local Vite dashboard's Manual Control camera view can send authenticated
finger counts to the physical ESP32:

| Request | Body | Effect |
| --- | --- | --- |
| `POST /gesture/mode` | `ps4` or `camera` as `text/plain` | PS4 is default. Camera mode is accepted only when calibration, motor I/O, heartbeat, loop watchdog, and PS4 interlocks are clear. Selecting PS4 immediately disarms gesture drive. |
| `POST /gesture/arm` | empty | Arms at zero speed while Camera mode is selected and all firmware interlocks are clear. |
| `POST /gesture/cmd` | `0`–`9` as `text/plain` | Accepted only while Camera mode is armed. `1` moves forward, `2` moves backward, every other count stops. |
| `POST /gesture/stop` | empty | Immediately stops and disarms while leaving the selected mode unchanged. |

The firmware chooses the speed and caps it at half the configured PS4 linear
speed (0.175 m/s with the current 0.35 m/s setting); clients cannot send a
speed value. Commands must refresh the 500 ms lease. A camera, browser, model,
or Wi-Fi failure therefore stops the gesture source when its lease expires.
Any live PS4 connection has priority and disarms gesture control. The existing
`GET /status` and `/healthz` routes remain available; `/status` reports the
armed gesture state, selected mode, and active command source.
HTTP parsing runs on a separate FreeRTOS task; validated gesture events enter a
bounded queue and the 50 Hz motor loop rechecks calibration, driver I/O,
heartbeat, loop watchdog, PS4 priority, and event age before applying them.
Queue overflow requests a stop. If HTTP task creation fails, the firmware
retries once per second; gesture availability is reported only after the task
and event queue are ready.

## Key source files

```text
include/hardware_map.h          I2C addresses, wheel ports and safety limits
include/vehicle_measurements.h  measured encoder/IMU calibration
include/robot_config.h          generated geometry (do not edit by hand)
include/telemetry.h             telemetry snapshot contract
include/resource_monitor.h      CPU and RAM sampling interface
include/wifi_telemetry.h        Wi-Fi status and mode-gated gesture service
src/main.cpp                    normal firmware entry point
src/resource_monitor.cpp        per-core CPU and heap resource sampling
src/wheel_test.cpp              guarded wheel-port mapping utility
lib/<module>/                    reusable project-owned modules
test/                            host-side unit tests
platformio.ini                  build environments
```

For repository-wide ROS 2 build, simulation and acceptance instructions, see
the root `README.md`.

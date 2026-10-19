# ESP32 mecanum controller

LDS02RR uses **M4/A0–A1**: UART RX GPIO2 (A1 in the Grove port),
with M4 GPIO14/13. The shared
7.4 V motor rail is unverified (`kMeasuredLidarMaxDuty=0`). The explicitly
requested `kLidarMotorBenchOverride=true` permits manual START using PID at
5 Hz under a 100% duty ceiling (`orc-lds02rr-7`, `motor_control=pid`); the
measured electrical limit remains unverified. Boot/reconnect remain STOP.
The recommended operating range is 5–6 Hz, with a 5 Hz default. Firmware and
host accept targets in that range for calibrated and uncalibrated bench PID
profiles; accepting a bench target does not validate the motor power source.
At 115200 baud, 8N1 can carry at most about 5.82 Hz of complete 90-packet
scans, so a 6 Hz target may produce partial scans and does not guarantee 360
points. Three fresh measurement packets above the 6.5 Hz software guard,
spanning 300 ms, stop the run. Without new packets, status checks do not advance
that dwell; the existing 1.5 s packet watchdog still applies.
Firmware v7 keeps the observed
UART RX pin, M4 mapping, PS4 toggle, and motor-bus stop protections. Status adds
raw packet flag, zero-distance, index-sequence, and zero-speed counters. A
CRC-valid zero-speed packet increments `zero_speed_packets`, but cannot advance
the accepted index, change PID feedback, refresh the packet watchdog, or
contribute points. Invalid-index packets, duplicates, and backwards indices
have the same measurement restrictions. Only an accepted first/forward/wrap
packet with positive speed can supply one PID sample. Without new samples, PID
holds the bounded startup duty until an existing watchdog stops the run. CRC
and distance validity checks remain strict. A recovered deadline miss permits
a new explicit START; the historical miss counter does not lock LiDAR forever.
Each current overrun still stops outputs.
Earlier v6 fixed-full testing observed motor rotation and real scan frames, but
complete scan capture was not verified. A later 10-second fixed-full trial
received 19 partial frames, at most 22 valid points, and no complete 90-packet
frame. The historical v7 target-7 Hz request has been superseded by the current
5 Hz default and 5–6 Hz target range. Stable full scan capture and the updated
firmware behavior have not been verified on hardware.
See [wiring and bench checks](docs/hardware/lidar-m4-a0.md).
The old DHT20/light sensor power-benchmark targets have been retired.
The imported radar and ROS/RViz instructions are in
[`vehicle_lidar`](../../ros2_ws/src/vehicle_lidar/README.md).

PlatformIO firmware for the physical ORC K2 control hub based on the OhStem
Yolo Uno ESP32-S3. This firmware is intentionally kept separate from the ROS 2
simulation stack.

## Responsibilities

The firmware currently owns:

- physical PS4 teleoperation;
- independent PS4 L2/R2 trigger control of the M3 conveyor;
- PS4 Circle toggle for the M4 LiDAR, independent of USB/dashboard;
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
- M4 PWM inputs: GPIO14 (A7) and GPIO13 (A6), initialized at zero speed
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

Boot output includes the ESP reset reason and control task watchdog registration.
The firmware requires the existing 5-second ESP32 task watchdog with panic
enabled; the `orc_control` task registers and feeds it. Registration or feed
failure locks both drive and conveyor outputs. In the `s3_diagnostic` image,
`WDT_STALL` blocks the control task for 6 seconds so the expected reset and
next boot's reset reason can be checked with the chassis wheels lifted.

## Task ownership and timing

Application tasks and the statically allocated eight-event gesture queue are
created in `src/main.cpp`. Failed task creation is retried once per second.

| Task | Core | Priority | Stack | Ownership |
| --- | --- | --- | --- | --- |
| `orc_control` | 1 | 3 | 8192 bytes | 50 Hz control, all I2C, motor/conveyor writes, odometry and diagnostic actions |
| `orc_usb_io` | 0 | 2 | 8192 bytes | USB RX/TX, resource sampling, normal Serial telemetry and status LED |
| `orc_wifi_http` | 0 | 1 | 8192 bytes | Wi-Fi lifecycle and HTTP; complete log lines are queued to the USB owner |
| Arduino `loopTask` | framework default | framework default | framework default | Startup retries only; no hardware I/O |

The control task uses `vTaskDelayUntil()` with a 20 ms period. Missed periods
are skipped instead of replayed. `FirmwareRuntime::step()` samples hardware
and calls the Arduino-independent `RuntimeController`; the runtime no longer
owns a second scheduler. Current time is checked after sampling and again
before actuation. A late wake or cycle taking 20 ms or longer requests a stop
and reports `control-deadline-missed`. The next healthy cycle can resume PS4;
gesture remains disarmed and requires a new arm request. `finish_cycle()` also
checks for overruns during motor writes before the task goes to sleep.

Each I2C transaction has a 5 ms timeout. This accommodates the 30-byte PS4
packet (about 2.8 ms at 100 kHz); it does not guarantee a complete cycle under
20 ms when multiple transactions fail. IMU initialization advances at most
one register action per cycle and waits 200 ms using timestamps, without
calling the vendor's blocking `begin()`. Failed initialization backs off for
one second. Battery voltage is sampled once per second in hardware polling;
creating a telemetry snapshot performs no bus reads.

The control cycle is split into named steps for health, odometry, gesture
processing, command selection, actuator updates and snapshot publication.
`ControlCycleInput` carries current samples and timing; `ControlCycleEnd`
reconciles adapter faults and overruns. Full-stop handling belongs to the
controller. Wheel/conveyor modules report their own stop attempts, so the
controller does not repeat them during completion or watchdog failure in the
same cycle. Failed stops can be retried on the next control cycle; low-level
hardware discovery and diagnostic actions retain their own immediate stops.

HTTP sends validated events through the queue and never accesses motor state
or `GestureLease` directly. Each control cycle processes at most eight events
using current hardware interlocks. Stop/PS4 mode requests use atomic flags to
bypass the queue; queue overflow forces PS4 mode, disarms gesture and discards
up to eight pending events. A gesture stop preserves Camera mode. Events keep
their original receive timestamp, so queue delays cannot extend the lease.

`GestureCommandQueue` owns the FIFO and atomic stop flags; `TelemetryMailbox`
owns snapshot synchronization and aging. Their FreeRTOS adapters are in
`include/task_channels.h`, and main supplies the queue storage before task
creation. HTTP depends only on a command sink and a telemetry source.
The USB task samples resources separately. `/status` adds `control`
with `cycle_us`, `max_cycle_us`, `deadline_misses`, and `snapshot_stale`. Serial
reports the same timing counters. Internal watchdog names use
`control_watchdog_ready` and `kControlWatchdogUnavailable`; the existing
`hardware.loop_task_watchdog` JSON key and `loop-watchdog-unavailable` fault
string are retained for dashboard compatibility. Serial uses `CONTROL_WDT`.
Snapshots older than 250 ms advertise an
expired heartbeat; their cached motor duties are command history, not proof
that the physical motors stopped.

### Hardware verification still required

A software heartbeat only detects a stall when the control task returns. TWDT
resets the ESP32 after 5 seconds, but neither proves that an external motor
driver stops independently when I2C or the MCU fails. An independent driver
command timeout or a physical enable/power cutoff must be verified on the
installed hardware; no such capability is assumed by this firmware.

With wheels lifted and a physical power cutoff available:

1. Run `s3_serial`; confirm control cycle timings stay below 20 ms during
   normal PS4/conveyor operation and repeated `/status` requests.
2. Disconnect/reconnect only the IMU. Confirm teleop continues during the
   timestamp-based initialization and odometry reports degradation until ready.
3. Stop PS4 packets and separately stop gesture refreshes. Measure physical
   motor stop time; the software thresholds are 125 ms PS4 packet freshness
   and 500 ms gesture lease, plus the control cycle and I/O latency.
4. Fill the gesture queue or request stop while sending commands. Confirm
   disarm and zero commanded duty without replaying queued movement.
5. In diagnostic firmware, issue `WDT_STALL`. Confirm a reset attributed to
   task-watchdog; this test intentionally stops outputs before stalling.
6. Verify the external driver timeout/cutoff using an isolated, supervised
   low-speed bench test for MCU halt and bus loss. Record actual output-stop
   latency, not only the ESP32's cached zero duty. If it cannot stop independently,
   add hardware protection before relying on the robot's fault response.

Native integration tests cover arbitration, queue limits, event age, stale
snapshots, deadline overruns, motor failures, watchdog failure, calibration
lock, diagnostic non-actuation, stop-attempt deduplication and retries,
queue overflow, and concurrent snapshot updates. They do not replace the bench
tests above.

## Runtime CPU and RAM telemetry

The `s3_serial` image adds CPU, RAM, stack-margin, service-gap and dropped-log
lines to the one-second Serial Monitor status report when scans are not streaming.
USB `hello/status` also includes the resource JSON during scan streaming.
CPU percentages estimate busy time per ESP32-S3
core from microsecond idle-time samples; they are not per-task profiles.
Internal RAM usage combines linked `.data`/`.bss` with the
byte-addressable internal heap. PSRAM usage reports the PSRAM heap; the current
firmware has no statically placed PSRAM data.

Each memory percentage uses the application-managed static data/BSS plus heap
as its capacity. System-reserved and instruction-only memory are excluded.
`GET /status` includes the same readings under `resources`; the dashboard shows
them on Diagnostics when connected directly to ESP32 telemetry.
`resources.runtime` reports minimum free stack bytes for the three application
tasks, maximum USB/HTTP service gaps, and complete-line log drops. Unknown
measurements are `null`. The local radar forwards these fields through
`/api/state`; see [resource acceptance](../../../docs/firmware/resource-verification.md)
for capture instructions and the remaining physical measurements.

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
| `POST /gesture/cmd` | `0`Ã¢â‚¬â€œ`9` as `text/plain` | Accepted only while Camera mode is armed. `1` moves forward, `2` moves backward, every other count stops. |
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
Queue overflow forces a stop and PS4 mode. Main retries failed task creation
once per second; gesture availability is reported only after the communications
task starts the server and the event queue is ready.

## Key source files

```text
include/hardware_map.h          I2C addresses, wheel ports and safety limits
include/vehicle_measurements.h  measured encoder/IMU calibration
include/robot_config.h          generated geometry (do not edit by hand)
include/telemetry.h             telemetry snapshot and reader contracts
include/task_channels.h         FreeRTOS queue and critical-section adapters
include/resource_monitor.h      CPU and RAM sampling interface
include/wifi_telemetry.h        Wi-Fi status and mode-gated gesture service
src/main.cpp                    task configuration, creation and scheduling
lib/control_loop/runtime_controller.h  host-testable integrated control cycle
lib/teleop/gesture_command_queue.h  command channel and priority stop flags
lib/telemetry/telemetry_mailbox.h   synchronized snapshot publication
lib/sensors/mpu6050_poller.h     nonblocking MPU6050 initialization and gyro read
src/resource_monitor.cpp        per-core CPU and heap resource sampling
src/wheel_test.cpp              guarded wheel-port mapping utility
lib/<module>/                    reusable project-owned modules
test/                            host-side unit tests
platformio.ini                  build environments
```

For repository-wide ROS 2 build, simulation and acceptance instructions, see
the root `README.md`.

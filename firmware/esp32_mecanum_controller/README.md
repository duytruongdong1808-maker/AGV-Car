# ESP32 mecanum controller

LDS02RR uses **an external TB6612FNG on the Grove D5/D6 port**: the yellow wire
(D5, GPIO8) drives PWMA and UART1 receives TX on the white wire (D6, GPIO9) at
115200 baud. On this hub the D3/D4 port did not carry GPIO6/GPIO7. A0/A1 and the hub M4
motor outputs are no longer used for LiDAR. The sensor and TB6612 VM use a
separate regulated 5 V supply; TB6612 VCC/STBY/AIN1 use 3.3 V, with AIN2 at GND.
All grounds are common. The Grove red power wire is left disconnected.

Firmware `orc-lds02rr-8` / control revision 3 retains PID at 5 Hz (target
5–6 Hz), the existing bench duty ceiling, checksum/packet validation, PS4
controls and stop/watchdog interlocks. Boot/reconnect remain STOP. No new
motor calibration or hardware verification is claimed. ROS2 and dashboard are
unchanged: the existing bridge still expects v7/M4/A1 and cannot START this v8
profile until a later host update. The existing USB console and PS4 controls
remain available. UART throughput can still produce partial scans near 6 Hz.

See [wiring and bench checks](docs/hardware/lidar-specification.md).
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
- optional read-only Wi-Fi status.

## Hub status LED

The Yolo Uno's onboard RGB NeoPixel uses GPIO45; GPIO48 is the separate D13
LED. The firmware updates the RGB LED only when its status color changes.

| Color | Status |
| --- | --- |
| Green | Ready |
| Cyan | Driving |
| Yellow | Calibration locked, no controller, or degraded IMU/odometry |
| Red | Motor driver fault, expired heartbeat, or unavailable loop watchdog |
| Blue | Read-only diagnostic mode |

The PS4 controller is the only drive source. Wi-Fi provides HTTP status and
an optional authenticated UDP telemetry stream.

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

## Project layout

The firmware has three layers: pure logic, hardware drivers, and application
tasks and I/O. Headers live beside their implementations and use qualified
include paths such as `app/telemetry.h` and `drivers/orc_hardware.h`.

| Path | Contents and ownership |
| --- | --- |
| `lib/<module>/` | Project-owned pure logic, tested natively (`control_loop`, `mecanum`, `odometry`, `lidar`, `teleop`, `telemetry`, etc.). |
| `src/drivers/` | Hardware adapters, local motor PWM, interfaces and resource monitoring. |
| `src/app/` | Entry point, FreeRTOS task wiring, firmware runtime and telemetry contracts. |
| `src/net/` | Wi-Fi lifecycle, read-only HTTP status, LiDAR TCP link (8770), and authenticated UDP drive link (8771). |
| `src/console/` | Diagnostic console and bounded line output. |
| `src/lidar_io/` | LiDAR UART/PWM runtime and USB console I/O. |
| `src/tools/` | Single-purpose wheel test and I2C scan entry points, selected by their build environments. |
| `include/` | Generated configuration/build headers, `hardware_map.h`, and the secrets template and optional ignored local secrets. |
| `test/` | Flat, domain-prefixed GoogleTest files compiled as one PlatformIO native suite. |
| `lib/LDS02RR/` and `lib/OhStemRobotics/` | Vendored hardware libraries, separate from project-owned pure logic. |
| `variants/` and `boards/` | Board definition and Arduino pin variant. |
| `scripts/build/` | Build-time generation helpers. |
| `.pio/` | Generated PlatformIO build/dependency output. |

Dependencies point from app/tasks to drivers and pure logic. Project-owned
`lib/` logic has no Arduino or FreeRTOS dependency; its existing telemetry
and interface contracts are shared through qualified headers. Vendored
libraries retain their upstream-style includes.

LiDAR run ownership lives in `lib/lidar/control_owner.h`; the unused LD19
parser and its tests have been removed. Tests stay directly in `test/`
because PlatformIO compiles root-level test files as one suite; filenames
are prefixed by domain rather than split into subdirectories.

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

Application tasks are created in `src/app/main.cpp`. Failed task creation is retried once per second.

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
and reports `control-deadline-missed`. The next healthy cycle can resume PS4.
`finish_cycle()` also
checks for overruns during motor writes before the task goes to sleep.

Each I2C transaction has a 5 ms timeout. This accommodates the 30-byte PS4
packet (about 2.8 ms at 100 kHz); it does not guarantee a complete cycle under
20 ms when multiple transactions fail. IMU initialization advances at most
one register action per cycle and waits 200 ms using timestamps, without
calling the vendor's blocking `begin()`. Failed initialization backs off for
one second. Battery voltage is sampled once per second in hardware polling;
creating a telemetry snapshot performs no bus reads.

The control cycle is split into named steps for health, odometry,
command selection, actuator updates and snapshot publication.
`ControlCycleInput` carries current samples and timing; `ControlCycleEnd`
reconciles adapter faults and overruns. Full-stop handling belongs to the
controller. Wheel/conveyor modules report their own stop attempts, so the
controller does not repeat them during completion or watchdog failure in the
same cycle. Failed stops can be retried on the next control cycle; low-level
hardware discovery and diagnostic actions retain their own immediate stops.

HTTP never accesses motor state; it only reads telemetry. `TelemetryMailbox`
owns snapshot synchronization and aging, and its FreeRTOS critical-section
adapter is in `src/app/task_channels.h`.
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
3. Stop PS4 packets. Measure physical motor stop time; the software threshold
   is 125 ms PS4 packet freshness, plus the control cycle and I/O latency.
4. In diagnostic firmware, issue `WDT_STALL`. Confirm a reset attributed to
   task-watchdog; this test intentionally stops outputs before stalling.
5. Verify the external driver timeout/cutoff using an isolated, supervised
   low-speed bench test for MCU halt and bus loss. Record actual output-stop
   latency, not only the ESP32's cached zero duty. If it cannot stop independently,
   add hardware protection before relying on the robot's fault response.

Native integration tests cover PS4 command freshness, stale snapshots, deadline
overruns, task stalls, motor failures, watchdog failure, calibration lock,
diagnostic non-actuation, stop-attempt deduplication and retries, and concurrent
snapshot updates. They do not replace the bench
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

## Wi-Fi status

To enable optional Wi-Fi status:

```bash
cp include/wifi_secrets.example.h include/wifi_secrets.h
```

Fill in the SSID in the ignored `include/wifi_secrets.h`. The Wi-Fi password
may be empty for temporary bench testing. The HTTP server exposes `GET /status`
and `GET /healthz`.

The serial console reports the Wi-Fi state and IP every 10 seconds. If
`orc-k2.local` does not resolve on the PC (networks without multicast), pass the
printed IP as `robot_host:=<IP>` to `robot_mapping.launch.py`; a DHCP
reservation on the router keeps it stable.

### Remote driving over the ROS drive link

Set `ORC_DRIVE_LINK_SECRET` in the ignored `include/wifi_secrets.h` to a
per-robot secret of at least 32 ASCII characters, then rebuild. Put the same
secret on the first line of `~/.config/orc_k2/drive_link_secret` on the laptop.
A missing or short secret disables the UDP listener and produces one boot log line.

The bridge sends an HMAC-SHA256 authenticated HELLO (client nonce) to UDP port
8771. HELLO never changes the current session: the robot answers the sender with
a CHALLENGE that echoes the client nonce and adds a fresh 16-byte robot nonce
from the hardware RNG. The bridge returns both nonces in a JOIN (session 0,
seq 1). Only a JOIN from the same IP and port that matches the latest challenge
within 1000 ms opens a session: WELCOME echoes the client nonce and binds the
session to that source. A successful JOIN replaces (and disarms) any previous
session and spends the challenge, so a captured HELLO or JOIN replayed later
cannot take over or disarm the robot. Rejected JOINs count in STATE `rx_replay`.
A new HELLO supersedes an unanswered challenge. The Wi-Fi task streams
authenticated STATE to the current peer at 20 Hz, including odometry, PS4
activity and the last accepted CMD sequence. Both peers must use drive link v3;
older versions are rejected as malformed. Header byte 4 is `3`. Each CMD has a 16-byte payload: float32 little-endian
`vx`, `vy`, `wz` at bytes 0-11, flags at byte 12 (bit 0 requests Auto), and
zero bytes 13-15. All other flag bits must be zero.
On the normal firmware, send a zero body-frame CMD, then ARM while that CMD
is at most 200 ms old. Check STATE bit 0 for arm acceptance and bit 3 for a
fresh, enabled lease. A connected, idle PS4 allows arming. In Manual, any live stick
outside the 12% dead zone, digital button or analog trigger disarms remote
control in the same cycle. Arming requires 125 ms without PS4 activity.

Auto locks PS4 input only while the session is armed, motion is enabled, and
the latest CMD is less than 200 ms old with its Auto flag set. STATE flags
bit 4 (`16`) reports this effective lock; bit 2 (`4`) still reports PS4 activity
even while locked. Sticks, Circle and all other buttons/triggers are ignored.
M3 stops when the lock engages and stays stopped. A LiDAR scan started earlier
by Circle keeps running; Circle needs a release then press after unlocking.
Cross (X) is the only exception: a release followed by a press in fresh PS4
data (at most 125 ms old) stops the wheels in that control cycle and disarms
with reason `Ps4EStop = 10` (`ps4_estop`). Cross held before locking or reconnecting
needs a release first. Local driving can resume on the next cycle.
Clearing the Auto flag, CMD expiry, disarm, session replacement or an interlock
removes the lock; no stored drive mode survives the lease.

Send CMD at 20 Hz, including zeros while idle. At 200 ms without a valid CMD
the wheels stop. A fresh CMD can resume motion until the 1000 ms disarm
deadline. STOP, session replacement, an invalid owner CMD, or a drive
interlock fault requires another explicit ARM. After an interlock fault,
allow one healthy control cycle before sending ARM. Boot starts disarmed.
STATE reports CMD age in milliseconds (0xFFFF before the first valid CMD)
and the numeric stop reason defined by the drive link.

The ESP32 limits translation to 0.10 m/s across both axes and yaw to
0.30 rad/s. Speed increases are limited to 0.5 m/s² and 1.5 rad/s².
Reductions and stops take effect immediately. Remote CMD controls the wheels
only. For bench qualification, lift the wheels and verify stop latency and
PS4 takeover with a physical cutoff available.

## Key source files

```text
include/hardware_map.h          I2C addresses, wheel ports and safety limits
include/vehicle_measurements.h  measured encoder/IMU calibration
include/robot_config.h          generated geometry (do not edit by hand)
src/app/telemetry.h             telemetry snapshot and reader contracts
src/app/task_channels.h         FreeRTOS critical-section adapter
src/drivers/resource_monitor.h      CPU and RAM sampling interface
src/net/wifi_telemetry.h        read-only Wi-Fi status service
src/app/main.cpp                    task configuration, creation and scheduling
lib/control_loop/runtime_controller.h  host-testable integrated control cycle
lib/telemetry/telemetry_mailbox.h   synchronized snapshot publication
lib/sensors/mpu6050_poller.h     nonblocking MPU6050 initialization and gyro read
src/drivers/resource_monitor.cpp        per-core CPU and heap resource sampling
src/tools/wheel_test.cpp              guarded wheel-port mapping utility
lib/<module>/                    reusable project-owned modules
test/                            host-side unit tests
platformio.ini                  build environments
```

For repository-wide ROS 2 build, simulation and acceptance instructions, see
the root `README.md`.

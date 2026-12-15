# LDS02RR on ORC K2 — Grove D5/D6 + TB6612FNG

The radar dashboard comes from `lidar-home-test` and retains its latest-revolution,
trail, and view-rotation modes. The hub firmware uses the driver and scan
aggregation from the same project. This displays scans; it is not SLAM or a map.

## Wiring and power interlock

| LDS02RR / TB6612 | ORC hub and power |
| --- | --- |
| LiDAR TX, 3.3 V logic | Grove D5/D6 white wire = D6 / GPIO9, UART1 RX, 115200 8N1 |
| LiDAR RX | Leave disconnected; firmware does not assign UART TX |
| TB6612 PWMA | Grove D5/D6 yellow wire = D5 / GPIO8, LEDC 10 kHz |
| TB6612 AO1 / AO2 | LiDAR MOT+ / MOT−; do not connect AO2 to GND |
| TB6612 VCC, STBY, AIN1 | 3.3 V (use the Grove red wire only after measuring 3.3 V) |
| TB6612 AIN2, BIN1/BIN2/PWMB | GND |
| TB6612 VM + LiDAR VCC | Separate USB 5 V power bank; do not connect to the hub |
| GND | Common ground: hub, TB6612, 5 V bank, and both LiDAR grounds |

The LiDAR motor no longer uses M4 or Motor Driver V2: firmware sends no I2C
commands for LiDAR. The host bridge accepts only ORC_K2 firmware `orc-lds02rr-8`,
control revision 3, RX GPIO9, PWM GPIO8, `dir_gpio=-1`, `motor_port=D5`, and
`motor_driver=TB6612FNG`. Firmware v1–v7 (A1/GPIO2, M4/PWM14/DIR13, or older
mappings) is rejected. Verify v8 and the D5/D6 mapping in hello/status readback
before operation.

UART also limits data throughput: a complete scan contains 90 packets × 22 bytes.
At 115200 baud, 8N1, the maximum is approximately 5.82 scans/second. Firmware and
the host accept 5–6 Hz targets for both calibrated PID and bench profiles; the
bench profile still reports `motor_power_validated=false`. At 6 Hz, complete scans
require 11,880 bytes/second, exceeding UART throughput of 11,520 bytes/second.
Packets may therefore be missing, and all 360 points are not guaranteed. Firmware
issues STOP if three fresh valid measurement packets report over 6.5 Hz across
at least 300 ms. Old packets do not extend this dwell; packet loss still uses
the existing 1.5-second watchdog. The 6.5 Hz threshold is a software safeguard;
speed and stability have not been verified on hardware.

The actual calibration value `kMeasuredLidarMaxDuty` in
`include/vehicle_measurements.h` remains **0**. Firmware v8 uses
`motor_control=pid`, a default target of 5 Hz (5–6 Hz recommended),
`kLidarMotorBenchOverride=true`, `kLidarFixedFullDuty=false`, and `max_duty=1.0`.
An explicit START starts the motor at 100% (5 V on VM) and holds that output
until the first valid speed packet: PID runs only when packets arrive, and 50%
(2.5 V) cannot start the motor. PID then adjusts toward the target. The host
accepts only matching v8/RX9/PWM8/D5/TB6612 PID bench metadata with a 1.0 ceiling
and a 5–6 Hz target. Calibrated PID has a maximum ceiling of 80%. If PID reaches
its ceiling without reaching 5 Hz, update `kBenchMaxDuty` in
`lib/lidar/lidar_policy.h` and the host `ORC_K2_BENCH_MAX_DUTY` constant together.

Boot and USB reconnect always STOP; operation requires an explicit START. To restore
the lock, set `kLidarMotorBenchOverride=false`, rebuild, and flash. No dashboard
or serial command can raise the ceiling, change calibration, or enable the
override. Motor polarity and current require hardware verification. The watchdog
stops the motor if speed does not reach 75% of target within 10 seconds; a
separate upper limit stops a run after three fresh measurement packets report
over 6.5 Hz across at least 300 ms.

Do not connect the power bank's +5 V to the hub or power LiDAR VCC from the
robot's 7.4 V battery. Check Grove wire colors using the firmware command before
connecting LiDAR.

## Standalone radar on Windows (USB bench tool)

The operator dashboard no longer embeds this radar; it shows the LiDAR through
ROS (gateway page on port 8765). The standalone radar remains a bench tool for
checking the LiDAR over USB without ROS. Stop it before running
`robot_mapping.launch.py`: the firmware streams scans to one host only.

From the repository root:

```powershell
python -m pip install pyserial
& '.\Start Radar.ps1'
```

Open http://127.0.0.1:8768, select a COM port, and click **Connect**. Connecting
sends only STOP, hello/status, and stream enable; it does not start the motor.
The START button shows the actual setting when the hub reports the correct
profile and PWM is ready. Stop the server with Ctrl-C. Freezing the view does
not stop the motor. A USB-started run requests STOP after 4 seconds if the UI
disconnects. PS4-started runs use controller freshness; the UI watchdog neither
extends nor stops them. An explicit web STOP still stops any run.

Windows mode is intended for standalone radar. To use radar and ROS together
in WSL, run the entire backend in WSL as below. Do not connect the Windows
bridge to WSL over TCP: freshness checks require the same monotonic clock domain.

## Share USB between the radar and RViz in Ubuntu/WSL

Use Ubuntu 24.04, ROS 2 Jazzy, `python3-serial`, and `ros-jazzy-rviz2` in WSL.
Attach the correct hub USB device to WSL using
[Microsoft USB/IP](https://learn.microsoft.com/en-us/windows/wsl/connect-usb).
Identify the current BUSID/device; do not reuse historical COM/BUSID values.

```bash
source /opt/ros/jazzy/setup.bash
cd /mnt/d/mecanum-autonomous-robot/ros2_ws
colcon build --symlink-install --packages-select vehicle_lidar
source install/setup.bash
ros2 run vehicle_lidar radar --port /dev/ttyACM0
```

Replace `/dev/ttyACM0` with the identified device, preferably
`/dev/serial/by-id/...`. Open the dashboard at http://127.0.0.1:8768.
In a second terminal:

```bash
source /opt/ros/jazzy/setup.bash
cd /mnt/d/mecanum-autonomous-robot/ros2_ws
source install/setup.bash
ros2 launch vehicle_lidar lidar.launch.py
```

The radar server alone opens USB and forwards scans over localhost TCP 8769.
The ROS node reads TCP only. **Do not run another `usb_bridge serve` or serial
monitor while radar owns USB.** Live scans require explicitly flashing firmware
v8, verifying D6/GPIO9 RX and D5/GPIO8 PWM through TB6612FNG in hello/status,
correct wiring, and pressing START. The v8 host rejects firmware v1–v7.

## Full USB binary relay

usb_bridge serve-full is the separate Full USB path for the ESP32-S3 binary
protocol. Run it from native Termux, where termux-usb grants the single CDC
file descriptor:

~~~bash
export PYTHONPATH="$HOME/agv-usb/ros2_ws/src/vehicle_lidar"
python -m vehicle_lidar.usb_bridge serve-full
# If more than one USB device is listed:
python -m vehicle_lidar.usb_bridge --device /dev/bus/usb/001/002 serve-full
~~~

The relay waits for one local AF_UNIX client before opening CDC. It uses
$TMPDIR/agv/full-usb.sock with a mode-0700 directory and mode-0600 socket;
inside PRoot with --shared-tmp, the corresponding path is
/tmp/agv/full-usb.sock. The relay preserves complete signed records and the
monotonic timestamp of the first byte, bounds queues, and drops old SCAN/HW
telemetry before any control/state record. An expired ROS observer heartbeat,
USB loss, socket loss, malformed frame or unsafe queue pressure closes the
descriptor. The relay does not create firmware heartbeats, ARM, STOP retries,
LiDAR restarts or reconnects; the firmware lease/watchdog handles link loss.

Check the shared temporary path without opening USB, from two terminals:

~~~bash
# Native Termux terminal:
python -m vehicle_lidar.usb_relay ipc-selftest-server

# Ubuntu PRoot terminal started with --shared-tmp:
python -m vehicle_lidar.usb_relay ipc-selftest-client \
  --socket /tmp/agv/usb-ipc-selftest.sock
~~~

This confirms only the AF_UNIX nonce round-trip and owner-only socket
permissions. The Termux/PRoot mapping still needs verification on the Note20.

`max_duty=1.0` and GPIO feedback describe the commanded/confirmed output; they do
not verify motor speed or scan quality. Connection details distinguish complete
90-packet frames from missing/bad packets, checksum failures, packet ordering,
and points with distance returns. Complete packets do not imply 360 returns:
a surface or wall may produce no valid return. The UI does not interpolate or
fill gaps with old data. `measurement_packets` counts packets with valid checksum,
header, and index. This counter and the CRC counter are displayed separately;
neither proves that the laser returns usable distances. Parser/index counters
are also displayed separately when supplied by firmware.
`last_run_duty_raw` and `last_run_pwm_hz` retain the previous run's values after
STOP. Startup, packet, speed, and 4-second host heartbeat watchdogs remain active.

## Probe, capture, and replay without automatic START

```bash
ros2 run vehicle_lidar usb_bridge --port /dev/ttyACM0 probe
ros2 run vehicle_lidar usb_bridge --port /dev/ttyACM0 status
# Headless alternative to radar; no START by default:
ros2 run vehicle_lidar usb_bridge --port /dev/ttyACM0 serve \
  --record-jsonl capture.jsonl --record-csv capture.csv
# Radar replay: no USB access; motor controls are disabled:
ros2 run vehicle_lidar radar --replay capture.jsonl
```

Live radar also accepts `--record-jsonl` and `--record-csv`. A background worker
writes captures using a queue of at most 8 scans. If the disk is slow, the oldest
queued scan is dropped to retain fresh data. `capture_dropped_scans` counts only
queue-overflow drops; `capture_error` and `capture_pending` report write errors
and queued scans. These fields expose capture status through `/api/state`.
The CLI reports incomplete capture to stderr and returns an error code if scans
were dropped or file writes failed. Capture time is when a scan enters the queue,
not when disk writing finishes; this does not fully synchronize the firmware USB
clock with the host clock. JSONL retains source labels so replay changes
session/sequence when looping without being treated as stale scans. The UI shows
REPLAY and does not label it live USB data. RViz receives the same TCP stream.

Firmware commands: `hello`, `status`, `ping`, `start`, `stop`, `target 5..6`,
`stream ros`, `stream off`. No motor-probe or power-unlock command is provided.
Host `probe` reads hello only. The default profile is `ORC_K2`; the older N16R8
profile remains available when explicitly selecting `--expected-board S3_N16R8`.

## Wi-Fi robot link

With TCP-capable firmware on the hub, run radar on the ROS machine over Wi-Fi:

```bash
ros2 run vehicle_lidar radar --robot-host orc-k2.local
# If mDNS does not resolve (for example under WSL), use the robot's IP address:
ros2 run vehicle_lidar radar --robot-host 192.168.1.50 --robot-port 8770
```

The robot listens on TCP **8770** and uses the same JSON-line protocol and
ORC_K2 identity checks as USB. Radar continues forwarding scans locally on
`127.0.0.1:8769`; `scan_node` and the ROS launch need no transport changes.
`--robot-host` is mutually exclusive with `--port` and `--replay`. The state API
reports `link` as `wifi`, `usb`, `replay`, or `none` when disconnected.

Radar retries a lost or unavailable robot link every 2 seconds. A partial scan
at disconnect is discarded, and scans resume after hello/status validation.
On each connection, radar asks for hello/status first and requests STOP only
for a running motor whose owner is not PS4. A Wi-Fi drop and reconnect therefore
preserve a PS4-owned run. Start/stop that run with the PS4 Circle button; radar
can run headless without an open browser. Runs started over Wi-Fi still receive
the existing STOP request after 4 seconds without a UI client. Explicit STOP or
disconnect also requests STOP. Reconnecting never sends START.

On the firmware side the TCP link accepts one client at a time and never blocks
USB or LiDAR service: a frame that arrives while the previous line is still
being sent is dropped and counted in status `wifi_dropped`. A reply waits up to
0.5 s for the link, then is dropped and counted too, so a stalled Wi-Fi client
cannot hold up USB replies. Scan frames go to the link that sent the latest
`stream ros`. A run started over
Wi-Fi is owned by `control_source: "wifi"` and stops with
`wifi_heartbeat_timeout` after 10 s without `ping`; USB and PS4 keep 4 s. A TCP
disconnect on its own does not stop the motor.

## Map a room over Wi-Fi

The LiDAR mount defaults to `robot_params_real.yaml`. To override it, pass both
`lidar_xyz:="x y z"` and `lidar_rpy:="r p y"` relative to `base_footprint`
(in metres and radians). On the ROS machine:

```bash
ros2 launch vehicle_bringup robot_mapping.launch.py \
  robot_host:=<robot IP> \
  static_directory:=/mnt/d/mecanum-autonomous-robot/dashboard/dist \
  drive:=true nav2:=true rviz:=false
```

Build the dashboard first (`npm run build` in `dashboard/`); without
`static_directory` the gateway answers 503. Use the robot's IP for
`robot_host` on networks that do not deliver mDNS. Open
`http://127.0.0.1:8765/`; only one tab can be connected at a time. Stop the standalone USB radar before mapping: the firmware sends scans to
one host only. `drive:=true` needs the drive-link secret (see
`vehicle_robot_link/README.md`); omit `drive`/`nav2` to map with the PS4 only.

This starts radar (robot link, headless; its control token is shared with the
gateway so the dashboard can start/stop the LiDAR motor), `scan_node` (on
`/scan_raw`), `footprint_filter` (to `/scan`, using the measured mount),
`odom_node`, the mount TF, `slam_toolbox` on wall-clock time, the dashboard
gateway and optionally RViz. With `drive:=true` the drive bridge owns `/odom`
and TF and `odom_node` only publishes `/robot/hardware_status`. Start the LiDAR
with **Start LiDAR** on the dashboard Map tab or the PS4 **Circle** button,
drive the room, and press **Save map** (writes pgm/yaml and a pose graph under
`maps_directory`, default `~/maps`). A dashboard-started LiDAR motor stops a
few seconds after the dashboard closes unless the robot is returning home; a
PS4-started one keeps running.

## Geometry and timing

- `scan_node` publishes `/scan_raw`; `footprint_filter` republishes it as `/scan`
  with returns inside the footprint rectangle (`robot_params_real.yaml` + 0.02 m,
  or the measured `lidar_xyz`/`lidar_rpy` mount) set to NaN, removing the rear
  support bars. Both: `sensor_msgs/LaserScan`, sensor data / Best Effort QoS; frame `lidar_link`.
- 360 bins follow LDS02RR driver callbacks (`cw=true`), without a second angle reversal.
- mm → m; zero/unknown → NaN. `16.383 m` is the encoding ceiling, not a verified range.
- `header.stamp` is estimated from receipt time, queue delay, and scan span;
  `time_increment=0`. Use stationary bring-up until timing during motion is checked.
- RViz uses Fixed Frame `lidar_link`, without fabricating mounting-position TF.
  Launch defaults to `use_sim_time=false`; use `rviz:=false` for headless operation.
- The node publishes only the latest scan, drops duplicate/stale scans, stops
  publishing on TCP loss, and reconnects automatically. Reconnect does not START the motor.

## ORC odometry and hardware health

`odom_node` polls the ESP32 `GET /status` once per period and, from that single
response, publishes `/robot/hardware_status` (`std_msgs/String`, JSON
`{"version":1,"age_s":…,"status":{…}}` with an allowlisted subset of `/status`,
at most 16 KiB) even when the odometry in it is invalid. With
`publish_odometry:=false` (used by `robot_mapping.launch.py drive:=true`) it
publishes only that health message and no `/odom` or TF.

### ORC odometry in RViz

The ORC controller exposes measured encoder/gyro odometry through its Wi-Fi
`GET /status` endpoint. Enable the ROS bridge with the endpoint reachable from
the machine running ROS (use the IP printed as `WiFi telemetry IP` on the ORC
serial console if `orc-k2.local` does not resolve):

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --symlink-install --packages-select vehicle_lidar
source install/setup.bash
ros2 launch vehicle_lidar lidar.launch.py telemetry_url:=http://orc-k2.local/status
```

This launch keeps the existing scan TCP client and adds `odom_node`, publishing
`nav_msgs/Odometry` on `/odom` and matching TF `odom -> base_footprint`. RViz loads
the scan/odometry layout with Fixed Frame `odom`. The node reads only `/status`.
It publishes new responses only when `control.snapshot_stale=false`,
`calibration.odometry_ready=true` and `odometry.valid=true/status=ready`. Missing
calibration, stale data, HTTP errors and invalid values suspend both odometry
and its TF until valid telemetry resumes.

The pose is in `odom`, and twist retains the firmware's body-frame `vx/vy/wz`
including lateral Mecanum velocity. Stamps estimate sample time from the HTTP
request midpoint. The current firmware endpoint has no acquisition timestamp,
so verify timing on the robot before SLAM during motion. Default planar
covariances are configurable conservative values, not measured sensor accuracy
(`pose_variances` and `twist_variances` in x/y/yaw order).

For scans to appear in the same `odom` view, supply the measured mounting TF
from the robot description. Alternatively pass both `lidar_xyz:="X Y Z"` and
`lidar_rpy:="ROLL PITCH YAW"` to this launch, replacing the letters with measured
metres/radians relative to `base_footprint`. Leave these empty when the existing
robot description already publishes the mounting TF. Set `odom_tf:=false` if
an existing estimator owns `odom -> base_footprint`.

```bash
ros2 topic echo /odom --once
ros2 topic hz /odom
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 run tf2_ros tf2_echo odom lidar_link
```

The standalone node can also be started with
`ros2 run vehicle_lidar odom_node --ros-args -p telemetry_url:=http://ROBOT_IP/status`.

## Tests

```bash
python3 -m pytest ros2_ws/src/vehicle_lidar/test -q
colcon test --packages-select vehicle_lidar --event-handlers console_direct+
colcon test-result --verbose
```

For bench instructions and PWM mapping, see
`firmware/esp32_mecanum_controller/docs/hardware/lidar-specification.md` from the repository root.

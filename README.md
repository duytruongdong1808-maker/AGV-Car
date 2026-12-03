# ORC K2 mecanum robot + ROS 2 simulation

This repository contains the ORC K2 / OhStem Yolo Uno ESP32-S3 firmware and a
ROS 2 Jazzy stack for a holonomic mecanum robot. The firmware owns PS4
teleoperation, Motor Driver V2 I2C, encoder/IMU telemetry, the LiDAR, serial
diagnostics, read-only Wi-Fi status and an authenticated UDP drive link with
an on-robot safety lease. The ROS workspace owns the Gazebo Harmonic simulation,
SLAM, localization, Nav2, acceptance tests, the real-robot link and the single
operator dashboard gateway.

The laptop (ROS 2 in WSL 2) hosts mapping, localization, navigation and the
Dashboard gateway; the ESP32-S3 remains the final motor authority over Wi-Fi.
The software is awaiting supervised ORC K2 validation, so the documented
commands are not evidence of accepted physical operation. Dashboard STOP and
PS4 Cross are software controls; the robot has no independent physical E-stop.
See [Real robot over Wi-Fi](#real-robot-over-wi-fi) and the
[hardware validation checklist](docs/hardware/2026-11-26-agv-validation-checklist.md).

## Repository layout

| Path | Responsibility |
| --- | --- |
| [`firmware/esp32_mecanum_controller/`](firmware/esp32_mecanum_controller/README.md) | ESP32-S3 PS4 control, read-only Wi-Fi status, hardware access, odometry, and diagnostics. |
| [`ros2_ws/src/`](ros2_ws/src/) | ROS packages for description, control, simulation, localization, navigation, bringup, LiDAR, the real-robot drive link (`vehicle_robot_link`) and the dashboard gateway. |
| [`dashboard/`](dashboard/README.md) | React/Vite operator dashboard, served by the ROS gateway on port 8765. |
| [`config/robot/`](config/robot/) | Shared simulation and real-vehicle parameter sources. |
| [`scripts/`](scripts/README.md) | Environment setup, gateway startup, and acceptance runners. |
| [`tools/`](tools/README.md) | Offline simulation and map-generation utilities. |
| [`tests/`](tests/README.md) | Repository-level setup tests; subsystem tests remain beside their code. |
| [`docs/`](docs/) | Architecture, hardware bring-up, simulation acceptance, and archived design notes. |

Each ROS package documents its own ownership and focused commands in its local
README. Start with `vehicle_bringup` for the supported end-to-end ROS launch.

## Platform and installation

The supported development platform is Ubuntu 24.04 (Noble), either directly or
inside WSL 2. On Windows, open an elevated PowerShell in the repository and
run:

```powershell
Set-Location -LiteralPath D:\mecanum-autonomous-robot
.\scripts\setup\install_wsl_ubuntu.ps1
```

The script keeps existing WSL distributions, installs `Ubuntu-24.04`, and
requests WSL 2. If Windows requests a reboot, restart Windows and run the same
command again. The first Ubuntu launch asks for a Linux username and password;
finish that prompt, then continue inside Ubuntu:

```bash
cd /mnt/d/mecanum-autonomous-robot
bash scripts/setup/setup_ubuntu_jazzy.sh
```

The Linux setup script is safe to re-run. It configures the official ROS apt
source, installs ROS 2 Jazzy, the ROS-vendor Gazebo Harmonic pairing, Nav2,
SLAM Toolbox, `twist_mux`, build tools and rosdep dependencies.

## Physical ORC K2 firmware

The active PlatformIO project is `firmware/esp32_mecanum_controller`. Its
default image is `s3_serial`; diagnostic and one-wheel safety images are
available as `s3_diagnostic` and `s3_wheel_test`.

```bash
cd firmware/esp32_mecanum_controller
pio test -e native
pio run -e s3_serial
pio run -e s3_diagnostic
```

Copy `include/wifi_secrets.example.h` to the ignored
`include/wifi_secrets.h` and set the 2.4 GHz Wi-Fi SSID before uploading. The
password may be empty for temporary testing. Wi-Fi serves the read-only
`/healthz` and `/status` endpoints, the LiDAR console on TCP 8770 and, when
`ORC_DRIVE_LINK_SECRET` (≥ 32 ASCII characters) is set, the authenticated drive
link on UDP 8771. Without the secret the link stays disabled and the PS4 is the
only drive source. See the
[`firmware/esp32_mecanum_controller/README.md`](firmware/esp32_mecanum_controller/README.md)
for setup, the lease rules and network limits.

Hardware wiring and calibration safety steps are documented in
[`docs/hardware/orc-k2-bringup-checklist.md`](docs/hardware/orc-k2-bringup-checklist.md)
and the active board profile is in
[`firmware/esp32_mecanum_controller/docs/hardware/orc-platformio-profile.md`](firmware/esp32_mecanum_controller/docs/hardware/orc-platformio-profile.md).
Use the supervised end-to-end acceptance procedure in
[`docs/hardware/2026-11-26-agv-validation-checklist.md`](docs/hardware/2026-11-26-agv-validation-checklist.md);
future Android integration constraints are recorded in
[`docs/android-handoff.md`](docs/android-handoff.md).

## Build

```bash
cd /mnt/d/mecanum-autonomous-robot/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
colcon test --event-handlers console_direct+
colcon test-result --verbose
```

## Dashboard and ROS gateway

The React dashboard in `dashboard/` is the only operator dashboard and is
served by `vehicle_dashboard_gateway`. In robot sessions it shows hardware
health, the SLAM map and LiDAR, starts/stops the LiDAR motor, saves maps,
arms/disarms and drives the robot, sends Nav2 goals and manages the
return-home point. Auto Mapping provides Start/Pause/Resume/Stop, state,
current goal, reachable frontier count, elapsed time and failure reason; it
does not estimate total-room completion. The Map page lists saved maps, loads
a selected map in Localization mode, and accepts an operator-supplied initial
pose with uncertainty. Map loading requires Manual mode, a fresh linked and
disarmed drive, and settled navigation; verify the chassis is physically
stationary before map operations. After loading, relocalize and set Home again.
Mapping and Localization are separate ROS launch modes, so stop and relaunch
the bringup to switch between them.

1. Build the static files (Windows PowerShell or WSL):

   ```bash
   cd dashboard
   npm ci
   npm run build
   ```

2. Start the gateway in WSL. On its own, without Gazebo or the robot, it serves
   the dashboard with every live value marked stale:

   ```bash
   source /opt/ros/jazzy/setup.bash
   source /mnt/d/mecanum-autonomous-robot/ros2_ws/install/setup.bash
   ros2 launch vehicle_dashboard_gateway dashboard_gateway.launch.py \
     use_sim_time:=false \
     static_directory:=/mnt/d/mecanum-autonomous-robot/dashboard/dist
   ```

   On the real robot, `robot_mapping.launch.py` starts the gateway itself; pass
   it the same `static_directory` (see "Real robot over Wi-Fi" below).

3. Open <http://127.0.0.1:8765/>. Only one tab can be connected at a time.

The gateway needs `python3-aiohttp` (`rosdep install --from-paths src -y
--ignore-src` in `ros2_ws`, or `sudo apt install python3-aiohttp`). It listens
on loopback only and checks the Host and Origin headers; it has no login, so
any program on this computer can reach it. `npm run dev` (port 5173) remains
available for component development; it does not connect to the robot or radar.

## Real robot over Wi-Fi

```text
dashboard (8765) ──ws──▶ gateway ──/cmd_vel_dashboard──┐
Nav2 → return_home gate → Collision Monitor → /cmd_vel_navigation ─┤
keyboard teleop ─────────────────── /cmd_vel_teleop ───┴▶ twist_mux → /cmd_vel
/cmd_vel → drive_bridge ──UDP 8771, HMAC-SHA256──▶ ESP32 lease → wheels
ESP32 ──STATE 20 Hz──▶ drive_bridge → /odom, odom→base_footprint TF, /robot/drive_state
ESP32 ──TCP 8770 LiDAR──▶ radar → scan_node → footprint_filter → /scan → slam_toolbox
ESP32 ──HTTP /status──▶ odom_node → /robot/hardware_status (health only when drive:=true)
```

1. Flash the firmware with `ORC_DRIVE_LINK_SECRET` set; put the same secret on
   the first line of `~/.config/orc_k2/drive_link_secret` in WSL
   (`chmod 600`).
2. Build the Dashboard and ROS workspace. For a Manual-first RViz session,
   launch without Nav2 so its readiness gate does not wait for LiDAR before the
   operator can start it:

   ```bash
   ros2 launch vehicle_bringup robot_mapping.launch.py \
     robot_host:=<robot IP> drive:=true nav2:=false rviz:=true gateway:=true
   ```

   Use the robot's current IP on networks without mDNS. Stop the USB radar or
   any other host using the LiDAR first: the firmware streams scans to one host
   only. With the chassis lifted and a person at the physical cutoff, claim the
   operator lease, start LiDAR from RViz, and wait for fresh `/scan`, `/map`,
   and TF before arming or moving. Manual driving uses W/A/S/D/Q/E or the
   on-screen pad; it does not require Nav2.
3. For Auto Navigation or Auto Mapping, relaunch with `nav2:=true`. The Nav2
   readiness gate waits for scan/map/TF, so start LiDAR from the visible RViz
   panel while it waits. Keep Manual selected until the readiness checks pass.
   `explore:=true` enables the Dashboard's exploration controls but does not
   start a mission. Run these functions only under the supervised hardware
   checklist; see
   [`docs/hardware/2026-12-04-wifi-controller-lab.md`](docs/hardware/2026-12-04-wifi-controller-lab.md).

Safety is enforced on the ESP32: it boots disarmed, arms only after a fresh
zero command with no PS4 activity, stops after 200 ms and disarms after 1 s
without commands, disarms on any PS4 stick/button/trigger activity, on STOP, a
new session, an invalid command or an interlock fault, and caps remote driving
at 0.35 m/s and 1.20 rad/s with acceleration limits. While armed, the robot
returns to its start point by itself (Nav2, half speed) if the dashboard is gone
for 5 s or the link loses over 30 % of packets or exceeds 300 ms p95 RTT for
3 s; disarm before closing the dashboard if it should stay where it is.
Onboard retrace when the link is gone completely is planned (phase P4, after
floor qualification and a physical E-stop). Design and plan:
[`docs/superpowers/specs/2026-11-18-ros-wifi-drive-design.md`](docs/superpowers/specs/2026-11-18-ros-wifi-drive-design.md),
[`docs/superpowers/plans/2026-11-18-ros-wifi-drive.md`](docs/superpowers/plans/2026-11-18-ros-wifi-drive.md).

## Launch modes

The top-level launch file validates localization maps before starting Gazebo.
When Nav2 is enabled, a readiness gate waits for active controllers, a scan,
the robot and lidar TF chain, `/map`, and `map -> odom`; it fails with the
missing conditions if the timeout expires.

`sim:=true` is the default and starts Gazebo plus the simulation spawners.
`sim:=false` intentionally skips those processes and logs a warning; it starts
no hardware nodes. The real robot uses `robot_mapping.launch.py` instead (see
[Real robot over Wi-Fi](#real-robot-over-wi-fi)).

Mapping (the default):

```bash
ros2 launch vehicle_bringup bringup.launch.py \
  slam:=true nav2:=true headless:=false rviz:=true
```

Map-based localization with the checked-in sample map:

```bash
ros2 launch vehicle_bringup bringup.launch.py \
  slam:=false nav2:=true \
  map:=/mnt/d/mecanum-autonomous-robot/ros2_ws/src/vehicle_navigation/maps/demo_map.yaml \
  initial_pose_x:=0.0 initial_pose_y:=-1.0 initial_pose_yaw:=0.0
```

Drivetrain-only mode:

```bash
ros2 launch vehicle_bringup drivetrain.launch.py headless:=false rviz:=false
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_teleop
```


For CI or a machine without a graphical session, use `headless:=true` and
`rviz:=false`. WSLg is only needed for the Gazebo/RViz GUI; the simulation and
the manually dispatched CI acceptance jobs run server-only without WSLg.
`slam:=false nav2:=true` requires an existing map YAML;
`nav2:=false` intentionally starts only the selected drivetrain path even if
`slam:=true` was supplied.

## Command and TF contracts

There is one command path in each mode:

```text
Nav2      -> /cmd_vel_navigation (priority 10)  --+
dashboard -> /cmd_vel_dashboard  (priority 50)  --+-> twist_mux -> /cmd_vel
teleop    -> /cmd_vel_teleop     (priority 100) --+
  simulation: /cmd_vel -> TwistStamped adapter -> /mecanum_drive_controller/reference
  real robot: /cmd_vel -> drive_bridge -> UDP drive link -> ESP32 lease
```

`twist_mux` is the only publisher of `/cmd_vel`. Teleop overrides navigation
while its 0.5 s input lease is alive; after the lease expires, navigation is
selected again. In simulation the adapter is the only `Twist` to `TwistStamped`
conversion; on the real robot `drive_bridge` is the only `/cmd_vel` consumer.

TF ownership is intentionally non-overlapping:

| Transform | Publisher |
| --- | --- |
| `map -> odom` in mapping | `slam_toolbox` |
| `map -> odom` in localization | AMCL |
| `odom -> base_footprint` (simulation) | `mecanum_drive_controller` |
| `odom -> base_footprint` (real, `drive:=true`) | `drive_bridge` (from robot STATE) |
| `odom -> base_footprint` (real, `drive:=false`) | `odom_node` (HTTP `/status` poll) |
| `base_footprint -> base_link -> wheels, lidar` | `robot_state_publisher` (simulation) |
| `base_footprint -> lidar_link` (real) | measured-mount static transform |

Gazebo publishes `/ground_truth/odom` for acceptance measurements only; it is
not connected to the navigation TF tree.

## Maps

`ros2_ws/src/vehicle_navigation/maps/demo_map.yaml` is a 16 m × 16 m,
320 × 320-cell sample aligned with `test_world.sdf`. Save a map after mapping
with:

```bash
ros2 run nav2_map_server map_saver_cli \
  -f /mnt/d/mecanum-autonomous-robot/ros2_ws/src/vehicle_navigation/maps/my_map
```

Then pass the generated YAML with `slam:=false nav2:=true map:=...`.

## Acceptance tests

The two drivetrain tests require an already running simulator and publish to
the teleop mux input, never to the mux output:

```bash
cd /mnt/d/mecanum-autonomous-robot
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 launch vehicle_bringup drivetrain.launch.py headless:=true rviz:=false

# in another shell
bash scripts/test/validate_mecanum_runtime.sh
bash scripts/test/validate_mecanum_motion.sh
ros2 run vehicle_bringup validate_twist_mux.py --timeout 0.5
```

`validate_mecanum_motion.sh` checks six cases: forward, both strafes, both
rotations and diagonal motion. It measures Gazebo ground truth and sim time,
not wheel odometry. The full headless sequence used by the manually dispatched
simulation-acceptance CI job is:

```bash
bash scripts/test/acceptance_headless.sh
```

It additionally checks that SLAM builds a map from live scans (≥ 50 × 50 cells
from the start pose: the simulated LiDAR models the real LDS02RR's 6 m range),
the complete TF chain, a collision-free Nav2 goal at `(2.8, 1.0)`, restarts
localization from the demo map (≥ 250 × 250 cells), and checks the goal
`(-2.0, -2.0)` with a 0.35 m final position limit.

## CI and scope roadmap

`.github/workflows/ci.yml` runs dashboard checks and firmware native tests and
board builds. `.github/workflows/ros2-jazzy.yml` runs a clean Jazzy workspace
build, package tests and result reporting when `ros2_ws/` changes, with a
two-worker, 30-minute job limit and seven-day log artifacts. It deliberately
does not cache compiled ROS outputs; each run starts clean and avoids stale
ABI-sensitive build state and Actions cache usage. The separate, manually
dispatched `.github/workflows/gazebo-harmonic-acceptance.yml` provisions
Gazebo Harmonic and runs headless, dynamic-obstacle, warehouse, mecanum-challenge
and frontier acceptance suites. Latest full runs `45889676750` and
`45891125226` passed the first three groups and failed Corner map readiness and
Frontier acceptance; current fixes await focused simulation reruns. No workflow
pushes to a remote.

The real-robot drive link, Nav2 readiness gate and Return Home policy are
implemented and host-tested. Their on-robot qualification, Auto Mapping
simulation acceptance, and the onboard retrace (P4) remain pending. Do not treat
CI as physical safety or stability validation.

See [`docs/simulation/mvp-acceptance.md`](docs/simulation/mvp-acceptance.md)
for the acceptance matrix and [`docs/architecture/mvp-stack.md`](docs/architecture/mvp-stack.md)
for the graph and failure boundaries.

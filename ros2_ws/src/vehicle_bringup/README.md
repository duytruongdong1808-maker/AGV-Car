# vehicle_bringup

Top-level ROS 2 Jazzy orchestration package for the mecanum robot. It composes
simulation, command arbitration, SLAM/localization, Nav2 readiness checks and
RViz into reproducible launch modes.

## Main entry points

### Offline RViz operator preview

Run the RViz operator panel with a mock-only backend in ROS domain 42:

```bash
ros2 launch vehicle_bringup rviz_operator_preview.launch.py
```

This preview sets `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` and does not launch the real drive,
LiDAR radar, Gateway, or Gazebo bridges. It publishes a fixed mock map, scan,
costmaps, paths, robot description and telemetry. The panel is labeled
`OFFLINE PREVIEW`; values and accepted/rejected commands are simulated and do
not validate the robot.

Choose a startup fixture with `scenario:=disconnected`, `connected_disarmed`,
`rviz_source`, `ps4_source`, `ps4_disconnected`, `lidar_running`,
`lidar_stopped`, `lidar_fault`, `auto`, `obstacle_wait`, or `stale`. Use
`goal_result:=rejected` to preview a rejected map-frame goal. The selected
source, Manual/Auto mode, Arm/Disarm, LiDAR controls, STOP, and guarded Nav Goal
can also be exercised from the panel.

### Full mapping stack

```bash
ros2 launch vehicle_bringup bringup.launch.py \
  slam:=true nav2:=true headless:=false rviz:=true
```

This is the default mode.

### Map-based localization

A map YAML is required when `slam:=false nav2:=true`.

```bash
ros2 launch vehicle_bringup bringup.launch.py \
  slam:=false nav2:=true \
  map:=/absolute/path/to/map.yaml \
  initial_pose_x:=0.0 initial_pose_y:=-1.0 initial_pose_yaw:=0.0
```

The launch file validates both the YAML file and its referenced image before
starting localization.

### Drivetrain-only simulation

```bash
ros2 launch vehicle_bringup drivetrain.launch.py \
  headless:=false rviz:=false
```

This skips SLAM and Nav2 and is the fastest path for mecanum motion testing.

### Real robot over Wi-Fi

`bringup.launch.py sim:=false` still starts no hardware nodes. The real robot
uses `robot_mapping.launch.py`:

```bash
ros2 launch vehicle_bringup robot_mapping.launch.py \
  robot_host:=<robot IP> \
  static_directory:=/mnt/d/mecanum-autonomous-robot/dashboard/dist \
  drive:=true nav2:=true rviz:=false
```

To localize on an existing map, pass `slam:=false` and the saved map YAML:

```bash
ros2 launch vehicle_bringup robot_mapping.launch.py \
  robot_host:=<robot IP> drive:=true nav2:=true slam:=false \
  map:=/absolute/path/to/map.yaml rviz:=true
```

The launch validates the YAML and its local image, starts map server and AMCL,
then waits for a fresh scan, odometry/TF, map, active AMCL and `map -> odom`
before starting Nav2. It does not inject a guessed pose. In RViz, use **2D Pose
Estimate** after the map appears; loading the map and setting the pose do not
send a movement goal. Nav2 goals remain rejected until the live robot and
navigation readiness checks also pass.

### Runtime Mapping and Localization control

The runtime Control Center keeps the simulation base, Dashboard gateway, saved
map preview, and RViz alive while replacing the mutually exclusive SLAM or
map-server/AMCL plus Nav2 topology. Mapping/Localization switching is opt-in;
the default launch paths above still select one topology at startup.

```bash
ros2 launch vehicle_bringup runtime_control_center.launch.py
```

For the physical robot, enable the runtime manager on the persistent base. The
operator panel starts in Mapping and can switch to Localization after choosing
a saved map and setting the robot's current map-frame position and yaw in RViz.

```bash
ros2 launch vehicle_bringup robot_mapping.launch.py \
  robot_host:=<robot IP> drive:=true nav2:=false runtime_mode_manager:=true
```

Every transition stops and cancels motion, selects Manual, and disarms the
physical drive before replacing the topology. The gateway keeps motion
interlocked until it confirms exactly one `map -> odom` authority, a fresh map,
LiDAR, odometry and TF, active Nav2, and AMCL when entering Localization. A
failed transition stays stopped and disarmed and requires an explicit restart
or recovery action. RViz/Dashboard simulation acceptance is pending the owner's
local Ubuntu 24.04 / Jazzy run.

| Argument | Default | Meaning |
| --- | --- | --- |
| `robot_host` | `orc-k2.local` | Robot IP or name (use the IP without mDNS) |
| `lidar_xyz`, `lidar_rpy` | empty | Together override the mount from `robot_params_real.yaml`, relative to `base_footprint` (metres and radians) |
| `drive` | `false` | twist_mux + `drive_bridge` (authenticated UDP link; owns `/odom`/TF) + `return_home` supervisor |
| `slam` | `true` | `true` starts SLAM Toolbox; `false` selects AMCL on `map:=...` |
| `map` | empty | Existing map YAML required when `slam:=false` |
| `nav2` | `false` | Start Nav2 after the real scan/TF/localization readiness gate; requires `drive:=true` |
| `readiness_timeout` | `0` | Keep the physical mapping session running while waiting for LiDAR, map and TF. Set a positive timeout in seconds for a bounded startup. |
| `telemetry_url` | empty | Set `http://ROBOT_IP/status` to select HTTP as the sole odometry and odom TF source even with drive enabled. Motion still requires an authenticated drive link. |
| `secret_file` | `~/.config/orc_k2/drive_link_secret` | Drive-link secret (same as the firmware's `ORC_DRIVE_LINK_SECRET`) |
| `static_directory` | empty | Built dashboard served by the gateway (503 without it) |
| `maps_directory` | `~/maps` | Where the dashboard's Save map writes |
| `explore_auto_save_on_complete` | `false` | Save the map and SLAM pose graph after Auto Mapping finds no reachable frontiers |
| `explore_return_home_on_complete` | `false` | Optional real-robot or simulation return through the mission manager after Home and a known-free Nav2 path are checked |
| `runtime_mode_manager` | `false` | On `robot_mapping.launch.py`, keep the base/gateway alive and enable RViz Mapping/Localization switching; requires `drive:=true`, `gateway:=true`, `nav2:=false` |
| `gateway`, `rviz` | `true` | Start the dashboard gateway / RViz |

See `vehicle_robot_link/README.md` and the root README section "Real robot over
Wi-Fi" for the command path, the lease rules and return home.

## Important launch arguments

| Argument | Default | Meaning |
| --- | --- | --- |
| `sim` | `true` | Start Gazebo simulation |
| `use_sim_time` | `true` | Use ROS simulation clock |
| `slam` | `true` | Use SLAM Toolbox mapping mode |
| `nav2` | `true` | Start Nav2 after readiness succeeds |
| `rviz` | `true` | Start RViz |
| `headless` | `false` | Run without Gazebo GUI |
| `world` | test world | Gazebo SDF world |
| `map` | empty | Map YAML for localization mode |
| `readiness_timeout` | `60.0` | Startup readiness timeout in seconds |

When `nav2:=false`, the package intentionally selects drivetrain-only mode;
`slam:=true` is ignored in that case.

## Command path

The package centralizes velocity arbitration:

```text
Nav2   -> /cmd_vel_navigation --+
                                 +-> twist_mux -> /cmd_vel
teleop -> /cmd_vel_teleop ------+
                                      |
                                      v
                           TwistStamped adapter
                                      |
                                      v
                 /mecanum_drive_controller/reference
```

Teleoperation has higher priority than navigation. The mux output is the only
canonical `/cmd_vel` stream.

## Readiness gate

When Nav2 is requested, `readiness_gate.py` checks the required runtime
conditions before navigation starts. A failure shuts the launch down instead of
allowing Nav2 to start against an incomplete graph.

The gate requires a well-formed, non-empty `/scan` receipt within the last
1.5 seconds. Empty, all-NaN, or malformed scans do not refresh readiness;
positive-infinity no-return samples are valid. The receipt clock uses monotonic
time, so freshness remains meaningful before `/clock` starts.

Simulation checks cover active controllers, LiDAR scan, required TF chain, map
availability and `map -> odom` ownership. The real-robot startup check omits
simulation controller-manager/base-link assumptions; localization mode waits
for an operator-provided initial pose before Nav2 starts. The real goal proxy
accepts a Dashboard/RViz goal only with a fresh armed link, firmware Auto lock,
fresh hardware health, fresh stamped LiDAR and odometry, a usable map, current
localization/TF, every configured Nav2 lifecycle server active, and no firmware
safety stop or low battery. It cancels an active goal and sends zero velocity
when a required live condition is lost. Return Home keeps its current operator
disconnect policy and does not require Auto lock, but it uses the same link,
sensor, map, localization, Nav2, and safety checks; it will not run as LiDAR
recovery when LiDAR data is absent or stale.

The 7.2 V autonomous battery threshold matches the existing firmware profile.
The ROS gate is conservative and may stop earlier than firmware's two-second
low-voltage hold. The system has no independent physical E-stop. Dashboard
STOP, firmware interlocks, and PS4 Cross are software paths; keep an operator
at the power cutoff during hardware validation.

## Build and test

From the workspace:

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
colcon test --packages-select vehicle_bringup
colcon test-result --verbose
```

For drivetrain runtime checks, see the repository scripts under
`scripts/test/` and the root `README.md`.

## Related packages

- `vehicle_simulation`: Gazebo world and simulated robot startup
- `vehicle_localization`: SLAM Toolbox and AMCL launch
- `vehicle_navigation`: Nav2 configuration and map assets
- `vehicle_control`: mecanum ros2_control configuration
- `vehicle_dashboard_gateway`: local dashboard-to-ROS gateway
- `vehicle_robot_link`: real-robot drive bridge and return-home supervisor
- `vehicle_lidar`: LiDAR radar, scans, footprint filter, odometry and hardware health

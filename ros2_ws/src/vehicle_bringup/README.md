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

`bringup.launch.py sim:=false` starts no hardware nodes. Use the real-robot
live SLAM and guarded Nav Goal profile:

Replace `ESP32_HOST` with the robot's IP address or hostname before running:

```bash
ros2 launch vehicle_bringup robot_mapping.launch.py \
  robot_host:=ESP32_HOST drive:=true nav2:=true rviz:=true
```

Claim control in RViz, start LiDAR, and wait for the live map and navigation
readiness. Select a pose with **Guarded Nav Goal**, then press **Start**.
**Stop** cancels navigation and requests drive disarm. Keep an operator at the
motor power cutoff during hardware validation.

The real profile requires `slam:=true`. Saved-map localization and runtime
mode switching remain available through the simulation launch paths described
above and in `runtime_control_center.launch.py`.

| Real launch argument | Default | Meaning |
| --- | --- | --- |
| `robot_host` | `orc-k2.local` | Robot IP or hostname |
| `robot_port` | `8770` | LiDAR TCP port |
| `drive` | `false` | Start the authenticated drive bridge and navigation supervisor |
| `nav2` | `false` | Start Nav2 after readiness; requires `drive:=true` |
| `slam` | `true` | Live SLAM; required by this profile |
| `readiness_timeout` | `0` | Wait indefinitely for real sensor, map and TF readiness |
| `telemetry_url` | empty | Select HTTP odometry and odom TF instead of drive bridge odometry |
| `secret_file` | `~/.config/orc_k2/drive_link_secret` | Drive Link secret file |
| `lidar_xyz`, `lidar_rpy` | empty | Together override the measured mount |
| `mirror_scan`, `mirror_scan_left_right` | `false`, `true` | Match the mounted LDS02RR and the ESP32 proximity guard |
| `gateway`, `rviz` | `true` | Start the operator gateway and RViz |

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
simulation controller-manager/base-link assumptions and uses live SLAM. The real goal proxy
accepts a Dashboard/RViz goal only with a fresh armed link, firmware Auto lock,
fresh hardware health, fresh stamped LiDAR and odometry, a usable map, current
localization/TF, every configured Nav2 lifecycle server active, and no firmware
safety stop or low battery. It cancels an active goal and sends zero velocity
when a required live condition is lost.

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
- `vehicle_robot_link`: real-robot drive bridge and navigation supervisor
- `vehicle_lidar`: LiDAR radar, scans, footprint filter, odometry and hardware health

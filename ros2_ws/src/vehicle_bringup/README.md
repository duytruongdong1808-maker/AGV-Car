# vehicle_bringup

Top-level ROS 2 Jazzy orchestration package for the mecanum robot. It composes
simulation, command arbitration, SLAM/localization, Nav2 readiness checks and
RViz into reproducible launch modes.

## Main entry points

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

### Real-hardware placeholder

```bash
ros2 launch vehicle_bringup bringup.launch.py \
  sim:=false nav2:=false slam:=false headless:=true rviz:=false
```

This mode intentionally does **not** start a physical drivetrain node yet. The
ROS-to-ESP32 hardware bridge is still pending.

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

The checks cover the active drivetrain/controller path, LiDAR scan, required TF
chain, map availability and `map -> odom` ownership appropriate to mapping or
localization mode.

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

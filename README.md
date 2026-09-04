# Mecanum autonomous robot simulation

This repository contains a reproducible MVP for a holonomic mecanum robot:
Gazebo Harmonic, ROS 2 Jazzy, `gz_ros2_control`, SLAM with `slam_toolbox`,
map-based localization with AMCL, and navigation with Nav2. Hardware,
firmware, custom interfaces and perception drivers are deliberately out of
scope until a BOM, pinout and wire protocol exist; the roadmap records those
future interfaces without inventing a driver.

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

## Build

```bash
cd /mnt/d/mecanum-autonomous-robot/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
colcon test --event-handlers console_direct+
colcon test-result --verbose
```

## Launch modes

The top-level launch file validates localization maps before starting Gazebo.
When Nav2 is enabled, a readiness gate waits for active controllers, a scan,
the robot and lidar TF chain, `/map`, and `map -> odom`; it fails with the
missing conditions if the timeout expires.

`sim:=true` is the default and starts Gazebo plus the simulation spawners.
`sim:=false` intentionally skips those processes and logs a warning: the real
drivetrain bridge is not implemented yet, so this is a Phase 1 placeholder and
does not start hardware nodes.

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

Real drivetrain placeholder (no hardware bridge yet):

```bash
ros2 launch vehicle_bringup bringup.launch.py \
  sim:=false nav2:=false slam:=false headless:=true rviz:=false
```

For CI or a machine without a graphical session, use `headless:=true` and
`rviz:=false`. WSLg is only needed for the Gazebo/RViz GUI; the simulation and
all CI acceptance checks run server-only without WSLg. `slam:=false nav2:=true` requires an existing map YAML;
`nav2:=false` intentionally starts only the selected drivetrain path even if
`slam:=true` was supplied.

## Command and TF contracts

There is one command path to the controller:

```text
Nav2 -> /cmd_vel_navigation (priority 10) --+
                                             +-> twist_mux -> /cmd_vel
teleop -> /cmd_vel_teleop    (priority 100)-+
                                             +-> TwistStamped adapter
                                                 -> /mecanum_drive_controller/reference
```

`twist_mux` is the only publisher of `/cmd_vel`. Teleop overrides navigation
while its 0.5 s input lease is alive; after the lease expires, navigation is
selected again. The adapter is the only `Twist` to `TwistStamped` conversion.

TF ownership is intentionally non-overlapping:

| Transform | Publisher |
| --- | --- |
| `map -> odom` in mapping | `slam_toolbox` |
| `map -> odom` in localization | AMCL |
| `odom -> base_footprint` | `mecanum_drive_controller` |
| `base_footprint -> base_link -> wheels, lidar` | `robot_state_publisher` |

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
not wheel odometry. The full headless sequence used by CI is:

```bash
bash scripts/test/acceptance_headless.sh
```

It additionally checks a 250 × 250 minimum map, the complete TF chain, a
collision-free Nav2 goal at `(2.8, 1.0)`, restarts localization from the demo
map, and checks the goal `(-2.0, -2.0)` with a 0.35 m final position limit.

## CI and scope roadmap

`.github/workflows/ci.yml` runs source/static checks, `colcon build`,
`colcon test`, then the headless acceptance sequence on Ubuntu 24.04. No
workflow pushes to a remote.

The next hardware phase needs an agreed motor controller, encoder/lidar
interfaces, electrical limits, firmware protocol and calibration procedure.
Until those are supplied, `vehicle_hardware`, `vehicle_interfaces` and
`vehicle_perception` remain placeholders rather than fake implementations.

See [`docs/simulation/mvp-acceptance.md`](docs/simulation/mvp-acceptance.md)
for the acceptance matrix and [`docs/architecture/mvp-stack.md`](docs/architecture/mvp-stack.md)
for the graph and failure boundaries.

# vehicle_simulation

Gazebo Harmonic assets and startup for the mecanum simulation. `sim.launch.py`
starts the selected world, renders the robot Xacro through
`vehicle_description`, spawns it, bridges `/clock`, `/scan`, `/imu/data`, and
`/ground_truth/odom`, and activates the simulated joint-state and four-wheel
mecanum command controllers. The controller's own four-wheel odometry is
isolated under `/simulation/four_wheel_controller/`; autonomy uses `/odom` and
`odom -> base_footprint` from `simulated_odometry` only.

`simulated_odometry` reads only `rear_left_wheel_joint` and
`rear_right_wheel_joint` positions from `/joint_states`, plus gyro Z from a
fresh `/imu/data` sample in `imu_link`. It uses the same two-encoder/gyro
kinematics and midpoint integration as the ESP32 firmware. Missing or stale
IMU data withholds odometry and resets the encoder baseline. Gazebo
`/ground_truth/odom` remains an acceptance reference and is not subscribed to
by the odometry node.

The simulation models wheel angles as ideal encoder positions because the
repository has no verified encoder ticks-per-revolution value; it does not
fabricate tick quantization. IMU bias/noise are not modeled because no measured
values are available. The IMU frame is provisionally placed at the chassis
origin, aligned with `base_link`. The 0.05 s IMU freshness and 0.1 s joint
sample-gap limits are simulation software timing guards, not physical sensor
calibration values.

The package owns simulation only. It does not start SLAM, AMCL, Nav2, teleop
arbitration, or a physical ROS-to-ESP32 bridge.

## Launch

```bash
ros2 launch vehicle_simulation sim.launch.py headless:=true
```

`world` defaults to `worlds/test_world.sdf`; set `headless:=false` to include
the Gazebo GUI. Use `vehicle_bringup` for the supported end-to-end stack.

The Gazebo Harmonic LaserScan bridge leaves `scan_time` unset. In simulation,
`footprint_filter` derives it from consecutive sensor header timestamps and
withholds the first sample until it can measure that interval. The fallback is
enabled only by `vehicle_simulation`; the real LiDAR launch keeps it disabled
and uses the measured scan period provided by the LDS02RR driver.

## Warehouse Nav2 demo

The warehouse has a green start bay, staggered crates that narrow the aisle
between the racks, and a yellow delivery bay. A blue cart loops across the
aisle exit at 0.140 m/s. The demo selects `DiffDrive` with zero lateral
velocity. To explore the world with online SLAM, start Gazebo and RViz from
the sourced workspace:

```bash
world="$(ros2 pkg prefix vehicle_simulation)/share/vehicle_simulation/worlds/warehouse_demo.sdf"
ros2 launch vehicle_bringup bringup.launch.py world:="$world" \
  slam:=true nav2:=true nav_motion_model:=DiffDrive headless:=false rviz:=true
```

Run the measured staging, yield, and delivery mission from the repository root:

```bash
bash scripts/test/acceptance_warehouse.sh
```

The runner generates a static map from the warehouse SDF and initializes AMCL
at the start bay. The map contains the fixed layout. Live LiDAR observes the
cart for the costmaps and for the hold upstream of the crossing. Gazebo
odometry scores cart and robot envelopes throughout staging, waiting, crossing,
and delivery. Each cart phase (0°, 120°, and 240°) starts with a fresh Gazebo
and Nav2 stack. Pass one or more phases as arguments to reproduce a run.
Generated maps, launch logs, and trajectories are saved under
`logs/ci/warehouse/` by default.

## Mecanum challenge courses

Each course starts at Gazebo world pose `(0.00, -1.00, 0.00)` (X, Y, yaw).
Live SLAM places the map origin at the spawn. The acceptance goals below are in
the `map` frame with a requested final yaw of 0 rad.

| Course | Maneuver | Map goals (X, Y) | Gazebo finish target (X, Y) | Maximum XY error |
|---|---|---|---|---|
| `mecanum_slalom.sdf` | Weave around three alternating baffles | `(4.95, 0.00)` | `(4.95, -1.00)` | 0.35 m |
| `mecanum_corner.sdf` | Approach the turn, then navigate north through the 1.65 m aisle | `(3.20, 0.00)`, then `(3.20, 2.50)` | `(3.20, 1.50)` | 0.35 m per goal |
| `mecanum_docking.sdf` | Align and stop in a 1.20 m wide U-shaped bay | `(3.70, 0.62)` | `(3.70, -0.38)` | 0.22 m |

After building the workspace, run all courses from the repository root or pass
`slalom`, `corner`, or `docking` to run one.

```bash
bash scripts/test/acceptance_challenge_worlds.sh
```

The runner starts a fresh headless Gazebo, SLAM and Nav2 stack with MPPI in
Omni mode for each course. It checks the live map and TF chain, successful
Nav2 results, final map-frame XY error, and ground-truth clearance against the
world collision boxes. The corner course checks that the map expands after
the turn waypoint before sending the final goal. Logs are under
`logs/ci/challenge_worlds/` by default.

For an interactive run, choose a course and start Gazebo and RViz from the
sourced workspace. Use **Nav2 Goal** to select the listed map goals.

```bash
world="$(ros2 pkg prefix vehicle_simulation)/share/vehicle_simulation/worlds/mecanum_docking.sdf"
ros2 launch vehicle_bringup bringup.launch.py world:="$world" \
  slam:=true nav2:=true nav_motion_model:=Omni headless:=false rviz:=true
```

## Dashboard Auto Mapping

`frontier_exploration.launch.py` starts the existing headless Gazebo, SLAM,
Nav2 known-space planner, and Dashboard Gateway in one simulation launch. Its
default world has a partitioned room, a hallway, two doorways, static obstacles,
and a sealed pocket that is intentionally unreachable. The gateway runs in
simulation mode; it does not create a real-robot motor link or a second command
authority.

```bash
ros2 launch vehicle_bringup frontier_exploration.launch.py \
  headless:=true rviz:=false maps_directory:=/tmp/agv-frontier-maps
```

Build the dashboard and pass its `dist/` directory as `static_directory:=...`
for interactive use. The automated acceptance connects through the same
Dashboard Gateway WebSocket and exercises Start, Pause, Resume, Stop, and Save
Map without issuing a manual navigation goal:

```bash
bash scripts/test/acceptance_frontier_exploration.sh
```

Acceptance records distinct frontier goals and ground-truth goal errors, map
known-cell growth, footprint collision samples, Stop-to-settled time, final
controller reference, and the saved map files. It checks that chosen goals are
in known-free cells and that no new goal is issued after Stop. The sealed
pocket is not reachable, so the test does not claim that the whole modeled
environment was mapped.

## Build

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select vehicle_simulation
```

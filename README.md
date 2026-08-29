# Mecanum autonomous robot simulation

Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic. A holonomic mecanum base with a
360-degree lidar, mapping with slam_toolbox and navigation with Nav2.

The drivetrain is holonomic: Nav2 and teleop publish `Twist` on `/cmd_vel`, and
a small adapter republishes it as the `TwistStamped` reference that Jazzy's
`mecanum_drive_controller` requires.

## Install and build

```bash
sudo apt update
sudo apt install -y ros-jazzy-gz-ros2-control ros-jazzy-ros-gz \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-nav2-mppi-controller \
  ros-jazzy-slam-toolbox ros-jazzy-teleop-twist-keyboard
cd ~/mecanum-autonomous-robot/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

`nav2-mppi-controller` is required separately from `navigation2`: the parameter
file selects the MPPI controller, which will not load without it.

## Run

Full stack, one command:

```bash
ros2 launch vehicle_bringup bringup.launch.py
```

That starts Gazebo, the controllers, the `/cmd_vel` adapter, slam_toolbox and
Nav2, and opens RViz. Drive to a goal with the Nav2 Goal tool in RViz. Nav2 is
started on a 12 s delay so that `map -> odom` exists before the costmaps come
up.

Useful switches: `slam:=false`, `nav2:=false`, `rviz:=false`, `headless:=true`.

Drivetrain only, no navigation stack:

```bash
ros2 launch vehicle_bringup sim.launch.py
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Forward and back with `i` / `,`, strafe with `j` / `l`, rotate with `u` / `o`.
Do not run teleop and Nav2 at the same time; both publish `/cmd_vel` and there
is no mux in the default graph.

To save a map once the area is explored:

```bash
ros2 run nav2_map_server map_saver_cli -f src/vehicle_navigation/maps/demo
```

## Tests

```bash
ros2 launch vehicle_bringup sim.launch.py headless:=true rviz:=false   # in one shell
./scripts/test/validate_mecanum_runtime.sh    # controllers, topics, data flowing
./scripts/test/validate_mecanum_motion.sh     # motion, against Gazebo ground truth
```

The motion test is the acceptance gate for the drivetrain: forward, both strafe
directions, both rotation directions and a diagonal, each checked against the
model's true pose rather than `/odom`. Typical results are 74-90% of commanded
velocity with cross-axis error under 0.01 m/s. It takes about three minutes.

`/odom` is wheel dead-reckoning and over-reports diagonal travel by roughly
1.4x, which is real roller slip. Never use it as a reference for whether the
robot actually moved; `scripts/test` and
`docs/experiments/mecanum-friction-direction.md` explain what that mistake
looked like.

## How the mecanum wheels work here

Rollers are not modelled. Each wheel is a plain cylinder with anisotropic
friction: high along the roller axis, low across it, declared per wheel in the
URDF. The direction vector must be pinned to a non-rotating frame with
`gz:expressed_in="base_footprint"`, otherwise it spins with the wheel and
averages to nothing. That single attribute is the difference between strafing
and not. See `docs/experiments/mecanum-friction-direction.md`.

## Frames

One publisher per edge, which is why there is no AMCL and no EKF in the default
graph:

| Edge | Owner |
| --- | --- |
| `map -> odom` | slam_toolbox |
| `odom -> base_footprint` | mecanum_drive_controller |
| `base_footprint -> base_link -> wheels, lidar` | robot_state_publisher |

Gazebo publishes no TF. It does publish `/ground_truth/odom` from the model's
true world pose, for tests only.

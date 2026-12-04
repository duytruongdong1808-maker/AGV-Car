# ORC K2 mecanum AGV

This branch focuses on one real-robot flow: build a live SLAM map, drag one
Nav Goal in RViz, then reach the goal and stop. It has no browser operator app.
The ROS operator services keep one live lease; the ESP32-S3 is the final motion
authority. This branch is **not yet accepted on real hardware**.

## Build on Ubuntu 24.04 / ROS 2 Jazzy

From the repository root:

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

See [setup scripts](scripts/README.md) for WSL and Gazebo. Hardware pins,
calibration and firmware live in [the ESP32 project](firmware/esp32_mecanum_controller/)
and [the real robot profile](config/robot/robot_params_real.yaml).

## Real mapping and one goal

Start with the vehicle disarmed, wheels off the floor and a person at the
independent power cutoff. Use the ESP32 host from the lab setup:

```bash
ros2 launch vehicle_bringup robot_mapping.launch.py \
  robot_host:=ESP32_HOST drive:=true slam:=true nav2:=true rviz:=true
```

1. In RViz, claim control and start LiDAR. While disarmed, verify valid `/scan`,
   `/odom`, `map → base_footprint`, and the `/navigate_to_pose` action.
2. Verify STOP and loss of supervision/link on the stand. Do not run on the
   floor if motion, sensor, transform, or STOP checks are wrong.
3. In a clear test area under supervision, arm, select Auto, and drag
   **Guarded Nav Goal** on the live map. Use a short goal in mapped free space.
   Record three consecutive runs with actual standstill afterward, not only a
   successful action result.
4. In a separate controlled run, an obstacle on the active path should halt
   motion and end the goal. It must not resume or detour by itself. Only send a
   fresh goal once the area is clear and all safety checks pass again.

The waypoint is not persisted and the fixed-path profile does not use
automatic recovery maneuvers or Return Home. STOP, watchdogs, speed limits,
LiDAR masking and firmware proximity protection remain active.

## Verification

Run `colcon test --event-handlers console_direct+` and `colcon test-result --verbose`
from the sourced ROS workspace. ESP32 CI runs native tests and board builds.
ROS CI and simulation results do not replace supervised real-vehicle acceptance.

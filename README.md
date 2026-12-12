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
ros2 launch vehicle_bringup robot_mapping.launch.py robot_host:=ESP32_HOST drive:=true slam:=true nav2:=true rviz:=true mirror_scan:=false mirror_scan_left_right:=true
```

1. Start LiDAR while the vehicle is stationary. If using the RViz
   **Start LiDAR** button, take control to start it, then use **Release
   control** and confirm actual PS4 authority before using the controller.
   Verify fresh `/scan` and `/odom`, the TF chain
   `map -> odom -> base_footprint -> lidar_link`, active Nav2, and a single
   `/cmd_vel_navigation` publisher from Collision Monitor.
2. With the wheels off the floor, take RViz control and select **Guarded
   Nav Goal**. Confirm that staging a goal does not turn the wheels. Test
   **Start**, **Stop**, and **Release control**. Test lease expiry, Wi-Fi
   loss, and loss of scan or TF. Check wheel standstill, a terminal goal,
   and that motion does not resume when the input returns.
3. After the stand tests pass, use PS4 to build the live map in a clear
   supervised area. Stop the vehicle, leave the same SLAM session running,
   select **Take control** in RViz and confirm RViz authority. Drag one
   short goal in known free space, then press **Start**.
4. Run three short supervised goals and record actual standstill and
   final error. In a separate controlled run, confirm an obstacle halts
   motion and ends the goal; removing it must not resume motion. End with
   **Stop**, then **Release control**, and confirm actual PS4 authority.

The waypoint is not persisted and the fixed-path profile does not use
automatic recovery maneuvers or Return Home. STOP, watchdogs, speed limits,
LiDAR masking and firmware proximity protection remain active.

## Verification

Run `colcon test --event-handlers console_direct+` and `colcon test-result --verbose`
from the sourced ROS workspace. ESP32 CI runs native tests and board builds.
ROS CI and simulation results do not replace supervised real-vehicle acceptance.

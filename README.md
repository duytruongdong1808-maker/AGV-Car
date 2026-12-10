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

1. In RViz, claim control and select **Start LiDAR**. While disarmed, verify
   fresh `/scan` and `/odom`, the TF chain
   `map → odom → base_footprint → lidar_link`, active Nav2, and a single
   `/cmd_vel` publisher from `twist_mux`.
2. With the wheels off the floor, select **Guarded Nav Goal** and drag a short
   goal in mapped free space. Confirm the preview arrow and check that staging
   the goal leaves the wheels stopped. Press **Start** to request arm, Auto,
   and then navigation. If Start fails, check the reported reason and confirm
   the drive has disarmed before selecting a fresh goal.
3. On the stand, test **STOP**, the independent power cutoff, lease expiry,
   Wi-Fi loss, and loss of scan or TF. Confirm wheel standstill and a terminal
   goal in each case, including after restoring the input. Verify that a new
   goal cannot pick up motion left over from the previous goal.
4. After the stand tests pass, run three short supervised goals in a clear
   test area and record actual standstill after each. In a separate controlled
   run, confirm that an obstacle on the active path halts motion and ends the
   goal. After removing the obstacle, verify that the wheels stay stopped
   until the next explicit Start.

The fixed-path profile ends a blocked goal and requires a new explicit Start.
STOP, watchdogs, speed limits, LiDAR masking and firmware proximity protection
remain active.

## Map and Home in RViz

- With control claimed, use **Save map** after a manual mapping run. The gateway
  writes the map image, YAML and SLAM pose graph under `~/maps`.
- Select a saved map and click **Preview saved map**. RViz displays it on a
  separate layer. The live SLAM map remains the source used by Nav2.
- With the robot stopped and disarmed, **Remove map** asks for confirmation
  before resetting the working SLAM session. Saved maps stay on disk. Wait for
  a fresh scan and map before selecting another goal.
- **Set Home** records the stationary robot pose in the current live map.
  **Return Home** stages that pose. Press **Start** to follow the supervised
  Nav2 path. **Cancel home** clears a staged Home or stops an active return.
  Restarting the gateway or removing the working map clears Home.

## Verification

Run `colcon test --event-handlers console_direct+` and `colcon test-result --verbose`
from the sourced ROS workspace. ESP32 CI runs native tests and board builds.
ROS CI and simulation results do not replace supervised real-vehicle acceptance.

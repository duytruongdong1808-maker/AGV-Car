# RViz Control Center local handoff

## Scope and status

This handoff covers the shared operator lease, Dashboard adapter, RViz control
panel, and the Mapping and Navigation RViz profiles. The implementation is on
`codex/phase1-rviz-autonomy-plan`; the RViz panel first landed in commit
`7f527ea`. Commit `2ee2bc7` fixes the first Jazzy CI compile error in the
panel. Commit `6397898` fixes the CI report findings from its next run.
Commit `fe9a6bd` adds verified metadata for successfully saved map bundles;
`6c6c7b6` updates its test fixture. Use the latest branch head recorded in the
accompanying project update.

At `6c6c7b6`, ROS 2 Jazzy CI passed all 12 packages and reported 797 test
results, 0 errors, 0 failures, and 4 skipped. This verifies the workspace
build and package checks; it does not verify the local Gazebo/RViz scenarios
below.

This is a local verification handoff for the operator-control slice. Runtime
Mapping/Localization mode switching and mission Stop-Wait-Auto-Resume remain
open work. The available Cloud checks do not establish Gazebo/RViz runtime or
physical acceptance.

## Build on Ubuntu 24.04 / Jazzy

From the repository root:

```bash
git fetch origin
git switch codex/phase1-rviz-autonomy-plan
git pull --ff-only origin codex/phase1-rviz-autonomy-plan

cd dashboard
npm ci
npm run build
cd ../ros2_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
colcon build --symlink-install
source install/setup.bash
colcon test
colcon test-result --verbose
```

The generated RViz plugin must be available before starting RViz. Keep the
Dashboard closed for the RViz-only check below.

## RViz-only simulation check

Open three terminals from the repository root.

Terminal 1 starts Gazebo, SLAM, and Nav2 without a second RViz instance:

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 launch vehicle_bringup bringup.launch.py \
  sim:=true slam:=true nav2:=true headless:=false rviz:=false
```

Terminal 2 starts the shared gateway in simulation mode. It serves the
Dashboard build but the Dashboard page does not need to be opened:

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 launch vehicle_dashboard_gateway dashboard_gateway.launch.py \
  robot_mode:=simulation use_sim_time:=true \
  static_directory:="$(git rev-parse --show-toplevel)/dashboard/dist"
```

Terminal 3 opens the Navigation profile with the custom panel:

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 run rviz2 rviz2 -d \
  "$(ros2 pkg prefix vehicle_navigation)/share/vehicle_navigation/rviz/navigation.rviz"
```

To inspect the Mapping profile instead, close the Navigation RViz process and
use the installed mapping configuration:

```bash
ros2 run rviz2 rviz2 -d \
  "$(ros2 pkg prefix vehicle_bringup)/share/vehicle_bringup/rviz/robot_mapping.rviz"
```

The launch commands above use existing package names and arguments. The
Navigation profile removes RViz's direct Nav2 goal and initial-pose tools so
commands pass through the gateway.

## Operator-control checks

1. Wait for the map, scan, odometry, and `map -> base_footprint` data. Confirm
   the panel reports simulation mode and fresh readiness status.
2. In the panel, claim control. Confirm its ownership label reports the
   exclusive lease.
3. In Manual mode, hold W, A, and Q in combinations. Confirm release of the
   keys, focus loss, and Space stop manual commands. Translation is capped at
   0.35 m/s and yaw at 1.20 rad/s.
4. Switch to Auto, enter a map-frame goal, and submit it through the panel.
   Confirm the gateway reports the Nav2 mission state. Cancel through the
   panel and confirm the goal settles.
5. Open the Dashboard at `http://127.0.0.1:8765/` in another terminal/browser
   session. It must show read-only while RViz owns control. Release from RViz,
   wait for the safety handoff to settle, then claim in the Dashboard. Confirm
   RViz is read-only. The new owner must arm on real hardware and send a fresh
   command; this simulation profile has no physical drive to arm.
6. Repeat with Dashboard as owner and RViz as the read-only client. A
   read-only client's disconnect must not stop the active owner. Disconnecting
   the owner must start the gateway's stop/cancel handoff and block a new
   claim until it settles.

Do not run physical robot commands as part of this simulation procedure.

## Logs and bag capture

Capture launch output from each terminal, for example:

```bash
mkdir -p logs/rviz-control-center
ros2 launch vehicle_bringup bringup.launch.py \
  sim:=true slam:=true nav2:=true headless:=false rviz:=false \
  2>&1 | tee logs/rviz-control-center/bringup.log
```

After confirming the topics exist with `ros2 topic list`, record the safety
and motion path while reproducing a scenario:

```bash
ros2 bag record -o logs/rviz-control-center/operator-session \
  /tf /tf_static /scan /odom /map \
  /robot/operator/state /robot/operator/replies \
  /cmd_vel_dashboard /cmd_vel_navigation /cmd_vel
```

Return the tested commit SHA, terminal logs, bag, RViz screenshots, and the
observed ownership and motion behavior. Do not mark the full system
simulation-verified from this control-panel check.

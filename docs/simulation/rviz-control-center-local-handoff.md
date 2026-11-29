# RViz Control Center local handoff

## Scope and status

This handoff covers the shared operator lease, Dashboard adapter, RViz control
panel, the Mapping and Navigation profiles, and Extend Existing Map through
SLAM Toolbox. The implementation branch is
`codex/phase1-rviz-autonomy-plan`; use its latest pushed commit from the project
update. Earlier milestones include the panel (`7f527ea`), verified artifact
metadata (`fe9a6bd`), and the Jazzy compile/test fixes (`2ee2bc7`, `6397898`).

At `6c6c7b6`, ROS 2 Jazzy CI passed all 12 packages and reported 797 test
results, 0 errors, 0 failures, and 4 skipped. This verifies the workspace
build and package checks; it does not verify the local Gazebo/RViz scenarios
below.

Cloud code-level tests do not establish Gazebo/RViz runtime or physical
acceptance. Runtime Mapping/Localization mode switching and mission
Stop-Wait-Auto-Resume remain open work.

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
  static_directory:="$(git rev-parse --show-toplevel)/dashboard/dist" \
  maps_directory:="$HOME/maps"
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

## Extend Existing Map check

Use the Mapping RViz profile and a saved map bundle created with the current
version-four metadata. The bundle must include YAML, image, `.posegraph`,
`.data`, matching hashes, and fresh graph visualization covering every node
and edge. Older version-one, version-two and version-three bundles can be
previewed, but the panel disables Extend until the map is saved again with a
complete graph identity.

1. Start the same Gazebo and gateway terminals above with the robot stopped.
   For a physical robot, keep it stationary and disarmed for the whole restore.
2. Open `robot_mapping.rviz`. In the Control Center, select the saved YAML and
   press **Preview saved map**. Confirm the saved grid appears and the panel says
   the preview is ready for that selected map.
3. Select RViz's **Set Initial Pose** tool. Click the robot's current position
   in the saved map and drag along its current heading to set yaw. The panel
   should show the map-frame position and yaw; make sure the previewed map name
   still matches the selection.
4. Press **Extend Existing Map**. Keep the robot stopped and disarmed while the
   gateway validates the bundle, calls
   `/slam_toolbox/deserialize_map` with `START_AT_GIVEN_POSE`, and waits for the
   saved graph's node and edge geometry/count, fresh scan,
   same-stamp `/slam_toolbox/pose`
   close to the selected position/yaw, odometry, and `map -> base_footprint`
   transform checks.
5. On success, expect the panel's extension status to become `extended`. On a
   real robot, expect Home to be recorded at the verified aligned pose before
   Auto Mapping becomes available. Confirm the saved map directory still
   contains the original files. Save the extended map afterwards and confirm
   that it appears as a new map artifact.
6. Try an invalid guess outside known free space: the request must be rejected
   before the deserialize service call. For an in-map but incorrect alignment,
   keep the robot stopped until the panel reports failure; select a corrected
   pose with Set Initial Pose and retry. A known alignment failure must not
   fall back to the graph's first node. An unknown service outcome requires a
   stopped Mapping restart before another attempt.
7. Inspect `map -> odom` with `ros2 run tf2_ros tf2_monitor map odom`. The
   saved-map preview must add no broadcaster; SLAM Toolbox remains the sole
   Mapping authority.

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
  /tf /tf_static /scan /odom /map /operator/saved_map \
  /slam_toolbox/pose /slam_toolbox/graph_visualization \
  /robot/operator/state /robot/operator/map_manager /robot/operator/replies \
  /cmd_vel_dashboard /cmd_vel_navigation /cmd_vel
```

Return the tested commit SHA, terminal logs, bag, RViz screenshots, and the
observed ownership and motion behavior. Do not mark the full system
simulation-verified from this control-panel check.

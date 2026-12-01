# RViz Control Center local handoff

## Scope and status

This handoff covers the shared operator lease, Dashboard adapter, RViz control
panel, Mapping and Navigation profiles, saved SLAM graph restoration, runtime
mode switching, and mission Stop-Wait-Auto-Resume. The review worktree is
`codex/phase1-stop-wait`; its changes are delivered on PR branch
`codex/phase1-mode-manager`. Use the exact candidate SHA reported with the
code handoff.

ROS 2 Jazzy CI for the current candidate is the code/build gate. Local Gazebo
and RViz execution is still required to accept the scenarios below. The owner
has not yet run this candidate locally, so simulation acceptance remains
pending.

## Build on Ubuntu 24.04 / Jazzy

From the repository root:

```bash
git fetch origin
git switch codex/phase1-mode-manager
git pull --ff-only origin codex/phase1-mode-manager

cd ros2_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
colcon build --symlink-install
source install/setup.bash
colcon test
colcon test-result --verbose
```

The generated RViz plugin must be available before starting RViz. The
Dashboard can remain closed for the RViz-only check.

## RViz-only simulation check

The single launch starts the Gazebo Digital Twin, shared gateway, runtime mode
manager, and RViz Control Center. From the repository root:

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 launch vehicle_bringup runtime_control_center.launch.py \
  use_sim_time:=true headless:=false \
  world:="$(ros2 pkg prefix vehicle_simulation)/share/vehicle_simulation/worlds/test_world.sdf"
```

The operator panel starts with Mapping active. Use its runtime mode controls to
switch to Localization, select a saved map, and set the initial pose in RViz.
The Mapping RViz configuration can also be opened directly:

```bash
ros2 run rviz2 rviz2 -d \
  "$(ros2 pkg prefix vehicle_bringup)/share/vehicle_bringup/rviz/robot_mapping.rviz"
```

The Navigation profile removes RViz's direct Nav2 goal and initial-pose tools
so commands pass through the gateway and shared ROS operator lease. The
simulation launch enables auto-save and a known-free Home path check after
natural Auto Mapping completion. A safe Home route uses the same mission
manager and obstacle wait as other Nav2 goals; an unsafe or unknown route is
reported and does not move the robot.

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

## Stop-Wait-Auto-Resume check

Use the dynamic-obstacle world and the Navigation profile:

```bash
ros2 launch vehicle_bringup runtime_control_center.launch.py \
  use_sim_time:=true headless:=false \
  world:="$(ros2 pkg prefix vehicle_simulation)/share/vehicle_simulation/worlds/test_world_dynamic.sdf"
```

1. Claim the operator lease, enter Auto, and submit a map-frame Nav2 goal whose
   planned route crosses the moving obstacle. For exploration, start Auto
   Mapping and observe a frontier goal that crosses the obstacle.
2. When Collision Monitor reports `PolygonStop`, expect the gateway to cancel
   and settle the current action. The RViz panel should report
   `waiting_for_obstacle` with the stop reason. Confirm velocity remains zero
   and the mission ID and goal pose remain unchanged. Nav2 must not run recovery
   Spin/Backup actions or periodically plan a detour while that goal is active.
3. After the obstacle leaves the route, expect resume only after at least 1.0 s
   of fresh scans while Collision Monitor reports `DO_NOTHING`, with fresh
   odometry/TF/localization, active Nav2, Auto mode, and the operator lease
   still present. The resumed action may have a new Nav2 action UUID, but its
   gateway mission ID and goal pose must match the held mission.
4. Repeat and press STOP or Cancel while waiting. The old goal must not resume;
   a fresh mission is required after the safety state is cleared. During Auto
   Mapping, also test Pause: it must wait for clearance and require explicit
   Resume. Do not treat missing scans as clearance.

Save the gateway and Gazebo logs for each run. The owner must report the tested
commit SHA and observed state transitions; ROS CI does not establish this
simulation acceptance.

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

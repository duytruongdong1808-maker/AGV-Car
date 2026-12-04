# Minimal Real AGV Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans or superpowers:subagent-driven-development to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Launch one real-robot profile, map a small area with live SLAM, drag one Nav Goal in RViz, then reach it and come to a verified standstill.

**Architecture:** Reuse the existing RViz operator services, Nav2, velocity filtering and ESP32 link. Replace the Return Home node with a smaller navigation supervisor before deleting its policy, then remove the other features after proving the retained dependency graph.

**Tech Stack:** ROS 2 Jazzy, RViz2, SLAM Toolbox, Nav2, Python/C++, PlatformIO, GitHub Actions.

**Spec:** [Minimal real-robot AGV](../specs/2026-12-04-minimal-real-agv-design.md)

## Global Constraints

- Work only on `simplify/agv-autonomy`, branched from `5c013eb2199f1af568a2077bfc0686d81abee212`. Keep main and all other branches unchanged. No merge, firmware flashing or real-robot operation in this implementation.
- Keep hardware geometry, pin assignments, motor setup and firmware protection. Real LiDAR offsets x=0.200 m, y=0.0 m, z=0.0655 m relative to base_link, yaw=0.06 rad. Preserve the ROS/firmware single-source calibration and transform conventions.
- One operator, one goal, one live map, one arbitrated path to the ESP32. Preserve STOP, watchdog, speed limits and firmware guards.
- STOP, obstacle, lost link/supervision, invalid or stale scan/odometry/TF: stop and cancel. Recovery must not revive a goal or send a new one without explicit operator action. No autonomous recovery movement, no detour around an obstacle blocking the route, and no stop–wait–resume in the first demo.
- Run a red-to-green focused test before each behavior change; keep safety regressions when removing obsolete features. CI on the final exact SHA is required but is not physical acceptance.

## Review Focus

- Operator presence disappears while the ESP32 link still looks healthy: no automatic Home goal (Task 1).
- An obstacle is detected by firmware before Collision Monitor, or promptly clears after the first STOP: cancel remains terminal (Task 3).
- A late action acceptance or a nonzero command from an old goal arrives after cancellation: it cannot regain authority (Tasks 1 and 3).
- Mirrored LiDAR input enters a self-mask calculation: retained ray direction must agree with published coordinates (Task 2).
- The final profile launches with a missing Nav2 lifecycle dependency or an obsolete motion publisher: reject motion, report the blocker and fail the smoke test (Tasks 3–5).

### Task 1: Preserve the real Nav2 path without Return Home

**Files:** `ros2_ws/src/vehicle_robot_link/vehicle_robot_link/return_home_node.py`, `ros2_ws/src/vehicle_robot_link/setup.py`, `ros2_ws/src/vehicle_bringup/launch/robot_mapping.launch.py`, `ros2_ws/src/vehicle_dashboard_gateway/vehicle_dashboard_gateway/gateway.py`. Replace `ros2_ws/src/vehicle_robot_link/test/test_return_home_node.py` with tests for the retained supervisor.

**Interfaces:** New `nav_supervisor` executable owns `/navigate_to_pose` (proxy for `/robot/nav2/navigate_to_pose`), `/robot/navigation/stop` (Trigger), and `/robot/nav2/cmd_vel_limited` (Twist), consuming `/cmd_vel_smoothed`. Keep existing real-drive, time and sensor readiness checks.

- [ ] Add tests `test_operator_loss_never_dispatches_home` and `test_late_goal_after_stop_is_canceled_and_cannot_publish_motion`. In the first, keep drive status armed and fresh while supervision disappears; assert no new Nav2 goal and zero motion. In the second, stop while downstream goal acceptance is pending; assert late acceptance is canceled and a subsequent nonzero velocity input is suppressed.
- [ ] Run the new supervisor tests against the legacy flow first and record failing assertions that establish the two behaviors are not equivalent.
- [ ] Extract the proxy and velocity gate into `vehicle_robot_link/nav_supervisor.py` with the interfaces above. Remove all automatic Home behavior and leftover Return Home ROS clients and use the supervisor in the real launch. Keep non-motion defaults fail-closed.
- [ ] Run `colcon test --packages-select vehicle_robot_link vehicle_dashboard_gateway vehicle_bringup --event-handlers console_direct+`, then `colcon test-result --verbose`. Require no failures and the supervisor ROS tests to execute, not skip.
- [ ] Commit this working slice before pruning other features.

### Task 2: Lock the real sensor calibration and fix the scan regression

**Files:** `config/robot/robot_params_real.yaml`, `ros2_ws/src/vehicle_bringup/launch/robot_mapping.launch.py`, `ros2_ws/src/vehicle_lidar/vehicle_lidar/footprint_filter.py`, `ros2_ws/src/vehicle_lidar/test/test_footprint_filter.py`, and the existing firmware robot-configuration generation path.

- [ ] Capture the real hardware configuration baseline as a test fixture or validate it against the approved source. Preserve the offset values and prevent accidental use of simulated geometry.
- [ ] Reproduce `test_mirrored_scan_mask_uses_published_ray_direction` or demonstrate that it passes on this exact baseline. For a failing case, trace the ray angle before and after mirror flags and confirm it is transformed exactly once. Preserve the expected 0.3 m return and the existing self-return rejection; fix the filter or its input contract, not just the assertion.
- [ ] Confirm ROS TF and the generated firmware protection geometry both use the retained real calibration. In the real launch check exactly one authority for odometry and for map-to-odom.
- [ ] Run `colcon test --packages-select vehicle_lidar vehicle_bringup --event-handlers console_direct+` and `colcon test-result --verbose`. Require the mirror case to run with no failures. Commit changes only if justified by the reproduced evidence.

### Task 3: One guarded RViz flow and terminal cancellation

**Files:** `ros2_ws/src/vehicle_rviz_control/src/guarded_nav_goal_tool.cpp`, RViz control package registration and real RViz config, `ros2_ws/src/vehicle_dashboard_gateway/vehicle_dashboard_gateway/gateway.py`, `mission_manager.py`, `ros2_ws/src/vehicle_navigation/config/navigation_no_recovery.xml`, `nav2_mecanum.yaml`, and the supervisor from Task 1.

- [ ] Add `test_dragged_goal_uses_map_and_operator_lease`, `test_obstacle_stop_is_terminal_from_either_guard`, and `test_fault_recovery_never_resends_goal`. Cover an obstacle blocking the planned route before local steering could bypass it, ESP32 guard reporting first, transient obstacle clearing, stale scan/odom/TF, stopped operator heartbeat and link loss. Assert the current goal is canceled once, that no new goal is sent on recovery and that motion command output is zero until explicitly reauthorized. Test invalid goals and unavailable Nav2 explicitly.
- [ ] Bind RViz goal and STOP to the existing operator service path; retain only Manual, Arm/Disarm, Nav Goal, STOP, and concise status. Publish a dragged pose only in the `map` frame and only with current supervision.
- [ ] Make an obstacle on the tracked path, a firmware proximity stop, an operator STOP or a readiness loss terminal for this demo. Use the existing gates and action cancellation; remove the automatic resubmission path for this profile. Keep the non-recovery navigation tree and block local detours on a blocked path. Do not relax the firmware guard or velocity filter.
- [ ] Run `colcon test --packages-select vehicle_navigation vehicle_rviz_control vehicle_dashboard_gateway vehicle_robot_link --event-handlers console_direct+` and `colcon test-result --verbose`. Require the new assertions to pass with ROS dependencies available. Commit the flow separately.

### Task 4: Delete features after the retained launch works

**Files:** `dashboard/`, `firmware/openbot_integration/`, old RViz dashboard registration and launch files, and feature-only code/tests/config/docs in the bringup, gateway, navigation, and firmware packages. Retain any shared type needed by the surviving ROS or firmware interface.

- [ ] Add a real launch topology test: assert one drive bridge, one supervision path, SLAM with no AMCL or map server, one approved publisher to the final drivetrain topic, and no Dashboard, PS4/source-switching, Return Home, Frontier or saved-map entry point. Check that lack of Nav2 readiness prevents nonzero output.
- [ ] Remove the old callers before deleting feature-only targets; update setup/CMake/plugin XML, package dependencies, CI job lists and README in the same slice. Remove the web surface separately from the required ROS operator services. Keep transport compatibility for the retained motion path; no unrelated firmware or calibration changes.
- [ ] Build the entire ROS workspace and firmware; exercise the retained launch in a non-hardware environment. Require the topology test and STOP assertions to remain green. Commit the removal slice.

### Task 5: Make CI prove the demo on the final SHA

**Files:** `.github/workflows/ros2-jazzy.yml`, `.github/workflows/ci.yml`, `.github/workflows/gazebo-harmonic-acceptance.yml`, `scripts/test/acceptance_minimal_nav.sh` (new), and the root `README.md`.

- [ ] Create one focused acceptance scenario. Assert that a short valid goal reaches the target and actual simulated odometry settles, not just that a goal status changed. Run a blocked-route case and a lost-prerequisites case; assert zero output, terminal cancellation and no auto-restart after recovery. Preserve the event trace and timestamps as CI artifacts. Use the retained goal, velocity and guard interfaces, not direct motor commands.
- [ ] Keep focused required checks: `colcon build --symlink-install`, `colcon test --event-handlers console_direct+`, `colcon test-result --verbose`, `pio test -e native`, `pio run -e s3_serial` and the focused simulated acceptance. Add PR/branch triggers as appropriate. Remove only jobs tied to removed features; do not mark meaningful safety failures as optional.
- [ ] Document the single supported real launch and acceptance order: disarmed scan/TF/odometry, STOP and link loss on a stand with a person at power cutoff, three short supervised goals in a clear test area, then obstacle stop and cancellation. Log host and firmware SHAs and observed motion/standstill separately.
- [ ] Review final diff and verify green CI on the exact candidate SHA. Commit workflow, smoke tests and instructions. Report physical acceptance as pending; do not flash or run the vehicle.

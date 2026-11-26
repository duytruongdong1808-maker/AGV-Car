# AGV Mecanum Software Completion Plan

> Audit baseline: `feat/dashboard-glass-redesign` at `3e1b179fedf9f3ec58ac0b9e24a0cdee270cf04b`.
> Latest implementation commit: `399b3d2`; this plan records the documentation group being finalized.
> Current workspace: ROS 2 Jazzy container `agv-jazzy-dev`, checkout mounted at
> `/workspace/mecanum-autonomous-robot`. Hardware has not been operated.

## Audit and status

| Task | Implementation | Automated verification | Hardware verification | Status |
| --- | --- | --- | --- | --- |
| ESP32-S3 control, Mecanum kinematics, authenticated UDP, TCP LiDAR | Implemented; existing authority and wire protocols retained | Firmware native suite 351/351 passed; firmware board builds not completed in this cloud container | Link timing, command age and scan quality unverified | Hardware validation required |
| Motor feedforward and body yaw-rate correction | Implemented but disabled; gains remain identity/zero | Existing controller tests plus calibration calculator tests | No motor curves, gyro bias or trajectory measurements | Hardware validation required |
| Wheel sweep calibration workflow | Implemented; blank CSV template and strict calculator committed in `5afbd20` | 6 Python tests passed; native firmware suite passed | No measured values supplied; feedforward stays disabled | Hardware validation required |
| Proximity guard, LiDAR stale protection, PS4 freshness and Manual recovery | Implemented in firmware; dashboard freshness gate now also requires a fresh scan | Firmware native suite passed; Dashboard ROS tests cover stale scan fallback and zeroing | Footprint, mount, clearance and stopping distance unverified | Hardware validation required |
| Wi-Fi ROS, odometry, SLAM and map saving | Implemented; transport and source drivers exist | ROS workspace tests passed; odometry timing regression fixed in `1b8a9ca` | UART/scan rate, Wi-Fi latency, odometry drift and map quality unmeasured | Hardware validation required |
| Real saved-map localization | Implemented in `robot_mapping.launch.py`; AMCL waits for an operator pose, no default pose is injected | Launch and readiness policy tests passed | Localization and relocalization not exercised on the vehicle | Hardware validation required |
| Real Nav2 readiness and goal admission | Implemented; one action proxy checks link/Auto lock, hardware, stamped sensors, map, localizer/TF, lifecycle servers and safety; cancels on loss | Regression and full ROS suite passed | No real goal admitted on the robot | Hardware validation required |
| Auto Navigation, Collision Monitor and Return Home | Implemented in software; existing command lane and thresholds preserved | Existing ROS, gateway and simulation unit coverage passed | Vehicle acceptance not performed | Hardware validation required |
| Frontier exploration and Auto Mapping | Gateway-owned frontier exploration includes Start/Pause/Resume/Stop, bounded run states, known-space planning, reachable frontier count, fresh-map-receipt waits, optional natural-completion map/pose-graph save, and optional Return Home after fresh readiness, Home and path checks | Full ROS result 719 passed, 0 failed, 4 skipped; Dashboard lint/typecheck, 205 tests and production build passed | Gazebo acceptance unavailable; real-robot sequence not run | Hardware validation required |
| Dashboard mapping/localization manager and Auto Mapping progress | Map Manager lists and loads saved maps, accepts operator-entered initial pose/covariance, and requires fresh localization before Home can be reset. Mapping and Localization remain separate launch topologies; switching requires stopping and relaunching. | Full ROS result 719 passed, 0 failed, 4 skipped; Dashboard lint/typecheck, 205 tests and production build passed | Saved-map localization and Home revalidation not exercised on the vehicle | Hardware validation required |
| ROS 2 Jazzy CI | Added path-filtered Jazzy build/test workflow, bounded at 2 workers and 30 minutes; clean runner with no build cache; artifacts retained 7 days | Workflow YAML parsed; matching local full workspace build/test passed | N/A | Implemented |
| Gazebo exploration and regression acceptance | Existing worlds and acceptance scripts exist; no exploration acceptance | Blocked in this cloud container: `gz` and `gazebo` executables are absent; acceptance not run | N/A | Blocked |
| Stable release and Android handoff | Added supervised hardware checklist, Android handoff document, and Map Manager / mode-transition documentation. Stable release sign-off remains pending. | Full ROS and Dashboard suites pass locally; GitHub Actions not run remotely | Hardware sign-off pending | Hardware validation required |
| Cloud development environment | Persistent ROS 2 Jazzy Docker container is built and checkout is mounted | 10 ROS packages build; current full ROS suite 719 passed, 0 failures, 4 skipped | No hardware access in the container | Done |

## Current implementation order

1. **Saved-map manager:** implementation, UI, protocol validation, readiness guards and regression coverage are complete locally. Mode changes require stop/relaunch because SLAM Toolbox and AMCL/map_server are separate TF authorities.
2. **Documentation and calibration collection:** checklist and Android handoff are drafted; collect wheel, geometry, gyro, LiDAR and Wi-Fi measurements on the actual vehicle before tuning or enabling control compensation.
3. **Simulation acceptance:** provide a supported Gazebo runtime and record actual exploration, dynamic-obstacle, warehouse and Mecanum challenge outcomes.
4. **Stable baseline:** only identify a stable commit after remote software CI, simulation acceptance and the supervised vehicle validation sequence pass.

Motor feedforward, yaw PID and Heading Hold remain disabled until the owner supplies repeatable wheel, battery and gyro measurements. Do not invent encoder resolution, geometry or calibration values. No independent physical E-stop exists; Dashboard STOP and PS4 Cross are software paths and require an operator at the power cutoff during vehicle tests.

## Hardware data still required

- Wheel sweep rows per wheel: duty, encoder ticks/revolutions, direction and deadband; battery voltage where available.
- Measured wheel radius, wheelbase/track geometry, encoder resolution and LiDAR xyz/rpy mount.
- Gyro stationary bias and yaw sign, battery-dependent behavior, stopping distances and straight/strafe/rotation error.
- Three supervised 2 m straight trials with cross-track/yaw measurements before and after any calibration.
- On-vehicle LiDAR scan completeness/rate, Wi-Fi packet loss/RTT, saved-map relocalization, Nav2, Auto Mapping and continuous-run evidence.

## Cloud verification and constraints

- ROS 2 Jazzy: `colcon build --symlink-install` passed for 10 packages; after sourcing both `/opt/ros/jazzy/setup.bash` and `ros2_ws/install/setup.bash`, latest full `colcon test` passed 719 tests with 0 errors, 0 failures and 4 skips. The first invocation omitted the workspace overlay and produced dependency lookup errors in `vehicle_description` and `vehicle_navigation`; rerunning with the built overlay resolved them. Map Manager and drive-state focused suite passed 24 tests.
- Firmware: `pio test -e native` passed 351/351. ESP32 production/diagnostic/wheel-test board builds could not complete: the 7.9 GB container ran out of disk while downloading the toolchain; no build failure was diagnosed.
- Dashboard: `npm run lint`, `npm run typecheck`, 205 tests and `npm run build` passed after Map Manager UI changes. Vite reports the existing ~892 kB RobotModel chunk warning; build succeeds. Host Node is v24 while CI pins Node 22.
- Calibration calculator: 6 Python tests passed; template has 84 blank rows and contains no assumed measurements.
- Hardware motion tests were not run. Gazebo acceptance has not been run in this ROS-core container. CI is not evidence of real vehicle stability.
- Preserve generated `log/`, ROS build outputs, ignored secrets and `.pio/` as local artifacts; do not commit them.

## Progress log

- 2026-11-26: Audited the requested branch and baseline; cloned cleanly at the specified commit. Read repository guidance, README/architecture, firmware/hardware docs, existing plans and the autonomous mapping design.
- 2026-11-26: Set up `agv-jazzy-dev` with ROS 2 Jazzy dependencies and mounted checkout. Added the calibration worksheet/calculator (`5afbd20`) and stabilized a flaky ROS telemetry sampling test (`1b8a9ca`).
- 2026-11-26: Added real saved-map AMCL launch path, operator initial-pose wait and TF/localizer startup gate. Added dynamic real-robot Nav2 action readiness checks and cancellation/zero behavior in the existing proxy. Added Dashboard LiDAR freshness gates for Manual and Auto.
- 2026-11-26: Latest verification: full ROS build 10/10 packages; full ROS suite 639 passed, 0 failed, 4 skipped. No hardware operation or Gazebo acceptance was performed.
- 2026-11-26: Gateway exploration lifecycle added with action ownership, stamped map reception counting, ten-server Nav2 lifecycle monitoring, stale-input invalidation and cancellation retry. Gateway package suite: 163 passed; exploration/protocol subset: 45 passed. Gazebo and hardware acceptance remain unrun.
- 2026-11-26: Added Dashboard Start/Pause/Resume/Stop mapping controls, state parsing, map goal suppression, simulation Save Map availability and reachable frontier cluster count. Full ROS workspace rebuilt (10/10 packages) and tested (689 passed, 0 failed, 4 skipped); Dashboard lint, typecheck, 197 tests and production build passed. Gazebo executables are absent from the cloud container, so simulation acceptance is blocked and no physical motion was attempted.
- 2026-11-26: Added `.github/workflows/ros2-jazzy.yml` with change-path filters, two-worker/30-minute limits and seven-day logs/results. GitHub Actions billing endpoint returned 404, so quota totals were unavailable; the workflow avoids persistent cache usage and does not include Gazebo acceptance. Workflow YAML parses locally; no remote workflow run has occurred.
- 2026-11-26: Added `explore_auto_save_on_complete` (default off) to the gateway and robot mapping launch. Natural completion saves the occupancy map and pose graph, reports saved/failed status, and explicit Stop/cancel never auto-saves. Added launch, gateway and Dashboard tests; gateway 172 and bringup launch suite passed, with cumulative full workspace results now 693 passed, 0 failed, 4 skipped. Dashboard lint/typecheck and 199 tests passed; production build is pending after this addition.
- 2026-11-26: Added opt-in real-robot Return Home after natural Auto Mapping completion. Gateway rechecks live readiness, armed/Auto-locked drive, fresh Home, Home footprint clearance, a successful Nav2 ComputePathToPose result, and every path segment against the latest known-free occupancy map before asking the existing supervisor. During path computation it cancels on timeout, stale readiness, changed map/Home, Stop or Manual; accepted path goals are canceled even when their submission response arrives late. Regression caught and fixed telemetry arriving while the gateway's own Return Home service request is pending. Gateway suite passed 181 tests; full ROS build/test passed 10 packages and 703 tests (0 failures, 4 skipped). Dashboard lint/typecheck, 201 tests and production build passed. Gazebo and real-robot acceptance remain unrun.
- 2026-11-26: Added guarded saved-map listing/loading, operator initial-pose/covariance entry, post-load Home invalidation/revalidation, and Dashboard Map Manager. A successful MapServer response must be followed by a matching fresh `/map` receipt before the map is treated as loaded; the old Home remains invalid even if confirmation times out. Initial pose must lie in known free space with configured footprint clearance, and Home requires a fresh post-pose localization transform. Saved-map operations require Manual, a fresh linked disarmed drive, and settled navigation. Mapping/Localization mode switching remains stop/relaunch only. Added user hardware validation and Android handoff guides; removed prefilled 10-second durations from the wheel sweep worksheet. Dashboard lint/typecheck, 205 tests and production build passed; full ROS suite passed 719 tests (0 failures, 4 skipped). Gazebo, remote CI and hardware acceptance remain unrun.

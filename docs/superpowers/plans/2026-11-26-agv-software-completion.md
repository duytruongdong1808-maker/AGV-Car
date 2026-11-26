# AGV Mecanum Software Completion Plan

> Audit baseline: `feat/dashboard-glass-redesign` at `3e1b179fedf9f3ec58ac0b9e24a0cdee270cf04b`.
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
| Frontier exploration and Auto Mapping | Gateway-owned frontier exploration now has Start/Pause/Resume/Stop, bounded run states, known-space planning, reachable frontier count and map-receipt wait; auto-save-on-completion and optional safe Return Home are still outstanding | Gateway 169 tests; full ROS workspace 689 passed, 0 failed, 4 skipped | Not tested | In progress |
| Dashboard mapping/localization manager and Auto Mapping progress | Auto Mapping controls and progress are wired to the existing goal lane; Save Map is available in simulation or robot mode when SLAM services exist; saved-map listing/load and dynamic mode switching remain | Lint, typecheck, 197 tests and production build passed | Live map, diagnostics and missions not accepted | In progress |
| ROS 2 Jazzy CI | Added path-filtered Jazzy build/test workflow, bounded at 2 workers and 30 minutes; clean runner with no build cache; artifacts retained 7 days | Workflow YAML parsed; matching local full workspace build/test passed | N/A | Implemented |
| Gazebo exploration and regression acceptance | Existing worlds and acceptance scripts exist; no exploration acceptance | Blocked in this cloud container: `gz` and `gazebo` executables are absent; acceptance not run | N/A | Blocked |
| Stable release and Android handoff | Documentation and Wi-Fi protocol exist; release checklist and handoff reconciliation incomplete | Documentation review ongoing | Hardware sign-off pending | In progress |
| Cloud development environment | Persistent ROS 2 Jazzy Docker container is built and checkout is mounted | 10 ROS packages build; current full ROS suite 639 tests, 0 failures, 4 skipped | No hardware access in the container | Done |

## Current implementation order

1. **Auto Mapping lifecycle and UI:** Start/Pause/Resume/Stop, status/progress, partial/blocked completion, frontier count, known-space planner integration and manual map saving are implemented. Add configured automatic map saving and safe optional Return Home; then exercise simulation acceptance.
3. **ROS 2 CI:** add Jazzy dependency install, workspace build/test/results and resource/time limits; avoid heavyweight Gazebo runner costs until quota is known.
4. **Simulation acceptance:** install/use a supported Gazebo runtime and record actual outcomes for exploration, dynamic obstacles, warehouse and Mecanum challenge worlds.
5. **Stable handoff:** reconcile architecture, launch, troubleshooting, Android transport/protocol and map storage docs; publish hardware checklist and only label a release stable after the vehicle acceptance sequence.

Motor feedforward, yaw PID and Heading Hold remain disabled until the owner supplies repeatable wheel, battery and gyro measurements. Do not invent encoder resolution, geometry or calibration values. No independent physical E-stop exists; Dashboard STOP and PS4 Cross are software paths and require an operator at the power cutoff during vehicle tests.

## Hardware data still required

- Wheel sweep rows per wheel: duty, encoder ticks/revolutions, direction and deadband; battery voltage where available.
- Measured wheel radius, wheelbase/track geometry, encoder resolution and LiDAR xyz/rpy mount.
- Gyro stationary bias and yaw sign, battery-dependent behavior, stopping distances and straight/strafe/rotation error.
- Three supervised 2 m straight trials with cross-track/yaw measurements before and after any calibration.
- On-vehicle LiDAR scan completeness/rate, Wi-Fi packet loss/RTT, saved-map relocalization, Nav2, Auto Mapping and continuous-run evidence.

## Cloud verification and constraints

- ROS 2 Jazzy: `colcon build --symlink-install` passed for 10 packages; `colcon test` passed 639 tests with 0 errors, 0 failures and 4 skips.
- Firmware: `pio test -e native` passed 351/351. ESP32 production/diagnostic/wheel-test board builds could not complete: the 7.9 GB container ran out of disk while downloading the toolchain; no build failure was diagnosed.
- Dashboard: `npm run lint`, `npm run typecheck`, 187 tests and `npm run build` passed before the documentation-only edits in this group. Host Node is v24 while CI pins Node 22.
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

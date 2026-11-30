# Phase 1 investigation — 2026-11-30

Work branch: `feat/dashboard-glass-redesign`. The latest fetched upstream was `6cd46a3`, an ancestor of this branch; it contains the RViz Control Center and runtime mode manager. Existing unrelated uncommitted changes remain in the primary checkout.

## Latest Gazebo CI startup failure

[Gazebo run 46320566771](https://github.com/duytruongdong1808-maker/mecanum-autonomous-robot/actions/runs/46320566771), at `6cd46a3`, failed both Corner and Frontier before either scenario started: launch could not find the `simulated_odometry` executable. The job built with `colcon build --symlink-install`; the tracked script had mode `100644`. With symlink installation on Linux, the installed link targets the non-executable source script. This failure is distinct from the older action-response timeout in run 45973997742.

Commit `0f992cf` changes that script to mode `100755` and adds a source executable-permission regression. On a clean Linux Git export, the new test failed before the mode fix and passed after it. At `0f992cf`, `colcon build --symlink-install --packages-up-to vehicle_simulation`, `test -x install/vehicle_simulation/lib/vehicle_simulation/simulated_odometry`, `colcon test --packages-select vehicle_simulation`, and `colcon test-result --verbose` succeeded: 31 tests, zero failures, errors or skips. This confirms installation, not a full Gazebo acceptance pass. No new Actions workflow was triggered.

## Warehouse phase 0 recorded geometry

The earlier local phase 0 trace is `_work/phase1-warehouse/warehouse-0deg/trajectory.csv` in the primary checkout, at source `781c55d`. At its first reported conservative collision, robot pose was approximately `(3.2609, -1.2969, -0.2512 rad)` at 60.120 simulated seconds; the last cart sample was stamped 60.112 seconds. Comparing the recorded robot poses against the SDF static obstacle boxes reproduces seven conservative axis-aligned bounding-box overlaps with `aisle_crates`. An independent separating-axis calculation using the configured 0.273 m by 0.161 m footprint half-extents and robot yaw found no oriented rectangular footprint overlap with that crate in the recorded trajectory. The minimum separating-axis gap for this pair was approximately 0.130 m. A positive separating-axis gap demonstrates separation along that axis; it is not an exact Euclidean clearance measurement.

This is evidence that the conservative world-axis box can flag a geometric false positive for that static obstacle; it does not prove every obstacle, cart sample, unrecorded instant, physical geometry or safety margin was clear. The existing conservative acceptance criterion has not been weakened. Retain the original failure and collect synchronized full-scene traces before deciding whether a change to the validator or robot behavior is justified.

## Remaining gates

Dynamic Obstacle, Warehouse and Slalom remain failed; Frontier remains blocked with zero goals. The prior Corner, Docking and Headless passes were at the previous source revision and cannot establish a full same-SHA pass at `0f992cf`. Frontier Start/Pause/Resume/Stop, cancellation, saving, and optional Return Home still require full scenario verification. RViz operator ownership, mode switching and Stop-Wait-Auto-Resume also require end-to-end verification. Hardware acceptance remains pending; no firmware was flashed and no physical robot movement was requested.

## Dynamic Obstacle repeat with synchronized recording

On clean source tree `bbfc43e`, a local WSL run used ROS domain 107 and localhost-only discovery. `CI_LOG_DIR=/mnt/d/mecanum-autonomous-robot/_work/phase1-feat-dynamic-diagnostics bash scripts/test/acceptance_dynamic_obstacle.sh` again failed: four conservative collision-region samples, first near `(1.911, -0.609)`. A simultaneous bag of scan, TF, command, robot ground truth and moving-obstacle odometry is retained at `_work/phase1-feat-dynamic-diagnostics/bag/` in the primary checkout.

Offline comparison against `test_world_dynamic.sdf` reproduced four world-axis bounding-box overlaps with the static model `obstacle`. At all four recorded flagged poses, oriented rectangle/box separating-axis analysis showed a gap exceeding the 0.02 m acceptance margin; the smallest separating-axis gap was approximately 0.0359 m, at simulated time 15.400 s. The nearest moving-obstacle pose to that sample had a 0.002 s stamp difference and was distant from the robot. Across the bag, 964 of 1008 robot odometry samples had a moving-obstacle sample within 0.15 s; the minimum separating-axis gap among these pairs was approximately 1.367 m. Forty-four robot samples did not have a pair within that window, and samples between recorded messages remain unobserved. This evidence identifies the conservative world-axis box as the source of the four recorded static-obstacle flags for this run; it does not change the acceptance requirement or establish continuous collision freedom.

## Slalom repeat with scan recording

On clean source `6f63aaa`, the Slalom scenario in ROS domain 108 did not reproduce the previous 23-sample outcome: its direct Nav2 goal aborted after `PolygonStop` commanded stop, followed by controller `Failed to make progress`. Logs and bag are at `_work/phase1-feat-slalom-diagnostics/` in the primary checkout. At the stop, the recorded robot ground-truth pose was approximately `(3.708, -0.873, -0.304 rad)`. The next recorded scan contained six returns in the configured stop rectangle; approximate transformation using the nearest robot pose and the configured `(0.19, 0)` LiDAR offset places sample points around `(3.93, -1.16)`, near the north edge of `baffle_south_exit` in the SDF. Timing and transform approximations mean this is diagnostic correspondence, not an exact contact measurement. The observed stop is consistent with a simulated obstacle, and must not be bypassed. The scenario calls NavigateToPose directly; evaluate its relationship to gateway-managed Stop-Wait-Auto-Resume before changing navigation or the acceptance test.

A second Slalom repeat at clean source `23a5d4e` used ROS domain 110 and recorded plan, both costmaps, collision-monitor state, scan, TF and commands under `_work/phase1-slalom-planning/`. Nav2 reached the goal after three PolygonStop events, but the conservative validator failed with 50 axis-aligned bounding-box samples overlapping `baffle_south_exit`. Offline analysis of 1,940 recorded robot poses found the smallest separating-axis gap to that baffle during flagged samples was approximately 0.076 m; none of those samples had a separating-axis gap at or below 0.02 m. This does not establish safety between samples, nor does it resolve why the stop events occurred. The existing conservative acceptance requirement remains unchanged.

The full clean Linux ROS build and test at `23a5d4e` finished 12 packages; `colcon test-result --verbose` reported 920 tests, zero errors, zero failures and four skipped. It is not a same-SHA full release gate.

## Phase 1 stabilization continuation — 2026-11-30

Work continued on `codex/phase1-acceptance`, starting from requested commit `7b1389f8b3a2ef620a1e5215437e0a46f02dd0ac`. The verified source revision is `3e5e0db808d294ceb14274d3f9c49ca77e852ecd` (`fix(rviz): make offline preview mock launchable`). The offline-preview mock's executable mode is now covered by a regression test; no robot or hardware was connected, armed, moved, or flashed.

### Verification matrix at `3e5e0db`

| Gate | Result | Evidence |
| --- | --- | --- |
| ROS build | PASS — 12 packages | `logs/phase1-evidence/continuation-20261201/ros-build-tests-final.log` |
| ROS tests | PASS — 945 tests, 0 errors, 0 failures, 4 skips | `logs/phase1-evidence/continuation-20261201/ros-colcon-test-final.log` |
| Gateway frontier/exploration/launch tests | PASS — 74 tests | `logs/phase1-evidence/continuation-20261201/gateway-focused-final.log` |
| Firmware native | PASS — 365 tests | `logs/phase1-evidence/continuation-20261201/firmware-native.log` |
| ESP32-S3 board builds | PASS — `s3_serial`, `s3_diagnostic`, `s3_wheel_test` | `logs/phase1-evidence/continuation-20261201/firmware-s3-builds.log` |
| OpenBot native and board build | PASS — 7 tests and `yolo_uno_openbot` compile | `logs/phase1-evidence/continuation-20261201/openbot-native.log`, `openbot-build.log` |
| Dashboard | PASS — lint, typecheck, 30 test files / 216 tests, production build | `logs/phase1-evidence/continuation-20261201/dashboard-lint.log`, `dashboard-typecheck.log`, `dashboard-test.log`, `dashboard-build.log` |
| Offline Preview isolation contract | PASS — 5 tests, including executable permission and hardware-command rejection | ROS test output in `ros-colcon-test-final.log` (`vehicle_bringup` contract test) |
| Offline Preview visible GUI | BLOCKED by the container X server refusing display authorization | `logs/phase1-evidence/continuation-20261201/rviz-preview-gui.log` |
| Gazebo workflow `all` | FAIL — `headless`, `dynamic_obstacle`, and `warehouse` passed; `mecanum_challenges` and `frontier_exploration` failed | `logs/phase1-evidence/continuation-20261201/gazebo-all-final-3e5e0db/acceptance-summary.tsv` |
| Corner repeat | PASS — both goals succeeded (0.051 m and 0.013 m final error), zero collision samples | `logs/phase1-evidence/continuation-20261201/corner-repeat-final-3e5e0db/workflow.log` |
| Docking repeat | PASS standalone — goal succeeded (0.035 m final error), zero collision samples; its goal failed in the full `all` sequence | `logs/phase1-evidence/continuation-20261201/docking-repeat-final-3e5e0db/workflow.log`, and `gazebo-all-final-3e5e0db/docking-goal.log` |
| Frontier repeat | FAIL — Auto Mapping was accepted, then the selector blocked before its first goal | `logs/phase1-evidence/continuation-20261201/frontier-repeat2-final-3e5e0db/frontier-exploration.acceptance.log` |

An initial colcon test invocation ran without sourcing `ros2_ws/install/setup.bash` and recorded 25 import errors and 2 failures; direct host-side gateway checks likewise lacked ROS message packages. Those attempts are preserved but are not the reported results. The complete rerun sourced both ROS Jazzy and the workspace overlay and passed all 945 tests; the focused gateway rerun in that environment passed all 74 tests. The dashboard production build also emitted Vite's non-fatal large-chunk warning (the RobotModel3DScene bundle is about 892 kB minified).

The Gazebo `all` workflow used the repository's unchanged acceptance thresholds, `CONTROLLER_TIMEOUT=180`, `ROS_DOMAIN_ID=120`, and localhost-only discovery. Its headless mapping and localization goals finished with 0.142 m and 0.009 m error; Dynamic Obstacle finished with 0.146 m error, 1.647 m closest approach, and zero collision samples. Warehouse phases 0°, 120°, and 240° all passed with final goal errors 0.205 m, 0.180 m, and 0.200 m. Slalom passed with 0.070 m error. Corner passed both goals with 0.024 m and 0.013 m error. Docking returned Nav2 status 6 in `all` after a progress failure, but passed when repeated standalone. Keep the workflow result as FAIL; the standalone Docking result does not overwrite it.

Frontier was repeated twice standalone on the same revision. The first run stopped on a stale scan because the map-to-LiDAR lookup requested 6.800 s while the newest TF was 6.780 s. The second run reached the selector and reported `no reachable safe frontier viewpoint remains`, with zero distinct goals. At that decision, the map had 1,022 free cells and 2.5625 m² of known area, while the start cell had 0.065 m conservative clearance. The configured required clearance is approximately 0.495 m: the robot's circumscribed footprint, the 0.02 m Nav2 footprint padding, and the existing 0.15 m goal tolerance are all retained. The filtered scan had 240/360 valid rays and no rear-left or rear-right rays; the raw scan had 45 valid rays in each of those sectors. The observed map does not provide a reachable safe viewpoint under the configured constraints. No clearance was lowered, map growth was not fabricated, and no motion into unknown space was added. An earlier bounded in-place spin did not increase coverage.

The final `all` Frontier failure itself happened during Nav2 lifecycle startup (`behavior_server/get_state` and `planner_server/get_state` requests failed), before selector evaluation. The standalone repeat provides the independent selector result. The logs retain both startup and selector failures and neither is recorded as PASS.

### Owner decisions and remaining work

1. Decide whether to leave Auto Mapping in its safe blocked state until the operator changes the environment, or approve a new bounded bootstrap design. A bootstrap design needs an explicit, verifiable known-free route and clearance criteria before implementation; the existing data do not justify motion or relaxed thresholds.
2. Re-run Frontier after that decision and require a successful goal plus the full Start/Pause/Resume/Stop, cancellation, map-saving, and configured Return Home checks.
3. Investigate the intermittent Nav2 lifecycle startup and the Docking progress failure in the full `all` run, then rerun `all` on one revision until every required scenario passes.
4. Recheck the visible Offline Preview on a desktop/container with valid X server authorization. The isolated launch started its mock and `robot_state_publisher`; RViz could not connect to display `:0`. The static contract passed, but the GUI appearance was not visually accepted.
5. Hardware acceptance remains outstanding and requires separate owner authorization and a controlled test plan; no physical robot was accessed in this continuation.

Status: **INCOMPLETE**. Frontier remains blocked, the full Gazebo `all` workflow is not green, and the visible RViz GUI could not be checked. Detailed continuation logs are preserved locally under `logs/phase1-evidence/continuation-20261201/`; that directory is ignored by Git and is not part of the branch push.

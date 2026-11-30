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

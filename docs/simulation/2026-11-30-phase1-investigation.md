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

# Mecanum conveyor warehouse demo

The Gazebo vehicle now has a fixed conveyor deck, four support posts, visible
mecanum roller geometry, and a rear elevated LiDAR. The conveyor is a static
collision and mass element in this revision: it does not transport cargo and
does not expose motor topics.

## Run

From Ubuntu 24.04 / WSL after a build:

```bash
source /opt/ros/jazzy/setup.bash
cd /mnt/c/Users/NITRO/.codex/worktrees/7a04/mecanum-autonomous-robot/ros2_ws
source install/setup.bash
ros2 launch vehicle_bringup bringup.launch.py slam:=true nav2:=true rviz:=false
```

For the rendered Gazebo view, omit `headless:=true` (WSLg or another display
server is required). The default `test_world.sdf` is a warehouse room: static
shelves form a wide aisle and 90-degree end-cap turn, with existing static
obstacles. `test_world_dynamic.sdf` has identical static geometry plus the
moving occupancy obstacle.

Run acceptance checks with:

```bash
bash scripts/test/acceptance_headless.sh
bash scripts/test/acceptance_dynamic_obstacle.sh
```

The movement checker samples `/ground_truth/odom` only as an independent
Gazebo measurement. Nav2 receives wheel odometry, TF, laser scan, SLAM or
AMCL, and costmaps; it is never fed ground truth.

## Simulation estimates requiring physical measurement

`config/robot/robot_params.yaml` currently estimates a 0.72 m × 0.34 m ×
0.10 m conveyor, 0.50 kg unloaded deck mass, 0.42 m × 0.28 m half-footprint, and LiDAR
at (-0.32, 0, 0.38) m relative to `base_link`. These choices are only for the
simulation model, based on the visual reference. Their corresponding fields
in `robot_params_real.yaml` are deliberately still `0.0` sentinels and must be
measured on the assembled vehicle before a hardware deployment.

## Artifacts

The static map is generated deterministically from `test_world.sdf` by
`tools/data_analysis/generate_map_from_world.py`; regenerate it whenever static
collision geometry changes. Capture Gazebo video or screenshots only from an
interactive GUI run and label them as simulation evidence, not hardware
validation.

## Validation record (2026-09-16, Ubuntu-24.04 WSL)

| Check | Result | Evidence |
| --- | --- | --- |
| Build selected simulation packages | pass | `colcon build --symlink-install --packages-select vehicle_description vehicle_control vehicle_navigation vehicle_simulation` |
| ROS test suite | pass | 160 tests, 0 errors/failures, 1 skipped |
| Xacro, map regeneration and shell syntax | pass | expanded URDF and deterministic PGM comparison |
| Clean runtime probe | pass | `runtime-probe-20260916T150634Z-314.log`: `/clock`, `/scan` in Gazebo transport and ROS, `/odom`, joint feedback and TF observed |
| A/B drivetrain diagnosis | pass | Baseline commit passed all six cases; new collision/visual geometry with 0.001 kg deck also passed; the unmeasured 3.50 kg deck estimate alone saturated traction |
| Headless drivetrain acceptance | pass (candidate run 1) | Runtime and all six Gazebo-ground-truth motion cases passed after setting the explicitly estimated unloaded deck mass to 0.50 kg |
| Static and dynamic Nav2 five-run acceptance | not run to completion | depends on a stable headless drivetrain run; do not treat as passed |
| Gazebo visual screenshot/video | not captured | current WSL execution used server-only mode; interactive WSLg session is required |

The runner waits up to 20 s for the first software-rendered scan. A zero-speed
teleop priming publisher was tested and removed: the clean probe proved
odometry publishes without it, while the extra Fast DDS process made the
shared-memory transport less reliable. Interrupted runs previously leaked a
Gazebo child and contaminated later ROS graphs; cleanup now targets only the
dedicated launch process group. Re-run both acceptance scripts after resolving
the measured drivetrain traction failure and retain the resulting logs before
claiming the 5/5 navigation criterion.

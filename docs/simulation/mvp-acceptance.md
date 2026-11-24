# Simulation MVP acceptance

## Preconditions

Run on Ubuntu 24.04 with ROS 2 Jazzy and the ROS-vendor Gazebo Harmonic
packages installed by `scripts/setup/setup_ubuntu_jazzy.sh`. Source both
`/opt/ros/jazzy/setup.bash` and `ros2_ws/install/setup.bash`.

The acceptance runner uses server-only Gazebo and software OpenGL. RViz is a
developer visualization, not a CI dependency. WSLg is therefore optional for
the acceptance path; it is needed only when opening the Gazebo or RViz GUI from
WSL.

Run the ROS build, package tests, and headless acceptance locally from the
workspace. Use a separate `CI_LOG_DIR` per run to retain launch logs per
scenario. For example, from the repository root:

```bash
CI_LOG_DIR="$PWD/logs/acceptance/static-1" bash scripts/test/acceptance_headless.sh
CI_LOG_DIR="$PWD/logs/acceptance/dynamic-1" bash scripts/test/acceptance_dynamic_obstacle.sh
CI_LOG_DIR="$PWD/logs/acceptance/warehouse" bash scripts/test/acceptance_warehouse.sh
CI_LOG_DIR="$PWD/logs/acceptance/challenge" bash scripts/test/acceptance_challenge_worlds.sh
```

The default mecanum simulation uses `Omni`. For an A/B run, select
`nav_motion_model:=DiffDrive` or `nav_motion_model:=Omni` with the same world,
start pose and goal. The selection applies to MPPI and the
velocity smoother together. Warehouse acceptance uses `DiffDrive` and AMCL
with a static map generated from the SDF. Live LiDAR feeds the costmaps and
the cart-yield decision. The three challenge worlds use `Omni` and online SLAM.

The `vehicle_bringup/drivetrain.launch.py` wrapper is the simulation-only
drivetrain entry point used by the motion acceptance checks. The top-level
`vehicle_bringup/bringup.launch.py` defaults to `sim:=true`; setting
`sim:=false` skips Gazebo and its spawners and emits a warning because the real
drivetrain bridge is intentionally not implemented yet. That branch is a
Phase 1 placeholder, not a hardware launch.

## Matrix

| Area | Check | Pass condition |
| --- | --- | --- |
| Build | `colcon build --symlink-install` | exits 0 |
| Package tests | `colcon test` and `colcon test-result` | all tests pass |
| Drivetrain runtime | `validate_mecanum_runtime.sh` | both controllers, `/scan`, `/odom`, `/joint_states`, `/tf` and data present |
| Drivetrain motion | `validate_mecanum_motion.sh` | six cases pass in stamped Gazebo time windows, with wheel odometry cross-check |
| Mapping | `validate_map_tf.py --min-width 50 --min-height 50` | `/map` built from live scans (at least 50 × 50 cells from the simulated 6 m LDS02RR) and all four TF edges exist |
| Mapping navigation | `validate_nav_goal.py --goal-x 2.8 --goal-y 1.0` | action SUCCEEDED within 120 s, error ≤ 0.35 m, no chassis collision envelope entry |
| Localization restart | launch with `slam:=false map:=demo_map.yaml` | map server and AMCL activate; TF is unambiguous |
| Localization navigation | `validate_nav_goal.py --goal-x -2.0 --goal-y -2.0` | action SUCCEEDED within 120 s, error ≤ 0.35 m, no chassis collision envelope entry |
| Arbitration | `validate_twist_mux.py` | teleop overrides, timeout returns to navigation, only `/twist_mux` publishes `/cmd_vel` |
| Warehouse crossing | `acceptance_warehouse.sh` | delivery completes across three cart phases with positive ground-truth clearance |
| Challenge worlds | `acceptance_challenge_worlds.sh` | slalom, right-angle aisle and docking complete with valid map/TF and clear collision envelope |
| Shutdown | Ctrl-C after each run | launch returns and no duplicate lifecycle/TF owners remain |

The checked-in map is generated from the same room bounds and static obstacles
as `vehicle_simulation/worlds/test_world.sdf`. The navigation validator also
samples `/ground_truth/odom` and checks the oriented chassis envelope against
those bounds, so an apparently successful action that drives through an
obstacle is rejected.

## Failure interpretation

The readiness gate reports each unmet condition and exits nonzero at its
deadline. A localization launch without `map:=...`, or with a missing YAML or
image, fails before simulator processes are started. A Nav2 goal failure should
be diagnosed from the corresponding launch log under `CI_LOG_DIR` (default `logs/ci/`), especially the
controller, costmap, AMCL and readiness-gate logs.

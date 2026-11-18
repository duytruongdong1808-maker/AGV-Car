# Simulation MVP acceptance

## Preconditions

Run on Ubuntu 24.04 with ROS 2 Jazzy and the ROS-vendor Gazebo Harmonic
packages installed by `scripts/setup/setup_ubuntu_jazzy.sh`. Source both
`/opt/ros/jazzy/setup.bash` and `ros2_ws/install/setup.bash`.

The acceptance runner uses server-only Gazebo and software OpenGL. RViz is a
developer visualization, not a CI dependency. WSLg is therefore optional for
the acceptance path; it is needed only when opening the Gazebo or RViz GUI from
WSL.

The standard push and pull-request CI job builds and tests the ROS workspace.
The full headless acceptance matrix below runs only from a manual
`workflow_dispatch` invocation of the `simulation-acceptance` job; the
moving-obstacle scenario is a separate manual `dynamic-obstacle-acceptance`
job.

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
| Drivetrain motion | `validate_mecanum_motion.sh` | six cases pass against Gazebo ground truth |
| Mapping | `validate_map_tf.py --min-width 50 --min-height 50` | `/map` built from live scans (at least 50 × 50 cells: the simulated LDS02RR reaches 6 m, so the stationary start pose sees ~62 × 63 cells) and all four TF edges exist |
| Mapping navigation | `validate_nav_goal.py --goal-x 2.8 --goal-y 1.0` | action SUCCEEDED within 120 s, error ≤ 0.35 m, no chassis collision envelope entry |
| Localization restart | launch with `slam:=false map:=demo_map.yaml` | map server and AMCL activate; TF is unambiguous |
| Localization navigation | `validate_nav_goal.py --goal-x -2.0 --goal-y -2.0` | action SUCCEEDED within 120 s, error ≤ 0.35 m, no chassis collision envelope entry |
| Arbitration | `validate_twist_mux.py` | teleop overrides, timeout returns to navigation, only `/twist_mux` publishes `/cmd_vel` |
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
be diagnosed from the corresponding CI log under `logs/ci/`, especially the
controller, costmap, AMCL and readiness-gate logs.

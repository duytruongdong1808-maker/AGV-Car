# Repository scripts

Scripts are grouped by the operation they perform. Run them from the repository
root unless a command says otherwise.

## Setup

- `setup/install_wsl_ubuntu.ps1` installs or reuses Ubuntu 24.04 on WSL 2.
- `setup/setup_ubuntu_jazzy.sh` installs ROS 2 Jazzy, Gazebo Harmonic, Nav2,
  SLAM Toolbox, and the workspace dependencies on Ubuntu 24.04.

The PowerShell installer has mock-state coverage in
`tests/setup/test_install_wsl_ubuntu.ps1`.

## Dashboard

- `dashboard/start_gateway.sh` starts the ROS dashboard gateway after the ROS
  environment and workspace have been sourced.

The browser dashboard itself is the nested checkout in `dashboard/`; its
development commands are documented in `dashboard/README.md`.

## Simulation and acceptance

- `test/acceptance_headless.sh` runs the complete static-world drivetrain,
  mapping, localization, navigation, and command-mux acceptance flow.
- `test/acceptance_dynamic_obstacle.sh` runs the moving-obstacle scenario.
- `test/acceptance_warehouse.sh` exercises yielding at the warehouse crossing.
- `test/acceptance_challenge_worlds.sh` covers slalom, a right-angle aisle, and docking.
- `test/validate_*.sh` and `test/validate_*.py` are focused validators used by
  the acceptance runners.
- `test/run_*_series.sh` repeats a scenario and records comparable results.
- `test/probe_runtime_stack.sh` captures ROS graph and runtime diagnostics.

These scripts require Ubuntu 24.04 with ROS 2 Jazzy and a built `ros2_ws`.
Run simulation acceptance locally. See the [simulation acceptance matrix](../docs/simulation/mvp-acceptance.md).

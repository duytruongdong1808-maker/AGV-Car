# Repository Guidelines

## Project Structure & Module Organization

The ROS 2 Jazzy workspace lives in `ros2_ws/`; each package is under `ros2_ws/src/vehicle_*`, with launch, config, and package-local `test/` directories. ESP32-S3 code is in `firmware/esp32_mecanum_controller/`, split into `src/`, reusable headers under `lib/`, and GoogleTest cases under `test/`. The Next.js/React control UI is in `dashboard/`. Shared robot parameters belong in `config/robot/`; documentation, setup utilities, acceptance scripts, and analysis tools live in `docs/`, `scripts/`, and `tools/`. Treat maps, worlds, RViz files, and YAML as versioned runtime assets.

## Build, Test, and Development Commands

- `cd ros2_ws && colcon build --symlink-install`: build all ROS packages. Source `/opt/ros/jazzy/setup.bash` first, then `install/setup.bash` before launching.
- `cd ros2_ws && colcon test --event-handlers console_direct+ && colcon test-result --verbose`: run ROS unit and integration tests.
- `bash scripts/test/acceptance_headless.sh`: exercise drivetrain, mapping, localization, and command multiplexing in headless Gazebo.
- `cd firmware/esp32_mecanum_controller && pio test -e native`: run host-side C++ tests. Use `pio run -e s3_serial` for the hardware build.
- `cd dashboard && npm ci && npm run dev`: install locked dependencies and start the UI. Run `npm run lint` and `npm run build` before submission.

## Coding Style & Naming Conventions

Follow existing language conventions: four spaces and `snake_case` for Python; four spaces, C++17, and `PascalCase` types for firmware; two spaces, double quotes, and `PascalCase` React components for TypeScript. Use ROS package/topic/frame names in lowercase `snake_case`. Keep launch files named `*.launch.py` and tests named `test_*.py` or `test_*.cpp`. Do not hand-edit generated firmware configuration; change `config/robot/*.yaml` and use the existing generator.

## Testing Guidelines

Add tests beside the affected package or subsystem. ROS tests use pytest/ament, firmware tests use GoogleTest through PlatformIO, and PowerShell setup tests live in `tests/setup/`. No numeric coverage threshold is enforced; cover safety limits, coordinate transforms, and failure paths. Run the narrowest relevant suite, then the full subsystem checks above. Use acceptance tests for changes affecting motion, navigation, TF, maps, or launch wiring.

## Commit & Pull Request Guidelines

History follows Conventional Commits, for example `feat(firmware): add probe tooling`, `fix(test): wait for drivetrain topics`, and `test(sim): cover obstacle avoidance`. Keep commits focused and use an optional subsystem scope. Pull requests should explain behavior and validation, link issues when applicable, and call out hardware-only assumptions. Include screenshots for dashboard changes and attach relevant logs for simulation failures; never commit secrets, build outputs, `.pio/`, or `ros2_ws/{build,install,log}/`.

# vehicle_control

Simulator-independent ROS 2 control configuration for the four-wheel mecanum
drivetrain.

The package does not own Gazebo or physical ESP32 transport. Its role is to
define the mecanum `ros2_control` controller configuration in one place so the
same controller contract can be reused by different hardware backends.

## Source of truth

Robot geometry is shared from:

```text
config/robot/robot_params.yaml
```

The package deliberately does not duplicate wheel radius or wheel-base values.
During CMake configuration,
`cmake/generate_controller_config.py` renders
`config/mecanum_controllers.yaml.in` into the installed
`mecanum_controllers.yaml`.

This keeps the URDF, controller configuration and generated firmware geometry
from drifting independently.

## Controller configuration

The generated configuration starts:

- `joint_state_broadcaster`
- `mecanum_drive_controller`

The four controller joints are:

```text
front_left_wheel_joint
front_right_wheel_joint
rear_left_wheel_joint
rear_right_wheel_joint
```

The mecanum controller uses:

- `base_frame_id: base_footprint`
- `odom_frame_id: odom`
- odometry TF enabled
- reference timeout: 0.5 s

Its command reference is consumed through:

```text
/mecanum_drive_controller/reference
```

The top-level `vehicle_bringup` package converts the canonical
`/cmd_vel` command into the stamped controller reference.

## Build

From `ros2_ws`:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select vehicle_control
source install/setup.bash
```

If `config/robot/robot_params.yaml` changes, rebuild this package so the
generated controller YAML is refreshed.

## Tests

```bash
colcon test --packages-select vehicle_control
colcon test-result --verbose
```

The package tests validate shared robot parameters and generated controller
configuration assumptions.

## Real hardware status

This configuration is intentionally backend-independent, but the repository
does not yet contain the finished ROS-to-ESP32 physical hardware bridge.
Therefore successful controller configuration in simulation must not be
interpreted as completed real-vehicle integration.

See the root `README.md` and
`docs/hardware/orc-k2-bringup-checklist.md` for the current integration
boundary.

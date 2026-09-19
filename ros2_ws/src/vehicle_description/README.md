# vehicle_description

Robot description assets for the mecanum vehicle. The package installs the
Xacro model in `urdf/` and the repository-wide robot parameters at
`config/robot/robot_params.yaml` so Xacro can resolve them from the installed
package share directory.

The description contains the simulated `gz_ros2_control` hardware plugin; it
is not a ROS-to-ESP32 hardware bridge.

## Build and test

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select vehicle_description
source install/setup.bash
colcon test --packages-select vehicle_description
colcon test-result --verbose
```

When `config/robot/robot_params.yaml` changes, rebuild this package so the
installed parameter copy is refreshed.

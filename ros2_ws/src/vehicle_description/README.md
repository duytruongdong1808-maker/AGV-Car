# vehicle_description

Robot description assets for the mecanum vehicle. The package installs the
Xacro model in `urdf/` and the repository-wide robot parameters at
`config/robot/robot_params.yaml` so Xacro can resolve them from the installed
package share directory.

The description contains the simulated `gz_ros2_control` hardware plugin; it
is not a ROS-to-ESP32 hardware bridge.

Each mecanum wheel has a driven hub and sixteen passive capsule-shaped rubber
rollers on continuous joints inclined 45 degrees to the wheel axle. Opposite
diagonals share handedness. Only the rollers contact the floor; the hub collision
is smaller than the tire envelope. Roller friction is isotropic, with sideways
motion produced by the passive joints instead of an anisotropic tire contact.
The hub and rollers together retain the configured mass of each wheel.
Roller count and radius are simulation estimates in
`config/robot/mecanum_wheels.yaml`, installed beside `robot_params.yaml`.

`gz_ros2_control` exports roller position and velocity as state-only interfaces
so the joint-state broadcaster and RViz show their physical motion. Nav2's
`Omni` motion model remains appropriate for this mecanum drivetrain.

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

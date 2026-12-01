# vehicle_description

Robot description assets for the mecanum vehicle. The package installs the
Xacro model in `urdf/` and the repository-wide robot parameters at
`config/robot/robot_params.yaml` so Xacro can resolve them from the installed
package share directory.

The description contains the simulated `gz_ros2_control` hardware plugin; it
is not a ROS-to-ESP32 hardware bridge.

The ORC K2 model uses 15 world-frame Fusion STL visuals; see
[`meshes/orc_k2/README.md`](meshes/orc_k2/README.md) for units, origins,
filenames and regeneration instructions. Meshes are supplied separately.
Chassis and conveyor collisions are boxes, the LiDAR collision is a cylinder,
and conveyor supports have no separate collision links. Box/cylinder inertias
use the simulation mass estimates in `robot_params.yaml`.

The simulation exposes an idealized Gazebo IMU at `imu_link`, provisionally
aligned with `base_link` at the chassis origin. The physical IMU mount, bias,
noise, and orientation have not been measured; the model does not claim those
values. See the `vehicle_simulation` README for the sensor-derived odometry
path and its remaining encoder-resolution limitation.

`base_link` is the chassis plate centre, 0.035 m above `base_footprint`.
Wheel centres are at (+/-0.085, +/-0.120, 0.030) m. The LDS02RR optical
scan plane is at (0.190, 0, 0.1005) m in `base_footprint`, below the belt.
The gpu_lidar publishes 360 rays from 0 through 359 degrees at 5 Hz, with
0.05..6.0 m range and 0.01 m Gaussian noise. The orange support cross-bars
should appear in the two rear sectors of `/scan_raw`; the front 180 degrees
should be clear of robot surfaces. `vehicle_lidar footprint_filter` publishes
`/scan` with returns inside the footprint set to NaN, so SLAM and Nav2 never
see the bars. Validate a stationary scan with
`scripts/test/validate_lidar_self_scan.py` after launching the drivetrain.

Each wheel retains a cylindrical contact body and the existing anisotropic
`mecanum_surface` friction model. Wheel/controller tuning and Nav2/SLAM
retuning are deferred to subsequent tasks.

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

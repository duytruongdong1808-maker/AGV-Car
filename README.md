# Mecanum autonomous robot simulation

Ubuntu 24.04, ROS 2 Jazzy and Gazebo Harmonic. The drivetrain is holonomic: Nav2/teleop publish `Twist` to `/cmd_vel`; a small adapter publishes the Jazzy `TwistStamped` reference required by `mecanum_drive_controller`.

## Install and build
```bash
sudo apt update
sudo apt install ros-jazzy-gz-ros2-control ros-jazzy-ros-gz ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-teleop-twist-keyboard
cd ~/mecanum-autonomous-robot/ros2_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Run and test
```bash
ros2 launch vehicle_bringup sim.launch.py
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
Test forward/reverse with `i`/`,`, strafe with `j`/`l`, and rotate with `u`/`o`. The world contains a static obstacle. Controller checks: `ros2 control list_controllers` and `ros2 control list_hardware_interfaces`.

For SLAM, launch `slam_toolbox online_async_launch.py slam_params_file:=.../vehicle_localization/config/slam.yaml`; save with `ros2 run nav2_map_server map_saver_cli -f ../src/vehicle_navigation/maps/demo`. Nav2 requires its installed Jazzy bringup and the holonomic parameter file in `vehicle_navigation/config`.

TF ownership: controller publishes `odom -> base_footprint`; robot_state_publisher publishes base/sensor/wheel frames; SLAM or AMCL publishes `map -> odom`.

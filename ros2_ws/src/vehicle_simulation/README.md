# vehicle_simulation

Gazebo Harmonic assets and startup for the mecanum simulation. `sim.launch.py`
starts the selected world, renders the robot Xacro through
`vehicle_description`, spawns it, bridges `/clock`, `/scan`, and
`/ground_truth/odom`, and activates the simulated joint-state and mecanum
controllers.

The package owns simulation only. It does not start SLAM, AMCL, Nav2, teleop
arbitration, or a physical ROS-to-ESP32 bridge.

## Launch

```bash
ros2 launch vehicle_simulation sim.launch.py headless:=true
```

`world` defaults to `worlds/test_world.sdf`; set `headless:=false` to include
the Gazebo GUI. Use `vehicle_bringup` for the supported end-to-end stack.

## Build

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select vehicle_simulation
```

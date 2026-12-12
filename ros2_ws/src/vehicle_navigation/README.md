# vehicle_navigation

Nav2 assets for the mecanum simulation: `nav2_mecanum.yaml`, the checked-in
demo map, and the RViz configuration. `navigation.launch.py` starts Nav2's
navigation servers only. SLAM Toolbox supplies the live map. Gazebo and command arbitration belong to other packages.

The launch file reads the installed shared robot parameters and injects the
resulting footprint plus a typed `use_sim_time` value into the Nav2 parameter
tree. The demo map is aligned with `vehicle_simulation/worlds/test_world.sdf`.

## Build and test

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select vehicle_navigation
source install/setup.bash
colcon test --packages-select vehicle_navigation
colcon test-result --verbose
```

Use `vehicle_bringup` for the supported end-to-end mapping or localization
launch modes.

# vehicle_localization

SLAM and map-based localization launch package. `slam.launch.py` starts SLAM
Toolbox for mapping; `localization.launch.py` starts Nav2 map server and AMCL
for an existing map. It owns neither Nav2 navigation nor Gazebo startup.

`localization.launch.py` requires an absolute or resolvable `map:=...` YAML
path. Both launch files default to `use_sim_time:=true`; the launch layer
rewrites that parameter as a typed boolean in the relevant configuration.

## Launch

```bash
ros2 launch vehicle_localization slam.launch.py
ros2 launch vehicle_localization localization.launch.py \
  map:=/absolute/path/to/map.yaml
```

For the complete supported stack, use `vehicle_bringup`; it selects exactly
one of SLAM and AMCL so only one node publishes `map -> odom`.

Live mapping stamps `map -> odom` from the ROS clock (`restamp_tf: true`) with
the upstream 0.5 s transform margin. This covers the measured 0.35 s simulation
pause in TF publication when WSL adjusts its host clock backwards. It is a
workaround for the distro SLAM publisher's system-clock timer; sensor timestamps
and wheel odometry still use the simulation clock. Larger host-clock jumps can
still interrupt mapping navigation; map-based AMCL localization is the tested
preview mode on this WSL machine.

## Build

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select vehicle_localization
```

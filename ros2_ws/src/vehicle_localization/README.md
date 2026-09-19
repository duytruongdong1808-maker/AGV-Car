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

## Build

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select vehicle_localization
```

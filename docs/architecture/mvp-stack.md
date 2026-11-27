# MVP stack and ownership

```text
Gazebo Harmonic
  ├─ /clock, /scan, /ground_truth/odom  <- ros_gz_bridge
  ├─ robot_description                  <- xacro + robot_state_publisher
  └─ gz_ros2_control                    -> controller_manager
                                             ├─ joint_state_broadcaster
                                             └─ mecanum_drive_controller

slam_toolbox (mapping) OR map_server + AMCL (localization)
  └─ map -> odom

Nav2
  controller_server -> cmd_vel_nav -> velocity_smoother
    -> collision_monitor -> /cmd_vel_navigation

teleop -> /cmd_vel_teleop
                    \
                     twist_mux -> /cmd_vel -> TwistStamped adapter -> controller

PS4 controller -> ESP32 firmware -> Motor Driver V2
```

Real robot (`robot_mapping.launch.py drive:=true nav2:=true`, wall time):

```text
ESP32 ──TCP 8770──▶ radar ─▶ scan_node ─▶ footprint_filter ─▶ /scan ─▶ slam_toolbox (map -> odom)
ESP32 ──HTTP /status──▶ odom_node ─▶ /robot/hardware_status (health only)
ESP32 ◀─UDP 8771, HMAC─▶ drive_bridge ─▶ /odom, odom -> base_footprint, /robot/drive_state
Dashboard/RViz goals -> return_home action proxy -> Nav2
Nav2 -> velocity_smoother -> return_home gate -> collision_monitor -> /cmd_vel_navigation
gateway (dashboard) -> /cmd_vel_dashboard
teleop -> /cmd_vel_teleop
                    \
                     twist_mux -> /cmd_vel -> drive_bridge -> ESP32 remote lease -> Motor Driver V2
PS4 controller -> ESP32 firmware (Manual: takeover; Auto: Cross stops + disarms)
```

The top-level launch starts the simulator and command path immediately, then
holds Nav2 behind `readiness_gate.py`. The gate waits on live controller state,
sensor data, the static and dynamic TF edges, and a usable map. Localization
also waits for AMCL to be active and periodically sends the configured initial
pose before accepting `map -> odom`.

Only one of SLAM or AMCL is launched in a run. This avoids two authorities for
`map -> odom`. Gazebo ground truth is bridged solely for tests and never feeds
Nav2.

The real-robot Map page lists saved YAML maps from the configured map folder.
Loading is a Localization-only operation that requires Manual mode, a fresh
linked and disarmed drive, and settled navigation. The gateway checks the
MapServer response and waits for a matching fresh `/map` receipt before
reporting success. It invalidates the old Home pose after any successful load,
including a load whose map topic fails to confirm. An operator supplies the
initial pose and uncertainty; the software does not guess them. After fresh
localization, the operator sets Home again. Mapping and Localization are
separate launch topologies and require stopping and relaunching the bringup to
switch, so two `map -> odom` authorities never overlap.

## Scope boundary

The physical ORC K2 firmware lives in `firmware/esp32_mecanum_controller` and
owns every motor decision: PS4 teleoperation, interlocks, and the remote lease
that accepts ROS commands from `drive_bridge` over the authenticated UDP drive
link. ROS only proposes velocities; the ESP32 arms only on request after a fresh
zero command, stops after 200 ms and disarms after 1 s without commands, yields
to PS4 activity in Manual and clamps remote speed (0.35 m/s, 1.20 rad/s).
In Auto, sticks, buttons, triggers and Circle are ignored except a fresh
release-then-press of Cross (✕): stop + disarm (`ps4_estop`). PS4 can drive
again immediately afterward; Cross is not a latched E-stop
(`firmware/esp32_mecanum_controller/lib/teleop/remote_lease.h`,
`firmware/esp32_mecanum_controller/lib/control_loop/runtime_controller.h`,
`firmware/esp32_mecanum_controller/src/lidar_io/lidar_runtime.cpp`). The
contract is in
[`docs/superpowers/specs/2026-11-18-ros-wifi-drive-design.md`](../superpowers/specs/2026-11-18-ros-wifi-drive-design.md)
and the wire format in the plan beside it.

The firmware also holds remote motion that would enter a LiDAR return within
0.25–0.29 m of the footprint, depending on speed (`proximity_stop`). It stops
Auto and return home on a low 2S pack and disarms remote motion on a critical
one (`battery_low`). CMD flag bit 1 applies the Auto odometry check to return home. Nav2's
MPPI prefers forward travel and penalises travel into the LiDAR's blind rear
sectors (`vehicle_mppi_critics/VisibilityCritic`). With a saved map, the global
costmap covers the whole map, and `localization_guard` cancels goals while AMCL
is uncertain. Details: [`docs/hardware/drive-tuning.md`](../hardware/drive-tuning.md).

## Simulation clock ownership

In simulation, the launch system passes `use_sim_time` to Nav2, slam_toolbox,
AMCL, map_server, twist_mux, the command adapter and robot_state_publisher;
their parameter files are rewritten at launch time so the selected value is a
typed boolean. Gazebo owns `/controller_manager`, `/joint_state_broadcaster`,
and `/mecanum_drive_controller`: gz_ros2_control creates them inside Gazebo,
outside the launch/RewrittenYaml path, and forces its embedded controller
manager to use simulation time. A wall-clock controller while Gazebo advances
simulation time would corrupt odometry, so `use_sim_time:=false` with Gazebo
running is not a meaningful supported architecture.

With `sim:=false`, `bringup.launch.py` starts no Gazebo and no hardware nodes.
The real robot runs from `robot_mapping.launch.py` instead, entirely on wall
time: the firmware owns its own clock, `drive_bridge` stamps odometry at
receipt, and the return-home supervisor and gateway run with
`use_sim_time:=false`.

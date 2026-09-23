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

Dashboard camera -> mode-gated Wi-Fi gesture lease -> ESP32 firmware -> Motor Driver V2
```

The top-level launch starts the simulator and command path immediately, then
holds Nav2 behind `readiness_gate.py`. The gate waits on live controller state,
sensor data, the static and dynamic TF edges, and a usable map. Localization
also waits for AMCL to be active and periodically sends the configured initial
pose before accepting `map -> odom`.

Only one of SLAM or AMCL is launched in a run. This avoids two authorities for
`map -> odom`. Gazebo ground truth is bridged solely for tests and never feeds
Nav2.

## Scope boundary

The ROS workspace is a physics and navigation MVP, not a hardware abstraction
layer. The physical ORC K2 firmware lives separately in
`firmware/esp32_mecanum_controller` and owns PS4 teleoperation, status
telemetry, and the dashboard's mode-gated low-speed gesture demo. That demo
starts in PS4 mode, switches to Camera explicitly, uses a 500 ms command lease,
and yields to a live PS4 connection. The direct Wi-Fi demo does not bridge ROS `/cmd_vel` to
the physical drivetrain; a general ROS-to-ESP32 transport remains roadmap work.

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

With `sim:=false`, Gazebo and its three control nodes are absent. This is an
explicit Phase 1 placeholder: it does not start a ROS hardware node or bridge
commands and telemetry to the ESP32. The physical firmware owns its own clock;
a ROS transport and safety contract are required before a real-hardware launch
can replace the Gazebo controller stack.

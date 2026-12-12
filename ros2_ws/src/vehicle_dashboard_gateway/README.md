# vehicle_dashboard_gateway

ROS 2 operator gateway for the mecanum robot. It publishes operator state and
handles validated commands through the shared ROS services used by RViz.
The browser dashboard and its HTTP/WebSocket server are not present in this
checkout. Browser-specific descriptions later in this document are historical.

## Security boundary

The ROS graph exposes gateway policy through `vehicle_operator_interfaces`
services. The claim service returns a random
lease token to the claiming ROS client, and the state topic never publishes
that token. ROS 2 Security is not configured here, so any participant in the
robot's ROS domain can request an unowned lease or deny service by claiming
first. This is a local operator-control API, not a network authentication
boundary. Authenticated UDP and the ESP32 lease/watchdog remain the final drive
safety boundary.

## ROS inputs

The gateway currently consumes data from:

- `/map`
- `/scan`
- `/odom`
- `/joint_states`
- TF, including `map -> base_footprint`
- `/clock`
- controller-manager state
- AMCL lifecycle state
- Nav2 `/navigate_to_pose`
- robot mode only: `/robot/hardware_status` and `/robot/drive_state`

The browser snapshot contains pose, velocity, occupancy map, LiDAR points,
health state and navigation state. In robot mode the gateway also sends, every
0.2 s and even before a map exists, `hardware_status` (cleared 1.5 s after the
last sample), `drive_state` (cleared after 1 s, merged with return-home state)
and `lidar_motor` messages, and publishes `/robot/operator_present` at 5 Hz.
Drive state uses JSON version 2 with the robot's `auto_locked` flag, plus
`returning_home`, `home` and the gateway's requested `drive_mode` (`manual` or
`auto`). The gateway publishes the requested mode as a transient-local, depth-1
`std_msgs/Bool` on `/robot/drive/auto`, starting with false.

## Shared operator ROS API

`vehicle_dashboard_gateway` is the sole command, ownership, and mission
authority. Its interface package provides:

- `/robot/operator/claim` (`ClaimOperator`): request exclusive control with a
  client ID; a successful reply contains the lease token.
- `/robot/operator/renew` (`RenewOperator`): refresh the token's one-second
  lease. RViz clients should renew at least every 0.2 seconds.
- `/robot/operator/release` (`ReleaseOperator`): begin a handoff. The current
  owner becomes read-only immediately; the gateway stops motion, cancels the
  mission, disarms the real drive, and permits a new claim only after those
  actions settle.
- `/robot/operator/command` (`OperatorCommand`): submit existing validated
  Dashboard command JSON with the client ID and lease token. `accepted` means
  the command was queued, not that the operation completed.
- `/robot/operator/state` (`std_msgs/String`, transient-local): version-1
  `operator_state` envelope with the latest gateway status snapshot and public
  lease state. The map cell array is omitted; use `/map` and the normal RViz
  displays.
- `/robot/operator/replies` (`std_msgs/String`): version-1 `operator_reply`
  envelope with correlated `client_id`, `requestId`, `ok`, and `result` fields.

The Dashboard connection claims the lease if it is free. If RViz owns control,
the Dashboard remains read-only; its adapter supports explicit claim and
release requests without exposing the lease token to browser JavaScript. A
lost or expired owner session triggers the same fail-closed stop/cancel/disarm
sequence. A new operator must claim, explicitly arm, and issue a fresh
command; missions are never resumed automatically after session replacement.

## Dashboard commands

Supported command families include:

- teleoperation heartbeat with dead-man state (`/cmd_vel_dashboard`);
- soft stop;
- Nav2 navigation goal and cancellation;
- `set_drive_mode` with `mode: "manual" | "auto"`;
- robot mode only: `drive_arm` / `drive_disarm` (through the drive bridge),
  and `lidar_motor` start/stop
  (through the local radar bridge).

Commands are dispatched in arrival order with concurrent acknowledgements,
so STOP and Disarm are not queued behind a slow command.

Browser teleoperation is guarded by a watchdog. If heartbeats stop, a zero
velocity command is published. Losing the owner session stops, cancels, and
disarms before another client can claim; a read-only client's disconnect does
not affect the current owner. In robot mode teleop is allowed only while
`/odom`, `map -> base_footprint` and a linked `/robot/drive_state` are fresh,
so the LiDAR and SLAM must be running before the robot can be driven.
Robot-mode teleoperation also requires fresh `/scan` data (≤ 1.5 s); invalid,
stale, or untransformable scans clear displayed scan points and stop the
Dashboard watchdog. Auto mode requires a fresh scan to engage and falls back to
Manual with a zero command if scan freshness expires.

Drive mode starts in Manual. Send
`{"type":"set_drive_mode","mode":"auto","requestId":"mode-1"}` to select
Auto; command handling returns `{}` on success or `{"error":"..."}` (the
WebSocket layer sends the usual correlated acknowledgement). On the real robot,
Auto requires fresh linked and armed drive feedback, fresh LiDAR data, and no
return-home request in progress. The real Nav2 action proxy further requires
fresh hardware health, odometry, map, localization/TF, Nav2 lifecycle state,
and firmware Auto lock before admitting a goal. It cancels active goals and
publishes zero when a required input is lost. Switching to Auto clears any held
teleop command. Switching back
to Manual publishes a zero and cancels navigation while staying armed, including
goals accepted after the switch. Disarm, link loss, expired feedback, session
replacement or a new robot boot resets the requested mode to Manual.

In Auto, `teleop_heartbeat` is rejected with `teleop is disabled in Auto mode`.
In Manual, `navigate_goal` is rejected with `navigation goals need Auto mode`.
Stop and return home remain available in either mode. `robot_mode` continues
to mean `simulation` or `robot`: simulation enforces the same command gates
without needing drive-link feedback or arming, and still sends no drive-state
message.

## Live mapping and navigation

Use PS4 to build the live map in SLAM Toolbox, then take control in RViz,
select one Nav Goal, and press Start. STOP cancels the owned goal. Release
returns control to PS4. The Gateway does not run autonomous exploration,
save maps or pose graphs, or manage saved-map catalogs.

SLAM Toolbox owns `map -> odom` in mapping. Separate localization profiles
can still use the native map server and AMCL, including RViz’s native
initial-pose tool. Existing map files and simulation fixtures are unchanged.

## Launch

Build and source the workspace first:

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select vehicle_dashboard_gateway
source install/setup.bash
```

Then launch the gateway:

```bash
ros2 launch vehicle_dashboard_gateway dashboard_gateway.launch.py \
  robot_mode:=simulation \
  use_sim_time:=true
```

Launch arguments:

| Argument | Default | Meaning |
| --- | --- | --- |
| `robot_mode` | `simulation` | `simulation` or `robot` (enables the robot-only inputs and commands) |
| `use_sim_time` | `true` | Use ROS simulation clock |
| `terminal_obstacle_stop` | `false` | True requires a new goal after an obstacle stop; real-robot bringup enables it |
| `lidar_radar_url` / `lidar_radar_token` | empty | Local radar bridge for LiDAR motor control (set by `robot_mapping.launch.py`) |

RViz uses the shared operator ROS API. The standalone browser dashboard is not
part of this checkout.

## Physical-robot boundary

The gateway never talks to the robot directly. Drive commands go through
`twist_mux` to `vehicle_robot_link`'s `drive_bridge`, which owns the
authenticated UDP link; the ESP32 makes the final motion decision under its own
lease and interlocks. In practice the gateway is started by
`vehicle_bringup/launch/robot_mapping.launch.py`, which sets `robot_mode`
and the radar URL/token.

For the repository-wide architecture and current implementation status, see the
root `README.md`.

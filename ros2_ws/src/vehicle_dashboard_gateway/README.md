# vehicle_dashboard_gateway

Local HTTP/WebSocket gateway between the ROS 2 graph and the mecanum robot web
dashboard.

The gateway exposes robot state to the browser and accepts validated dashboard
commands while keeping ROS publishers, services and actions inside the ROS
node.

## Security boundary

The web server is intentionally loopback-only:

```text
127.0.0.1:8765
```

It validates the Host and Origin headers and allows only one dashboard
WebSocket client at a time. Dashboard commands are accepted only for the
current exclusive operator lease. The Dashboard adapter keeps the lease token
server-side; a read-only Dashboard cannot command a robot owned by RViz.

The ROS graph exposes the same gateway policy through
`vehicle_operator_interfaces` services. The claim service returns a random
lease token to the claiming ROS client, and the state topic never publishes
that token. ROS 2 Security is not configured here, so any participant in the
robot's ROS domain can request an unowned lease or deny service by claiming
first. This is a local operator-control API, not a network authentication
boundary. Authenticated UDP and the ESP32 lease/watchdog remain the final drive
safety boundary.

The node logs the dashboard URL (`http://127.0.0.1:8765/`) when it starts. Do
not treat this gateway as a LAN- or Internet-facing API without a separate
security design.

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
- when `explore_enabled:=true`, lifecycle state for all ten configured Nav2
  servers (`controller_server`, `smoother_server`, `planner_server`,
  `route_server`, `behavior_server`, `velocity_smoother`,
  `collision_monitor`, `bt_navigator`, `waypoint_follower`, and
  `docking_server`)
- Nav2 `/navigate_to_pose` (on the real robot this is the `return_home`
  supervisor's front end)
- robot mode only: `/map_server/load_map` and `/initialpose` in Localization
  mode for saved-map selection and operator-supplied pose estimates
- robot mode only: `/robot/hardware_status`, `/robot/drive_state`,
  `/robot/return_home_state`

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
- when `explore_enabled:=true`, supervised frontier exploration through the
  same `/navigate_to_pose` action client;
- `save_map` when the SLAM Toolbox map and pose-graph services are available;
- robot mode only: `load_map` and `set_initial_pose` when the map-operation
  safety gate permits them;
- `set_drive_mode` with `mode: "manual" | "auto"`;
- robot mode only: `drive_arm` / `drive_disarm` (through the drive bridge),
  `return_home`, `cancel_return_home`, `set_home`, `lidar_motor` start/stop
  (through the local radar bridge).

Commands are dispatched to ROS in arrival order but their acknowledgements are
awaited concurrently, so Stop and Disarm are never queued behind a slow command
such as `save_map` or `load_map` (15 s deadline; others 2 s).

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

## Supervised Auto Mapping

Auto Mapping is opt-in. Start the gateway with `explore_enabled:=true` and use
the known-space NavFn configuration (`explore:=true`) in the matching mapping
launch. Start requires Auto mode, a connected operator, fresh stamped map and
LiDAR inputs, odometry, `map -> base_footprint`, the simulation drive
controller (simulation only), and active Nav2 lifecycle servers. On a real
robot, the existing drive link must also be linked, armed, Auto locked and free
of a reported stop reason; the real-robot navigation proxy remains the final
admission authority.

Send `start_exploration`, `pause_exploration`, `resume_exploration`, and
`cancel_exploration` commands with only a `requestId`. The gateway chooses
reachable viewpoints in known free map cells,
with clearance taken from the selected robot and Nav2 profiles. Its internal
goal carries the installed exploration behavior tree; the client cannot
provide a behavior tree. Exploration owns the existing Nav2 goal lane, so a
second start and click-to-go are rejected until the goal settles. Stop, Manual,
disarm, operator loss, stale input, PS4 Manual takeover, Return Home and an
unsafe changed map invalidate the session before cancellation. A late goal
acceptance is canceled, and a rejected cancellation is retried while the
gateway retains goal ownership. Operator loss and Return Home use only the
individual goal cancel path; the existing outage Return Home policy is kept.

After each successful viewpoint, exploration waits for a newly received,
freshly stamped `/map` message before choosing another goal, even if the
occupancy content is unchanged. The MVP ends as completed when no reachable
frontier remains, blocked when no safe candidate or a bounded failure occurs,
and stopped when an operator or required input invalidates the run. This
reports reachable frontier clusters that have at least one reachable, clear
viewpoint, not complete coverage of an unknown room. The dashboard reports
elapsed time, attempted goals, known free area, the current viewpoint and this
reachable-frontier count. Pause cancels and settles the current goal before
Resume can issue another; Stop does not save or return home. Set
`explore_auto_save_on_complete:=true` to save the occupancy map and pose graph
after natural completion. A failed save is reported in the mapping status and
does not change the completed run state. `save_map` remains available as a
separate manual command in either mode when SLAM Toolbox exposes both save
services. `explore_return_home_on_complete:=true` opts into managed Return Home
in simulation and robot mode. Both require a connected operator, fresh
navigation inputs, a fresh Home pose inside known free map with footprint
clearance, and a successful Nav2 `ComputePathToPose` result. The gateway checks
each path segment against the current known-free map and submits Home through
the mission manager. Robot mode also requires a linked and armed drive with
Auto lock and the existing Return Home supervisor. Stop, Manual, disconnect,
loss of fresh navigation readiness, a changed map/Home pose or a failed path
check suppresses the request. Leave this option off until the Return Home
hardware sequence has passed. Physical exploration is unvalidated and requires
a supervising operator; Dashboard STOP and PS4 Cross are not independent
physical emergency stops.

## Saved-map manager

In robot mode, the Map page lists regular `.yaml` files from `maps_directory`
and shows their file time and size. `load_map` is available only while the
existing AMCL Localization stack is active, the gateway is in Manual, the drive
link is fresh and disarmed, navigation is settled, and no map load is already
running. The gateway resolves a catalog filename inside the configured map
folder; it does not accept an arbitrary path. Loading a map does not issue a
navigation goal. The gateway waits for the matching fresh `/map` update, and a
successful MapServer load immediately invalidates the previous Home pose even
if that map update times out.

After loading, enter the robot pose and uncertainty measured or selected by the
operator. The gateway accepts an initial pose only in known free map space with
configured footprint clearance. Wait for a fresh localization transform, then
set Home again before Return Home is available. The gateway will not fill in a
guessed pose or covariance. Verify that the chassis is physically stationary
before loading a map or publishing an initial pose; the software cannot detect
mechanical coasting.

Mapping and Localization are separate launch topologies: SLAM Toolbox owns
`map -> odom` in Mapping, while `map_server` and AMCL own it in Localization.
The dashboard reports the current mode but does not hot-swap these processes.
To change mode, stop the current bringup, then relaunch with `slam:=true` for
Mapping or with `slam:=false map:=<saved-map.yaml>` for Localization. This also
prevents two map-to-odometry publishers from running together. Real-robot map
load, localization, and Home revalidation still require supervised hardware
validation.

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
  use_sim_time:=true \
  static_directory:=/absolute/path/to/dashboard/dist
```

Launch arguments:

| Argument | Default | Meaning |
| --- | --- | --- |
| `static_directory` | empty | Built dashboard client directory |
| `robot_mode` | `simulation` | `simulation` or `robot` (enables the robot-only inputs and commands) |
| `use_sim_time` | `true` | Use ROS simulation clock |
| `maps_directory` | `~/maps` | Where `save_map` writes |
| `lidar_radar_url` / `lidar_radar_token` | empty | Local radar bridge for LiDAR motor control (set by `robot_mapping.launch.py`) |
| `explore_enabled` | `false` | Enable Gateway frontier session commands and Nav2 lifecycle readiness checks |
| `explore_auto_save_on_complete` | `false` | Save occupancy map and SLAM pose graph after natural completion; Stop/cancel never triggers a save |
| `explore_return_home_on_complete` | `false` | Check Home and a known-free path before starting the managed Return Home mission |
| `explore_behavior_tree` | installed `exploration_nav.xml` | Internal behavior tree used only for Gateway-owned exploration goals |
| `explore_clearance_m` | profile-derived when empty | Minimum candidate clearance computed from footprint, costmap padding and goal tolerance |

If no valid static directory is supplied, the ROS/WebSocket service can still
start, but static dashboard pages are unavailable.

## Dashboard client

The UI is maintained in the repository's `dashboard/` directory. From the
repository root, build it with:

```bash
cd dashboard
npm ci
npm run lint
npm run typecheck
npm test
npm run build
```

Point `static_directory` at `dashboard/dist` and open `http://127.0.0.1:8765/`.
A dashboard page served from any other port shows a message and makes no
requests. It is the only operator dashboard.

## Physical-robot boundary

The gateway never talks to the robot directly. Drive commands go through
`twist_mux` to `vehicle_robot_link`'s `drive_bridge`, which owns the
authenticated UDP link; the ESP32 makes the final motion decision under its own
lease and interlocks. In practice the gateway is started by
`vehicle_bringup/launch/robot_mapping.launch.py`, which sets `robot_mode`,
`static_directory`, `maps_directory` and the radar URL/token.

For the repository-wide architecture and current implementation status, see the
root `README.md`.

# vehicle_robot_link

ROS 2 side of the real ORC K2 robot's authenticated Wi-Fi drive link, plus the
return-home supervisor. Started by
`vehicle_bringup/launch/robot_mapping.launch.py drive:=true` (and
`nav2:=true` for navigation); it is not used in simulation.

## Nodes

### `drive_bridge`

Owns the single UDP session with the robot (port 8771, protocol v3:
HMAC-SHA256 on every datagram, a HELLO → CHALLENGE → JOIN → WELCOME handshake
in which the robot's fresh nonce blocks replayed handshakes, session id,
increasing sequence numbers).

| Interface | Type | Purpose |
| --- | --- | --- |
| `/cmd_vel_navigation` (sub) | `geometry_msgs/Twist` | Single-goal mode takes velocity directly from Collision Monitor |
| `/cmd_vel_dashboard` (sub) | `geometry_msgs/Twist` | Single-goal mode treats every message as a stop with 0.5 s priority |
| `/cmd_vel` (sub) | `geometry_msgs/Twist` | Mux output when single-goal mode is off |
| `/robot/drive/auto` (sub) | `std_msgs/Bool`, transient-local depth 1 | Gateway's requested Auto mode; defaults to false |
| `/odom` (pub) | `nav_msgs/Odometry` | From the robot's 20 Hz STATE stream, stamped at receipt |
| `odom -> base_footprint` (TF) | | Same source; the single odometry authority with `drive:=true` |
| `/robot/drive_state` (pub, 10 Hz) | `std_msgs/String` (JSON v2) | `linked`, `armed`, `auto_locked`, `lease_age_ms`, `stop_reason`, `rtt_ms_p95`, `loss`, `state_age_s`, `boot_id` |
| `/robot/drive/arm`, `/robot/drive/disarm` | `std_srvs/Trigger` | Arm / disarm (STOP burst) |
| `/robot/drive/set_armed` | `std_srvs/SetBool` | Ordered arm/disarm used by the gateway |

Behaviour: re-HELLO after 1 s without STATE; while armed, send velocity at
20 Hz if it is at most 0.25 s old, otherwise a zero keepalive, never a stale
non-zero command; ARM is sent only after the robot has echoed a recent zero
CMD; STOP is sent four times on disarm and on shutdown; a new `boot_id` resets
odometry. The robot makes the final decision (lease, PS4 takeover, clamps) —
see `firmware/esp32_mecanum_controller/README.md`.

Every CMD is 16 bytes: three little-endian float32 velocities, a flags byte
(bit 0 = Auto), and three zero padding bytes. Arm priming uses Auto=false;
armed zero keepalives carry the requested mode. Auto is sent only while linked
and armed, and is cleared locally on disarm, feedback disarm, link timeout or
boot/session reset even if the latched topic still says true. STATE bit 16 is
reported as `auto_locked` (false while unlinked); stop reason 10 is `ps4_estop`.
Older datagram versions (1, 2) are rejected: upgrade the bridge and firmware together.
The gateway adds its requested `drive_mode` to the dashboard state separately
from the robot's actual `auto_locked` flag.

Parameters: `robot_host` (robot IP; use the IP where mDNS does not work),
`secret_file` (default `~/.config/orc_k2/drive_link_secret`, first line, at
least 32 ASCII characters, identical to `ORC_DRIVE_LINK_SECRET` in the
firmware). Without a valid secret the bridge logs an error and never sends.

### `return_home`

Supervises Nav2 on the real robot and brings the robot home when the operator
connection is lost.

- Home = robot pose in `map` at the first transition to armed (or `set_home`).
- L1: `/robot/operator_present` false for ≥ 5 s while armed.
- L2: `loss > 0.30` or `rtt_ms_p95 > 300` ms sustained for 3 s while armed.
- Action: cancel the current goal, NavigateToPose to home at 50 % speed
  (`/speed_limit`). Disarm, PS4 takeover or PS4 emergency stop ends it; the previous goal never
  resumes; one trigger per outage.
- Fronts `NavigateToPose` on `/navigate_to_pose` (Nav2 itself is remapped to
  `/robot/nav2/navigate_to_pose`) and gates Nav2's smoothed velocity into
  `/robot/nav2/cmd_vel_limited` before Collision Monitor.
- For external Dashboard/RViz goals, requires fresh `/robot/drive_state`, the
  firmware's `auto_locked` flag, healthy `/robot/hardware_status`, fresh stamped
  `/scan` and `/odom`, a usable `/map`, an active SLAM Toolbox or AMCL localizer,
  current TF, every configured Nav2 lifecycle node active, and the Nav2 action
  server. A lost requirement cancels the goal and publishes zero velocity.
- The existing Return Home policy does not require Auto lock so its current
  manual recovery behavior remains available. It still requires all link,
  sensor, map, localization, lifecycle, and firmware safety checks. PS4 manual
  recovery is only a manual override; it does not provide LiDAR obstacle
  avoidance when scan data is missing.
- The 7.2 V autonomous battery gate matches the firmware profile and is
  deliberately conservative. This system has no independent physical E-stop;
  Dashboard STOP and PS4 Cross are software paths, so keep an operator at the
  power cutoff during vehicle tests.
- Publishes `/robot/return_home_state` (2 Hz, JSON v1: `home`, `returning`,
  `reason`); services `/robot/return_home/start`, `/robot/return_home/cancel`,
  `/robot/return_home/set_home`, `/robot/navigation/stop`.

Closing the dashboard while armed sends the robot home after 5 s: disarm first
if it should stay where it is.

## Secret setup (laptop, WSL)

```bash
mkdir -p ~/.config/orc_k2
printf '%s\n' '<same 32+ character secret as the firmware>' > ~/.config/orc_k2/drive_link_secret
chmod 600 ~/.config/orc_k2/drive_link_secret
```

## Tests

```bash
cd ros2_ws
colcon build --symlink-install --packages-select vehicle_robot_link
source install/setup.bash
colcon test --packages-select vehicle_robot_link && colcon test-result --verbose
```

`test_drive_link.py` reproduces the protocol's golden vectors; `test_session.py`
runs the bridge logic against a fake robot UDP peer (handshake, keepalive,
drop/reorder/duplicate, re-HELLO, boot change); `test_return_home*.py` cover the
L1/L2 thresholds and goal handling.


### Unresolved navigation action

The real profile retains a marker in `ROS_HOME/nav_supervisor-<domain>.unresolved`
(default ROS home is `~/.ros`) from dispatch until a definite backend rejection
or a terminal result followed by a fresh zero from the same velocity smoother.
A missing result, missing zero, changed smoother publisher or supervisor crash
can leave this marker in place. Keep the drive disarmed and shut down the entire
navigation launch, including
the backend, controller, smoother and monitor, and confirm those processes and
their velocity publishers have exited. Only then remove that domain's marker
and start the full stack. Recovery requires a fresh guard evaluation, operator
lease, explicit arm and a new goal.

### Planned shutdown with a connected robot

Stop and disarm the robot in the operator panel first. Before pressing Ctrl+C,
keep the current launch running and use a second, sourced ROS 2 terminal in
the same domain:

```bash
ros2 service call /robot/navigation/prepare_shutdown std_srvs/srv/Trigger '{}'
```

This is a one-way preparation for shutdown: the first call closes navigation
goal admission and requests cancellation. The service returns immediately.
If it reports `waiting`, call it again while the same launch remains active.
Do not restart or stop individual nodes while it is waiting. Only
`navigation_settled` confirms fresh linked disarm and that the supervisor has
no unresolved goal or handoff. The disarm sample must originate at the drive
bridge after the first request; this procedure assumes bridge and supervisor
run on the same host. Then stop the whole launch. A new launch and
explicit arm are required for another goal.

After 10 seconds without proof, the service reports `recovery_required` with
the missing check. A later poll can still report success if the original run
subsequently supplies all the required evidence. If the missing check is
disarm feedback, verify the vehicle is stopped and not armed at the robot;
there may be no marker to remove. Follow the unresolved-action recovery
above only if an unresolved marker remains. The service never removes a
marker from an earlier session, and locks only Nav2 goal admission. Do not
re-arm or use another control source during this shutdown procedure.

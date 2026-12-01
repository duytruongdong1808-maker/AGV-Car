# ROS 2 drives the real robot over Wi-Fi — design

Date: 2026-11-18 · Status: approved 2026-11-18; P0–P3 implemented and host-tested 2026-11-18, on-robot qualification pending · Owner: user (Trương Đông Duy); implementation by
Codex agents under Claude's review.

## Intent

The ORC K2 robot should need nothing but power. The laptop runs the ROS 2 stack (WSL 2) and one
dashboard (the gateway page on port 8765). From that page the operator must be able to see the
robot's health, LiDAR and SLAM map, **drive the robot remotely** while mapping, and **click a goal
on the map so Nav2 drives there**. Autonomous exploration (frontier search) is the next project and
is out of scope here, but everything built now is its foundation.

Today the repo deliberately has no ROS → physical drive path; the PS4 (Bluetooth to the ESP32) is
the only drive source and the Wi-Fi HTTP server is read-only. This project adds that path, so
safety is the primary design concern.

## Goals

- G1 One dashboard: 8765 shows ESP32 hardware health next to map, localization and LiDAR; the
  Vite bench dashboard on 5173 and its USB radar plugin are removed.
- G2 Remote teleop (B1): arm, hold-to-drive and stop from 8765; commands flow
  dashboard → gateway → twist_mux → drive bridge → ESP32 over a dedicated Wi-Fi link.
- G3 Nav2 goals (B2): click a point on the map; Nav2 (MPPI, omni) drives there on the real robot
  using odometry streamed over the same link, and stops on cancel/stop/takeover.
- G4 Maps survive: save the SLAM map to disk from the dashboard.
- G5 Return home on connection loss (user requirement, 2026-11-18): when the operator's connection
  is lost the robot returns to its start point by itself, in three layers:
  - L1 dashboard lost, laptop↔robot link healthy → after a 5 s grace Nav2 drives to the recorded
    start pose on the map (obstacle avoidance on the laptop);
  - L2 link degrading (rising RTT / packet loss) → the laptop starts the same return early, before
    the link is gone;
  - L3 link gone or laptop/WSL down → the robot stops within 200 ms; after ~3 s without a link the
    ESP32 itself retraces its own recorded path backwards at very low speed, guarded by an onboard
    LiDAR proximity stop, and hands back to the laptop as soon as the link returns.

## Non-goals

- Autonomous exploration; multi-robot; internet/remote-site access; micro-ROS; OTA firmware
  updates; driving from anything other than the 8765 page, ROS teleop tools and the PS4.

## Anti-goals (failure even if it "works")

- The robot can move when no operator has deliberately armed it during this power cycle.
- After losing the operator it does anything other than stop or the bounded return-home of G5
  (no continuing the old goal, no free exploration, no return without an armed session).
- A PS4 operator cannot take over instantly (revised 2026-11-18: in Auto mode the PS4 only has an
  emergency stop on Cross; see `2026-11-18-drive-modes-design.md`).
- Anyone on the lab Wi-Fi can drive the robot.
- Firmware control timing degrades (control deadline misses) because of network work.

## Constraints and facts

- ESP32-S3 firmware (Arduino/PlatformIO): 50 Hz `orc_control` task, 20 ms cycle, deadline and
  heartbeat interlocks (`lib/control_loop/runtime_controller.h`, `runtime_policy.h`); PS4 is
  selected only while motor I/O, watchdog, heartbeat and deadline are healthy; PS4 linear cap
  0.35 m/s, yaw 1.20 rad/s (`include/hardware_map.h`). Network work runs on core 0.
- The removed gesture path (commit `d5d7301`) is prior art: explicit arm, 500 ms lease, PS4 wins,
  half-speed cap, bounded event handoff to the control task, stop bypass, bearer token. Its tests
  (`test_gesture_lease.cpp`, `test_task_channels.cpp`) are reusable patterns.
- Lab Wi-Fi: no multicast/mDNS (robot by IP, currently 172.28.182.39); `/status` HTTP RTT
  30–125 ms with occasional timeouts; ROS in WSL 2 NAT on the same laptop (outbound flows only).
- TCP 8770 is the LiDAR console (one client, unauthenticated, LiDAR only) and stays as is.
- ROS: twist_mux is the only `/cmd_vel` publisher with inputs `/cmd_vel_navigation` (10),
  `/cmd_vel_dashboard` (50), `/cmd_vel_teleop` (100), 0.5 s timeouts. The gateway already has a
  deadman teleop heartbeat (450 ms watchdog) and Nav2 goal/cancel commands, but its readiness gate
  requires the simulation `controller` key, which the real robot cannot satisfy.
- `robot_mapping.launch.py` runs radar, scan → footprint filter → `/scan`, HTTP `odom_node`,
  slam_toolbox and the gateway (with LiDAR motor control). No mux, Nav2 or drive consumer.
- CI runs dashboard checks and firmware native tests/board builds; ROS tests run locally in WSL.

## Approaches considered

| | A. HTTP/JSON lease (like gesture) | **B. Dedicated UDP link (chosen)** | C. micro-ROS |
|---|---|---|---|
| Command rate | ~8 req/s (request/response on 30–125 ms RTT) | 20 Hz latest-wins, no reply wait | 20 Hz+ |
| Odometry | HTTP poll ~9–10 Hz with timeouts | streamed 20–50 Hz on the same link | streamed |
| Enough for Nav2 | unlikely → would be rebuilt as B | yes | yes |
| Effort / risk | M / slow stop under load | M / verify UDP through WSL NAT | L / middleware, build, XRCE security |

The user picked **B** (2026-11-18): A would have to be rebuilt for Nav2, C costs more than it
returns. Lease, arming and PS4-priority logic are identical in A and B, so nothing is lost.

## Design

### 1. Link protocol (firmware ↔ drive bridge)

- UDP, robot listens on a dedicated port (proposed 8771); the WSL bridge initiates to the robot IP
  and the robot replies to the validated source address of the session (works through WSL NAT).
- Every datagram is authenticated with HMAC-SHA256 (mbedTLS on the ESP32) over the whole packet
  using a per-robot secret `ORC_DRIVE_LINK_SECRET` in the git-ignored `wifi_secrets.h` and in a
  laptop-side file outside the repo. Packets carry protocol version, session id, monotonic
  sequence. Wrong MAC, version, session or a non-increasing sequence → dropped (counted).
- Session (protocol v3, 2026-11-19): `HELLO` (bridge nonce) → `CHALLENGE` (bridge nonce + fresh
  robot nonce) → `JOIN` (both nonces, same source, within 1 s) → `WELCOME` (boot id, session id,
  limits). HELLO alone never changes the session. One session at a time; a valid JOIN replaces
  the old session and **disarms**. A replayed HELLO or JOIN cannot, since the robot nonce is
  single use.
- Bridge → robot at 20 Hz: `CMD {seq, vx, vy, wz}` (latest wins), `ARM`, `DISARM`/`STOP`
  (STOP is sent repeatedly for 200 ms and also bypasses the command mailbox).
- Robot → bridge at 20 Hz (configurable up to 50): `STATE {seq, boot id, sample time µs,
  odom pose/twist + validity, applied cmd seq, armed, lease age, stop reason, hardware health
  fields}`. Sent to the session peer only.
- Authentication is required (user decision, 2026-11-18): the robot shares the lab Wi-Fi, so
  unsigned packets are never accepted, in any build.

### 2. Firmware

- Net side (core 0, new `src/net/drive_link.*`): socket, parsing, HMAC, session, sequence checks.
  It never touches motors. It writes the latest valid command and arm/stop requests into a
  lock-free mailbox (`src/app/task_channels.h` pattern; stop via atomic flag bypass) stamped with
  the receive time.
- Control side (new host-testable `lib/teleop/remote_lease.h`, wired in `runtime_controller.h`):
  - Boot **disarmed**. `ARM` accepted only with a fresh zero command, no live PS4, drive
    calibration, motor ready, watchdog ready, heartbeat/deadline OK, not diagnostic.
  - Keepalive model: while armed, the bridge sends a command every 50 ms even when `/cmd_vel` is
    quiet (a zero), so key release, an idle mux or a finished Nav2 goal never look like link loss.
    Two thresholds on the time since the last valid packet: ≥ 200 ms → **zero output** (stop,
    stay armed, resume when packets return); ≥ 1 s → **disarm** (operator must re-arm). Explicit
    stop, takeover and faults disarm immediately.
  - PS4 takeover: a connected but idle PS4 is the backup and does not block arming. Takeover is
    any stick outside the dead zone or any button press → remote disarmed in that cycle, PS4
    drives. Losing the PS4 never re-enables remote motion.
  - Stop request, session change, invalid command from the owner, any safety fault, reboot →
    zero and disarm.
  - Clamp on the ESP32: translation norm, yaw, acceleration and combined wheel duty. Initial
    bench envelope 0.10 m/s, 0.30 rad/s (constants in `hardware_map.h`, raised only after floor
    qualification).
  - Selection order per cycle: interlocks → PS4 → armed remote lease → stop.
- `/status` HTTP keeps working (read-only) for diagnostics.

### 3. ROS

- New `drive_bridge` node (Python, `vehicle_bringup` or a new `vehicle_robot_link` package — left
  to the planner): owns the UDP session; subscribes `/cmd_vel` (mux output) and sends at 20 Hz
  while armed: the latest value if it is fresh (≤ 0.25 s), otherwise a zero keepalive; never
  re-sends a stale nonzero command; sends STOP on shutdown. Publishes `/odom` + `odom → base_footprint` TF from STATE (single odom authority in
  this mode), `/robot/hardware_status` (versioned JSON in `std_msgs/String`, same schema as phase
  0), and `/robot/drive_state` (armed, lease age, link age, stop reason). Services/actions for arm
  and disarm used by the gateway.
- Real launch: `robot_mapping.launch.py` gains `drive:=true|false` (default false). With drive it
  adds twist_mux (real config, wall time), the drive bridge, and does not start `odom_node`'s
  odometry (health-only or not launched). `nav2:=true` adds Nav2 with the **real** footprint and
  limits (`robot_params_real.yaml`, velocity caps ≤ firmware envelope) and Collision Monitor on
  the Nav2 lane.
- Gateway (robot mode): readiness uses `/robot/drive_state` instead of the sim `controller` key;
  new commands `drive_arm` / `drive_disarm`; dashboard disconnect → teleop zero immediately, then
  return home after the grace period (§5); forwards hardware status and drive state as messages
  (like `lidar_motor`).
- Nav2 in this project runs on the **live SLAM map** (`robot_mapping.launch.py nav2:=true`).
  Localization on a saved map with AMCL is the next project.
- Map saving: gateway command `save_map` writes both a slam_toolbox serialized pose graph (to
  continue mapping later) and a map_server `pgm/yaml` (for AMCL later) into a configured maps
  directory.

### 4. Dashboard (8765 only)

- Overview: drive panel with Arm / Disarm / big Stop, armed + lease indicator, hold-to-drive
  controls (keyboard WASD/QE and on-screen pad, deadman = held), speed shown against the firmware
  envelope; click-on-map goal with confirm and Cancel; Save map; hardware health on the twin.
- Remove the Vite-only paths: `/api/robot` and `/api/lidar/summary` proxies, `lidarBridgePlugin`,
  USB radar `LidarPage`, ESP32 polling in `useRobotTelemetry`, 5173-specific settings/docs.
  `npm run dev` remains a developer tool that proxies the gateway WebSocket, not an operator
  dashboard (left to the planner).

### 5. Return home (G5)

- Start pose: recorded in the `map` frame when the operator first arms in a SLAM session (shown
  and resettable on the dashboard). The gateway owns the "operator present" signal.
- L1/L2 (laptop): a `return_home` supervisor (gateway or a small ROS node — left to the planner)
  watches dashboard presence and link quality from `/robot/drive_state` (packet loss, RTT, STATE
  gaps; thresholds proposed: loss > 30 % or p95 RTT > 300 ms over 3 s). On trigger it cancels the
  current goal and sends a Nav2 goal to the start pose at the reduced return speed. A dashboard
  reconnect shows "returning home" with Stop / Resume control; it never resumes the old goal.
- L3 (robot, firmware): the robot keeps a bounded breadcrumb trail of its own odometry poses while
  armed (e.g. a point every 10 cm, at most 20 m / 200 points, cleared on disarm). On link loss it
  stops; if the link stays down for ~3 s and the robot is still armed with healthy interlocks, it
  drives backwards along the trail at ≤ 0.05 m/s, yaw limited, using encoder + IMU odometry. The
  ESP32's own LiDAR decoder provides a proximity guard: any return within a stop distance
  (proposed 0.25 m) in the direction of travel stops it; LiDAR not spinning or stale → no retrace,
  stay stopped. Retrace ends at the trail start, on link return (hand back, disarmed), on PS4
  activity, fault, low battery or trail exhausted — then stops and disarms.
- Known limits: mecanum slip makes the retrace drift; it only returns along the path already
  driven; it cannot see below/above the LiDAR plane; it is unsupervised motion, so it needs the
  physical E-stop and is qualified last.

## Phases and acceptance

- **P0 Health and one dashboard** (no motion): hardware status from `odom_node`'s existing poll →
  gateway → twin; remove 5173 operator paths; save map. Accept: dashboard/ROS tests, health shown
  before the first map.
- **P1 Link, drive disabled**: firmware UDP session + STATE stream + bridge publishing `/odom`,
  TF, health; motion commands ignored by firmware build flag. Accept: native tests (framing, HMAC,
  replay, session, sequence), colcon fake-peer tests (drop, reorder, duplicate, reconnect, boot
  change), bench: STATE rate/gaps under LiDAR load through WSL NAT, control deadline misses = 0.
- **P2 Remote teleop (B1)**: lease, arming, PS4 priority, clamps; gateway arm/teleop; dashboard
  drive panel. Accept: native lease/takeover/stop tests; **wheels lifted** with a physical cutoff
  at hand: forward/strafe/yaw signs, caps, Wi-Fi off, WSL suspend, browser close, PS4 takeover,
  reboot → each stops and stays disarmed; measure last-command-to-zero (target ≤ 250 ms).
  Then supervised floor teleop in a clear area.
- **P3 Nav2 goals (B2)**: real Nav2 launch/limits/footprint, click goal, cancel on stop/takeover.
  Accept: sim acceptance still passes; colcon launch tests; supervised floor goals with obstacle
  stops; p99 command latency ≤ 100 ms and odom stream gaps within budget, else stop and revisit.
  Includes return-home L1 and L2: start pose recording, dashboard-loss grace and Nav2 return,
  link-quality trigger. Accept: colcon tests with fake presence/link-quality inputs; supervised
  floor test closing the browser and throttling Wi-Fi.
- **P4 Onboard retrace (L3)** — starts only after P3 is qualified on the floor and a physical
  E-stop exists. Firmware breadcrumb trail, retrace controller and LiDAR proximity guard. Accept:
  native tests (trail bounds, retrace geometry, guard stop, hand-back, PS4 override); wheels
  lifted then floor: pull the laptop's Wi-Fi, kill WSL, place an obstacle on the path, compare
  end position with the start.

## Decided by the user

- One dashboard (8765); 5173 removed. Approach B. Scope B1 + B2. Implementation by Codex agents,
  model per task (Astra only for the firmware lease/link timing work).
- HMAC-authenticated drive packets on the shared lab Wi-Fi.
- Return home on any connection loss, as three layers; L1+L2 in P3, onboard retrace L3 as P4
  after floor qualification and a physical E-stop.
- Work starts from `main` at `a7a2b1e` (the LiDAR summary, ROS-session page and LiDAR motor
  control were committed first).

## Calls made by Claude (correct me)

- UDP port 8771; HMAC-SHA256 authenticated packets; 20 Hz commands and state.
- Keepalive zeros while armed; 200 ms without packets → stop, 1 s → disarm (reviewer found a
  literal 200 ms disarm would trip on every key release, idle mux, Nav2 goal end and Wi-Fi jitter).
- A connected idle PS4 is the backup; stick/button activity takes over instantly and disarms
  remote (a "connected PS4 blocks remote" rule would force powering the PS4 off, making takeover
  slow).
- Nav2 on the live SLAM map; save writes both serialized graph and pgm/yaml.
- Dashboard disconnect: 5 s grace, then return home (replaces the earlier "cancel and disarm").
- Return-home thresholds: link loss > 30 % or p95 RTT > 300 ms over 3 s; L3 after 3 s without a
  link; retrace ≤ 0.05 m/s, trail ≤ 20 m, LiDAR stop distance 0.25 m.
- Bench envelope 0.10 m/s / 0.30 rad/s until floor qualification.
- Phase order P0 → P3, each phase merged and bench-checked before the next.

## Open before floor tests (not needed to plan)

1. Where will it drive and who can be near it; what top speed (forward, strafe, yaw) is acceptable
   on the floor? Until answered the firmware envelope stays at the bench values.
2. What physical cutoff exists (power switch/E-stop) and is someone always at it during tests?
   P2 floor tests do not start without one.

## Left to the builder / planner

- Package placement of the bridge; exact packet layout; mailbox implementation; Nav2 parameter
  tuning values; dashboard visual details within the existing glass design.

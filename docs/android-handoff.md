# Android handoff baseline

This document records the Wi-Fi and ROS interfaces for a future Android
integration. It does not implement Android or declare this branch a stable
release. Keep the Android USB CDC patch on `android-integration`; this Wi-Fi
branch must not merge, rebase, or rewrite that work.

## Current system boundary

The ESP32-S3 remains the final motor authority. It owns PS4 input, motor-driver
commands, interlocks, proximity checks, command freshness and the drive lease.
ROS proposes body-frame velocity through `vehicle_robot_link`'s authenticated
UDP bridge. Dashboard, Auto Navigation and Auto Mapping share the existing ROS
command path and Nav2 action proxy; Android must not add a direct motor-control
path.

```text
Android operator UI (future)
  └─ secured gateway session (future design; current gateway is loopback-only)
       └─ ROS 2 Jazzy workspace on the laptop
            ├─ dashboard gateway / Nav2 action proxy / map storage
            └─ authenticated UDP drive bridge + TCP LiDAR client
                 └─ ESP32-S3 final motor and safety authority
```

The existing Dashboard gateway binds to `127.0.0.1:8765`, accepts one local
WebSocket client, and has no login/session token. Do not expose it to LAN or
Internet or connect Android to it over Wi-Fi without a reviewed network and
authentication design. The current WSL 2 laptop is the ROS host and remains
required for mapping, localization, Nav2, the gateway and map files.

## Current validation baseline

As of 2026-11-27, `feat/dashboard-glass-redesign` is a software candidate, not a
stable or hardware-verified release. The latest full Gazebo runs are
`45889676750` and `45891125226`. Both passed headless navigation, dynamic
obstacle acceptance and warehouse acceptance; both failed Mecanum Corner map
readiness because the validator still required 117 cells after map resolution
changed to 0.05 m (85 cells represent 4.25 m). The Corner goals themselves
completed without recorded collisions. Frontier failed differently between
runs: the first reported no reachable safe viewpoint before goal selection;
the second timed out after 1200 seconds before Stop acceptance. It did not
record the Gateway/Nav2 goal lifecycle, so its cause remains unresolved.

The old Frontier artifacts recorded filtered `/scan`, not paired raw and
filtered data. Rear support-bar occlusion is plausible in simulation because
the support mesh intersects the scan plane, but that is not enough evidence to
change the self-filter. The simulation LiDAR maximum is 6 m while SLAM is
configured for 11.5 m; the effect is also unproven. New focused runs are being
prepared to record synchronized raw/filtered scans, map statistics, TF, pose,
Gateway events and goal lifecycle. Hardware sensor measurements and all
physical acceptance remain pending; no vehicle motion has been performed from
Cloud.

## Firmware protocol and transports

| Link | Current contract | Handoff requirement |
| --- | --- | --- |
| ESP32 Wi-Fi status | HTTP `/status` and `/healthz` | Read-only diagnostics; do not use as a motion channel. |
| LiDAR | TCP stream on port 8770; radar control bridge is local to the ROS host | Preserve framing, timestamps, freshness checks and the current one-host stream behavior. |
| Drive | UDP port 8771, protocol v3, HMAC-SHA256 authenticated HELLO/CHALLENGE/JOIN and STATE/CMD | Keep firmware and host bridge on the same version; require a random secret of at least 32 ASCII characters and sequence/freshness checks. Do not implement this protocol independently in Android without shared golden-vector tests and security review. |
| ROS | ROS 2 Jazzy DDS in the laptop workspace | Android does not currently host or replace this ROS graph. Define discovery, encryption, authentication and reconnect policy before remote DDS access. |
| Dashboard | Local HTTP + WebSocket through `vehicle_dashboard_gateway` | Preserve command allowlisting, single-client ownership, STOP/disconnect handling and loopback default. |

The link reports p95 echoed-command RTT and packet loss. RTT is not measured
motor actuation latency. Reconnect, STOP, session replacement, command expiry
and telemetry age must remain visible and fail closed. The ESP32 stops after
200 ms without a fresh drive command and disarms after 1 s in the current
configuration; verify the flashed build before treating these deadlines as a
release property.

## ROS workspace and dependencies

The checked-out workspace is `ros2_ws/` and targets Ubuntu 24.04 with ROS 2
Jazzy. Install dependencies using `scripts/setup/setup_ubuntu_jazzy.sh` and
`rosdep install --from-paths src -y --ignore-src`. Build with
`colcon build --symlink-install`, then source both `/opt/ros/jazzy/setup.bash`
and `ros2_ws/install/setup.bash`.

Real-robot launch entry point:

```bash
ros2 launch vehicle_bringup robot_mapping.launch.py \
  robot_host:=<robot-ip> drive:=true nav2:=true explore:=true \
  static_directory:=<dashboard-dist> maps_directory:=<maps-directory>
```

Mapping uses `slam:=true`. Pass `explore:=true` to expose the supervised Auto
Mapping controls; the launch does not start exploration until the operator
requests it from the Dashboard. Saved-map Localization uses:

```bash
ros2 launch vehicle_bringup robot_mapping.launch.py \
  robot_host:=<robot-ip> drive:=true nav2:=true slam:=false \
  map:=<absolute-map-yaml> static_directory:=<dashboard-dist> \
  maps_directory:=<maps-directory>
```

Localization requires a separately supplied initial pose. Only one
localization topology may own `map -> odom`. Dynamic mode switching is not
implemented; stop and relaunch the bringup.

The dashboard is built from `dashboard/` (`npm ci`, lint, typecheck, tests,
`npm run build`) and served by the ROS gateway from `static_directory`. Its
Auto Mapping panel exposes Start/Pause/Resume/Stop, exploration state, current
goal, reachable frontier count, elapsed time and failure reason. Do not give
Android a second motor authority or bypass the gateway's command and goal
validation.

## Maps and persistence

The gateway's default map directory is `~/maps`; `maps_directory` may override
it. Map Manager lists regular `.yaml` files and their timestamp/size. A
successful load requires Localization mode, Manual, a fresh linked disarmed
drive, and settled navigation. A successful map change invalidates the old
Home. The operator supplies an initial pose and covariance; the robot must
localize before Home is set again. Map loading does not move the robot, but the
operator must verify physical standstill because software cannot detect
mechanical coasting.

Manual map save in Mapping mode stores the occupancy YAML/image and SLAM pose
graph data through existing save services. Keep the full map set together and
record filename, frame, resolution, origin, source environment and date. No
Android map synchronization, cloud storage or migration format is implemented
in this branch.

## Safety and known limitations

- The ESP32 makes the final decision for every motor command. Keep its
  interlocks, proximity guard, STOP confirmation, command lease and
  authenticated drive link authoritative.
- The real-robot `/navigate_to_pose` action proxy checks fresh drive and sensor
  health, map, localizer/TF, lifecycle state and Auto lock; it rejects goals
  when readiness is missing and stops an active goal if readiness is lost.
- A stale LiDAR scan stops Dashboard/Auto commands. PS4 Manual recovery while
  LiDAR is absent is an override without obstacle avoidance.
- Dashboard STOP and PS4 Cross are software paths, not independent physical
  E-stops. A supervising operator and accessible battery cutoff are required
  during vehicle tests.
- Motor feedforward, gyro yaw-rate PID and Heading Hold remain disabled until
  reviewed measurements are supplied. Do not copy values from simulation or
  another robot.
- Real-robot saved-map localization, Nav2, Auto Mapping, Return Home, LiDAR
  performance, wireless latency and continuous operation have not been
  accepted on hardware. Current Gazebo Frontier and Corner acceptance are
  failing and require focused reruns; full simulation acceptance is not passed.
- The dashboard gateway is loopback-only and unauthenticated. Its current
  network exposure is unsuitable for direct Android Wi-Fi access.

## Android integration prerequisites

Before Android replaces the laptop, decide and review:

1. Whether Android hosts ROS 2, controls a separate ROS computer, or replaces
   only the dashboard client. The current repo supports the laptop ROS-host
   model.
2. A gateway network binding, user authentication, encrypted transport,
   authorization and single-command-owner policy. Preserve loopback default
   until these exist.
3. Android reconnect behavior, STOP semantics, command freshness, mode and
   map-state reconciliation, and behavior when the UI process is suspended.
4. Map transfer/versioning and durable storage for YAML, image and pose graph
   files.
5. End-to-end protocol compatibility tests, hardware validation, failure
   recovery and a release review against the checklist in
   [`hardware/2026-11-26-agv-validation-checklist.md`](hardware/2026-11-26-agv-validation-checklist.md).

Until those items pass, treat Android as a future client and this branch as a
software development baseline, not a field-approved stable release.

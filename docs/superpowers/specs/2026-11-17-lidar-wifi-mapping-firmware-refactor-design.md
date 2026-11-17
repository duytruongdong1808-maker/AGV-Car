# LiDAR over Wi-Fi, live mapping, and firmware restructure

Date: 2026-11-17
Status: draft, awaiting owner approval

## Intent

Today the LDS02RR LiDAR only reaches the PC over a USB cable from the ORC K2 hub
(ESP32-S3). The owner wants to drive the robot untethered, build a map with
ROS 2 while driving, and watch that map in both RViz and the dashboard. Before
adding the new Wi-Fi link, the controller firmware should get a professional,
layered project structure so the new code lands in the right place.

## Goals

1. Restructure `firmware/esp32_mecanum_controller` into clear layers with no
   behaviour change.
2. Stream LiDAR scans from the robot to the PC over Wi-Fi (TCP), with motor
   START/STOP and heartbeat on the same link.
3. Feed those scans into ROS 2 as `/scan`, run `slam_toolbox` on the real robot,
   and show the live map in RViz and on the dashboard (ROS 2 source).

## Non-goals

- Restructuring `ros2_ws`, `dashboard`, `scripts`, `tools` or `docs`. A
  whole-repo restructure is a later, separate project.
- Removing the USB path. USB stays as a working fallback for LiDAR.
- Autonomous navigation on the real robot (Nav2). Mapping only.
- A new binary/UDP protocol. If Wi-Fi latency later proves to hurt the map,
  that is a follow-up.
- Changing LiDAR motor calibration, duty ceilings, or the bench override.
  (Making the host heartbeat timeout depend on the run's source is in scope;
  see section 2.)

## Anti-goals (failure even if it "works")

- The LiDAR motor can keep spinning indefinitely with nobody connected.
- The refactor changes runtime behaviour or drops any existing test.
- Scan latency grows without bound when Wi-Fi is weak (queued stale scans).
- Generated configuration headers get hand-edited.

## Constraints

- Hardware: XIAO ESP32-S3 on ORC K2; LiDAR RX on GPIO9 (UART1, 115200 8N1),
  motor PWM on GPIO8 via TB6612FNG. Scan data is ~12 KB/s raw, 5–6 Hz.
- Firmware build: PlatformIO, Arduino framework; envs `native`, `s3_serial`,
  `s3_diagnostic`, `s3_wheel_test`, `s3_i2c_scan`. 215 native GoogleTest cases
  must stay green throughout.
- `include/robot_config.h`, `include/vehicle_measurements.h` and
  `include/firmware_build.h` are generated. Never hand-edit them; if their path
  changes, change the generator (`config/robot/*.yaml` + existing generator).
- `include/wifi_secrets.h` is a local, uncommitted secrets file. Do not edit or
  commit it.
- The existing host protocol (JSON lines, hello/status/frame, firmware v8
  identity checks in `vehicle_lidar/protocol.py` and `usb_bridge.py`) is the
  contract. The Wi-Fi link carries the same lines.
- Freshness/watchdog decisions are made on the ESP32 clock, never by comparing
  PC and robot clocks.

## Approaches considered (transport)

| Option | Summary | Trade-off |
| --- | --- | --- |
| **A. TCP, same JSON lines (chosen)** | ESP32 opens a TCP port and sends exactly what the USB console sends today. | Reuses protocol, validators and tests; least new code. TCP retransmits can delay scans in bursts — mitigated by dropping stale frames instead of queueing. |
| B. WebSocket on the robot web server | Browser connects straight to the robot. | Current `WebServer` is synchronous; needs an async server library (RAM, rewrite of the Wi-Fi server) and a WebSocket client in ROS. |
| C. UDP binary datagrams | One scan per packet; lowest latency. | New protocol and parsers on both ends, plus a separate control channel and subscriber management. Most work. |

The owner picked **A**. C remains possible later without another refactor.

## Decided design

### Mapping session (owner's choice)

The owner drives with the PS4 controller and starts/stops the LiDAR motor with
the PS4 **Circle** button. The radar server runs headless as a bridge (robot
TCP -> local TCP 8769 -> `scan_node`); nobody needs to keep the radar page open.
This works with today's rules: radar's 4 s "UI disconnected" STOP already skips
PS4-owned runs, and a PS4 run is kept alive by fresh PS4 samples, not by Wi-Fi.
A Wi-Fi drop therefore pauses scans but does not stop a PS4-owned motor; scans
resume when the link returns. The 10 s Wi-Fi timeout only governs runs started
over TCP (radar UI or tools).

### 1. Firmware restructure (behaviour-preserving)

Target layout (exact file names are the builder's call):

```
firmware/esp32_mecanum_controller/
  include/            public headers of src/ modules, grouped like src/
                      (generated config, hardware map and secrets stay at
                      their current paths unless the generator is changed)
  lib/                pure, host-testable logic, one folder per domain
    control_loop/     runtime controller, policy, state, PS4 link (existing)
    kinematics/       mecanum, odometry, pid, calibration (or keep the
                      existing per-domain folders; builder's call)
    lidar/            policy, packet diagnostics/sequence/speed, ros_scan, bench logic
    teleop/           ps4 mapper (conveyor moves to its own domain or stays, builder's call)
    telemetry/        mailbox, json writer, resource metrics/json
    sensors/          mpu6050 poller
    (vendor)          LDS02RR, OhStemRobotics unchanged
  src/
    app/              main.cpp, firmware_runtime, task wiring
    drivers/          orc_hardware, local motor PWM, resource monitor
    net/              wifi_telemetry, lidar TCP link (new, step 2)
    console/          diagnostic_console, lidar_console
    tools/            wheel_test, i2c_scan (selected by their envs)
  test/               grouped to mirror lib/ domains
```

Rules:
- Three layers: **drivers** (talk to hardware), **pure logic** (`lib/`, no
  Arduino/FreeRTOS, tested natively), **app/tasks** (FreeRTOS tasks, Wi-Fi,
  consoles). Dependencies point app → drivers/logic only.
- Misplaced code moves to its domain (for example `lidar/ps4_control.h` belongs
  with LiDAR control ownership, not with generic PS4 code; decide and document).
- `lib/ld19` appears unused by the firmware (only referenced from
  `interfaces.h` and its test). Confirm; if unused, remove it with its test and
  say so in the commit.
- Pure moves and renames first, in their own commits, with all envs building
  and all native tests passing after each commit. No logic edits mixed into
  move commits.
- Update the firmware README with the new layout.

### 2. LiDAR over Wi-Fi (TCP)

- The firmware opens a TCP server on port **8770** (8769 stays the PC-local
  bridge port) when Wi-Fi is connected. It accepts **one client at a time**; a
  second client is refused.
- The link speaks exactly the USB console protocol: the client sends the same
  command lines (`stop`, `hello`, `status`, stream enable, `start`, `ping`);
  the firmware sends the same reply/status/frame JSON lines. The protocol
  identifier (`lds02rr-usb.v1`) and firmware identity checks do not change.
- Generalise `LidarConsole` over a byte transport so USB and TCP share one
  implementation. Scan frames go to whichever transport has streaming
  enabled; if both do, TCP wins and USB gets status only (builder may refine).
- **Run ownership stays per run, as today:** whoever sends START owns the run.
  Add `ControlSource::Wifi` next to `None/Ps4/Usb`; status reports
  `control_source: "wifi"`, and `protocol.py`/`radar.py` accept it.
  Takeover rules for START mirror the existing USB/PS4 rules. A STOP from
  any source (PS4, USB, Wi-Fi, HTTP) always stops the motor.
- **Stale-frame policy:** the frame channel is already a single-slot overwrite
  queue. The TCP writer sends a frame only if the socket can take the whole
  line now; otherwise it drops that frame and counts it (`wifi_dropped`). Never
  buffer more than one frame.
- **Motor safety on Wi-Fi loss:** today `lidar::Policy::check` hard-codes a
  4000 ms heartbeat (`ping`) timeout with reason `host_heartbeat_timeout`.
  Make the timeout and reason come from the run's source: USB and PS4 keep
  4000 ms and `host_heartbeat_timeout` (behaviour identical, existing tests
  keep their expectations); Wi-Fi uses **10 000 ms** and
  `wifi_heartbeat_timeout`. Both are named constants beside the other LiDAR
  thresholds. A TCP disconnect alone does not stop the motor; the timeout
  does. Restart needs an explicit START. Tune 10 s on the real robot.
- PS4-started runs keep their current rule: the same Policy heartbeat,
  refreshed by fresh PS4 samples. All other on-board watchdogs stay unchanged:
  startup speed (10 s), over-speed 6.5 Hz, packet loss 1.5 s, boot/reconnect
  STOP.
- Spike first: Arduino-ESP32 `WiFiClient` has no reliable
  `availableForWrite`; the "send only if the whole line fits" rule may need an
  lwIP send-buffer query or a non-blocking socket. Prove it before building.
- `/status` on the existing HTTP server reports the LiDAR link state (client
  connected, owner, `wifi_dropped`).

### 3. PC side and ROS 2

- `vehicle_lidar/radar.py` gains a transport choice: serial (today) or TCP to
  the robot (`--robot-host orc-k2.local --robot-port 8770`). Everything above
  the transport (validation, identity checks, local TCP 8769 forward, web UI)
  is unchanged. Transport is chosen on the CLI; the radar UI shows which one
  is active, and serial-only features (port list, rediscovery) stay for USB
  mode. In robot mode radar reconnects every 2 s after a drop, and on
  (re)connect sends `hello`/`status` first and `stop` only if the motor is
  RUN and not owned by PS4 — otherwise a Wi-Fi blip would kill a PS4 mapping
  run (today's USB connect always sends `stop` first).
  The radar server stays the single client of the robot link;
  `scan_node` keeps reading `127.0.0.1:8769`.
  *Call made in this design:* this keeps one robot client and one protocol
  owner, instead of letting `scan_node` and the radar UI both connect to the
  robot.
- New real-robot launch (in `vehicle_bringup` or `vehicle_localization`,
  builder's call): radar server in robot-TCP mode (headless) + `scan_node` +
  `odom_node` (telemetry over Wi-Fi) + measured
  LiDAR mount TF + `slam_toolbox` with `use_sim_time:=false` + dashboard
  gateway + RViz with a mapping config (map, scan, TF, robot).
- Dashboard: no new UI. With the ROS 2 source the Overview map card already
  draws `/map`, scan points and pose via the gateway; verify it with the real
  launch and fix only what breaks.
- Map saving uses the standard `slam_toolbox` / `nav2_map_server` tools;
  document the command.

## Work split (Codex and Claude)

| # | Work | Owner | Depends on |
| --- | --- | --- | --- |
| 1 | Firmware restructure (mechanical moves, build + test after each step) | Codex | — |
| 2 | Host transport in `radar.py` + tests (mock TCP robot) | Codex | — (parallel with 1) |
| 3 | Real-robot mapping launch + RViz config + launch tests | Codex | — (parallel with 1, 2) |
| 4 | Firmware TCP LiDAR link + Wi-Fi heartbeat policy + native tests | Claude | 1 |
| 5 | Review of 1–3, integration, dashboard check, docs | Claude | 1–4 |
| 6 | Hardware test on the robot (flash, drive, map, Wi-Fi drop test) | Owner with Claude | 5 |

Each Codex task runs in its own git worktree with a written brief; Claude reviews
every diff before merge. Item 4 is safety-relevant (motor ownership and
timeouts), so Claude implements it.

## Verification

- Firmware: `pio test -e native` green; `pio run` for all hardware envs after
  every commit. New native tests for: TCP-owned heartbeat timeout (10 s),
  disconnect → STOP, one-client rule, frame drop instead of queueing.
- Host: `vehicle_lidar` pytest with a fake TCP robot replaying a capture.
- ROS: launch test that the real-robot launch starts with `use_sim_time:=false`
  and `slam_toolbox` subscribes to `/scan`; replay a recorded capture to get a
  non-empty `/map`.
- Hardware (owner): start the LiDAR with PS4 Circle, drive untethered, map a
  room, see it in RViz and dashboard. Drop Wi-Fi briefly: scans pause and
  resume, PS4 run keeps spinning. Start a run from the radar UI instead and
  drop Wi-Fi for <10 s (keeps running) and >10 s (motor stops,
  `wifi_heartbeat_timeout`).
- Before step 6 the owner measures the LiDAR mount (x, y, z, yaw from
  `base_footprint`); `config/robot/robot_params_real.yaml` still has zeros and
  an LD19 comment, which must be corrected to LDS02RR.

## Left to the builder

- Exact file and folder names inside the target layout.
- Whether the non-owning transport gets read-only status or is refused.
- Where the real-robot launch lives and its name.
- Test folder layout within PlatformIO's rules.

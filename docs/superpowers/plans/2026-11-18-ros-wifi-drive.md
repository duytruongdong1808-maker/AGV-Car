# ROS 2 Wi-Fi Drive Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.
> In this project the tasks are executed by Codex agents dispatched through the `codex-boss` skill: one git worktree per task (a chain of dependent tasks shares one worktree), Claude reviews every diff and commits.

**Goal:** The ORC K2 robot needs only power: one dashboard (gateway, port 8765) shows its health, LiDAR and map, drives it over an authenticated Wi-Fi link, sends Nav2 goals, and brings it home when the connection is lost.

**Architecture:** P0 moves ESP32 hardware health into ROS (published by `odom_node` from its existing `/status` poll), forwards it and a map-save command through the gateway, and turns the dashboard into a ROS-only app. P1–P4 add a dedicated HMAC UDP link with a firmware lease (P1–P2), Nav2 on the real robot with laptop-side return-home (P3), and onboard retrace (P4).

**Tech Stack:** ROS 2 Jazzy (rclpy, slam_toolbox, Nav2, twist_mux) in WSL 2; aiohttp gateway; React 19 + Vite + Vitest dashboard; ESP32-S3 Arduino/PlatformIO firmware with host GoogleTest.

**Spec:** `docs/superpowers/specs/2026-11-18-ros-wifi-drive-design.md` (approved 2026-11-18). Read it before any task.

## Global Constraints

- Base: `main` at `8d44caf` or later. Never edit `firmware/esp32_mecanum_controller/lib/OhStemRobotics/` (vendored).
- The user's uncommitted files (`dashboard/src/components/RobotTwinPanel.tsx`, firmware M4 changes in `hardware_map.h`, `local_motor_pwm.h`, `lidar_runtime.cpp`) are not part of any task; do not touch them.
- Drive packets are always HMAC-SHA256 authenticated; no unsigned build (spec §1).
- Firmware remote envelope until floor qualification: 0.10 m/s translation, 0.30 rad/s yaw (spec §2).
- Lease: ≥ 200 ms without a valid packet → zero output; ≥ 1 s → disarm; boot disarmed (spec §2).
- Any PS4 stick outside the dead zone or button press disarms remote in that control cycle (spec §2).
- Return home: dashboard-loss grace 5 s; link-quality trigger loss > 30 % or p95 RTT > 300 ms over 3 s; onboard retrace after 3 s without link, ≤ 0.05 m/s, trail ≤ 20 m, LiDAR stop 0.25 m (spec §5).
- ROS tests run in WSL: `source /opt/ros/jazzy/setup.bash && cd ros2_ws && colcon build --symlink-install && source install/setup.bash && colcon test --packages-select <pkg> && colcon test-result --verbose`. ament flake8 line length 99.
- Dashboard checks: `cd dashboard && npm run lint && npm run typecheck && npm test && npm run build`.
- Firmware checks: `cd firmware/esp32_mecanum_controller && pio test -e native && pio run -e s3_serial` (copy `include/wifi_secrets.example.h` to `include/wifi_secrets.h` first if missing).
- Commit messages: Conventional Commits, no `Co-Authored-By` trailer (user rule).

## Review Focus

1. Robot reachable but `/status` odometry invalid (calibration lost, encoder fault) → hardware health must still reach the dashboard; owned by Task 1 (`test_health_published_when_odometry_invalid`).
2. Gateway running in Gazebo simulation (no robot) → hardware parts read "Not in simulation", never "No data" or OK; owned by Task 3 (`marks hardware parts inapplicable in simulation`).
3. Hardware status stops arriving while the WebSocket stays up → dashboard clears hardware values after 1.5 s instead of showing frozen ones; owned by Task 2 (`test_hardware_status_expires`) and Task 3 (`clears hardware when the gateway sends null`).
4. Save map pressed before slam_toolbox has a map, or with the service missing → a clear error on the dashboard, no crash, no partial success reported; owned by Task 2 (`test_save_map_reports_service_failure`).
5. Dashboard opened on any port other than 8765 after 5173 removal → a single "open the private gateway URL" message, zero network requests to robot or radar; owned by Task 4 (`never calls a robot or radar API`).

---

## Phase P0 — Health on 8765, one dashboard, save map (no motion)

Tasks 1 and 2 run in parallel (disjoint packages). Tasks 3 → 4 run in sequence in one dashboard worktree and may start in parallel with 1–2 because the wire formats below are fixed here.

### Wire formats fixed for P0

- ROS topic `/robot/hardware_status`, `std_msgs/msg/String`, QoS reliable depth 1. `data` is JSON:
  `{"version": 1, "age_s": <float, sample age at publish>, "status": {<allowlisted /status keys>}}`.
  Allowlisted keys (copied verbatim from the firmware `/status` object when present): `protocol`, `firmware`, `state`, `fault`, `stop_reason`, `control`, `calibration`, `hardware`, `battery_v`, `command`, `motor_duty`, `encoders`, `imu`, `odometry`, `resources`. Serialized size ≤ 16384 bytes, else not published.
- Gateway WebSocket message (robot mode only), sent every broadcast tick via `extra_messages`:
  `{"type": "hardware_status", "payload": {"age_s": <float>, "status": {...}}}` or `{"type": "hardware_status", "payload": null}` when no sample has arrived within 1.5 s.
- Gateway client command: `{"type": "save_map", "requestId": <id>}` → ack `ok` or `error`. Writes `<maps_directory>/map-YYYYmmdd-HHMMSS.{pgm,yaml}` (slam_toolbox `SaveMap`) and `...{.posegraph,.data}` (slam_toolbox `SerializePoseGraph`, `filename` = same base path).

### Task 1: Publish hardware health from the existing `/status` poll

Model: Codex `gpt-6.1-terra` / medium — clear spec, one package.

**Files:**
- Modify: `ros2_ws/src/vehicle_lidar/vehicle_lidar/odometry.py`
- Modify: `ros2_ws/src/vehicle_lidar/vehicle_lidar/odom_node.py`
- Modify: `ros2_ws/src/vehicle_lidar/package.xml` (exec_depend `std_msgs`)
- Test: `ros2_ws/src/vehicle_lidar/test/test_odometry.py`, `ros2_ws/src/vehicle_lidar/test/test_ros_odometry.py`

**Interfaces:**
- Produces: `fetch_status(url: str, timeout_s: float) -> tuple[dict, float]` (parsed `/status` object, acquisition monotonic time = request midpoint); `fetch_odometry` keeps its signature and is implemented as `validate_odometry(*fetch_status(...))`; `hardware_status_message(status: dict, age_s: float) -> str | None` (JSON per the wire format, `None` if > 16384 bytes or `status` is not a dict); node parameter `publish_hardware_status` (bool, default `true`); topic `/robot/hardware_status`.

- [ ] **Step 1: Write failing unit tests** in `test_odometry.py`: `test_hardware_status_message_allowlists_keys` (input with `source_revision` and `hardware` → output `status` has `hardware`, lacks `source_revision`, `version == 1`, `age_s` rounded to 3 decimals); `test_hardware_status_message_rejects_oversize` (a `resources` string of 20000 chars → `None`).
- [ ] **Step 2: Run** `python3 -m pytest -q test/test_odometry.py` in `ros2_ws/src/vehicle_lidar` → FAIL (`hardware_status_message` undefined).
- [ ] **Step 3: Implement** `fetch_status` and `hardware_status_message` in `odometry.py`; keep the 64 KiB read limit and proxy-free opener.
- [ ] **Step 4: Write failing node tests** in `test_ros_odometry.py` using its fake `/status` server: `test_health_published_with_odometry` (one GET yields one `/odom` and one `/robot/hardware_status`), `test_health_published_when_odometry_invalid` (`odometry.valid=false` → no `/odom`, health still published), `test_health_disabled_by_parameter`.
- [ ] **Step 5: Implement** in `odom_node.py`: the worker submits `fetch_status`; `poll()` publishes health from every successful fetch first, then validates and publishes odometry exactly as today. One GET per period — assert it with the fake server's request counter.
- [ ] **Step 6: Run** `colcon test --packages-select vehicle_lidar` → all pass, flake8 clean.
- [ ] **Step 7: Commit** `feat(lidar): publish ESP32 hardware status from the odometry poll`.

### Task 2: Gateway forwards hardware status and saves maps

Model: Codex `gpt-6.2-sol` / medium — async service calls across rclpy and aiohttp threads.

**Files:**
- Modify: `ros2_ws/src/vehicle_dashboard_gateway/vehicle_dashboard_gateway/gateway.py`, `protocol.py`, `package.xml` (exec_depend `std_msgs`, `slam_toolbox`), `launch/dashboard_gateway.launch.py` (arg `maps_directory`, default `~/maps`)
- Modify: `ros2_ws/src/vehicle_bringup/launch/robot_mapping.launch.py` (arg `maps_directory`, default `~/maps`, forwarded), `ros2_ws/src/vehicle_bringup/test/test_robot_mapping_launch.py`
- Create: `ros2_ws/src/vehicle_dashboard_gateway/vehicle_dashboard_gateway/hardware_status.py`
- Test: `ros2_ws/src/vehicle_dashboard_gateway/test/test_hardware_status.py`, `test/test_protocol.py`, `test/test_map_saving.py`

**Interfaces:**
- Consumes: topic and wire format above (Task 1).
- Produces: `class HardwareStatusCache` in `hardware_status.py` with `update(data: str, now: float) -> bool` (validates JSON object, `version == 1`, `status` dict) and `message(now: float) -> dict` (`{"type": "hardware_status", "payload": {...} | None}`, payload `None` after 1.5 s without an update; `age_s` = sample `age_s` + time since receipt); `map_base_path(directory: str, now: datetime) -> str` returning `<expanded dir>/map-YYYYmmdd-HHMMSS`; protocol type `save_map`.

- [ ] **Step 1: Write failing tests** `test_hardware_status.py`: `test_hardware_status_accepts_valid_and_rejects_bad_json`, `test_hardware_status_expires` (update at t=0, `message(1.4)` has payload, `message(1.6)` payload `None`), `test_age_includes_time_since_receipt`. `test_protocol.py`: `test_save_map_is_allowlisted` (extra fields rejected). `test_map_saving.py`: `test_map_base_path_format`, `test_save_map_reports_service_failure` (fake clients: SaveMap result 1 → ack error mentions "no map"; service unavailable → error).
- [ ] **Step 2: Run** the three test files → FAIL.
- [ ] **Step 3: Implement** `hardware_status.py`, `save_map` in `protocol.py`, and in `gateway.py` (robot mode only): subscribe `/robot/hardware_status` into the cache under the node lock; `_extra_messages()` appends `cache.message(time.monotonic())`; `_handle_command` for `save_map` creates the directory, calls `/slam_toolbox/save_map` then `/slam_toolbox/serialize_map` asynchronously (pattern of `_send_navigation_goal`), completes the future with `{}` only if both return `RESULT_SUCCESS`. Simulation mode: no subscription, no hardware message, `save_map` returns `{'error': 'map saving is available on the real robot'}`.
- [ ] **Step 4: Wire launches** (`maps_directory` through `robot_mapping.launch.py` → gateway include → node parameter); add `test_robot_mapping_forwards_maps_directory`.
- [ ] **Step 5: Run** `colcon test --packages-select vehicle_dashboard_gateway vehicle_bringup` → all pass (stop any running gateway first: the web-server test needs port 8765).
- [ ] **Step 6: Commit** `feat(gateway): forward hardware status and save maps`.

### Task 3: Dashboard shows hardware health and Save map in ROS sessions

Model: Codex `gpt-6.2-sol` / medium — the health model spans several modules.

**Files:**
- Modify: `dashboard/src/hooks/useRobotTelemetry.ts`, `src/types/telemetry.ts`, `src/lib/healthPanel.ts`, `src/lib/robotTwin.ts`, `src/pages/OverviewPage.tsx`, `src/pages/DetailsPage.tsx`, `src/pages/types.ts`, `src/app/App.tsx`
- Create: `dashboard/src/components/SaveMapButton.tsx`
- Test: `src/hooks/useRobotTelemetry.test.ts`, `src/lib/healthPanel.test.ts`, `src/lib/robotTwin.test.ts`, `src/pages/OverviewPage.test.tsx`, `src/pages/DetailsPage.test.tsx`

**Interfaces:**
- Consumes: gateway messages `hardware_status`, ack for `save_map`; existing `normalizeFirmwareStatus(input, receivedAt)` in `services/robotTelemetry.ts` (reuse on `payload.status`); existing `RosGatewayController.send`.
- Produces: `TelemetryState.hardware?: RobotTelemetry | null` (normalized ESP32 status, `null` when the gateway sends `null`); `TelemetryState.mode?: "simulation" | "robot"` from snapshots; hook control `saveMap(): Promise<string | null>`; `HealthPanelInput.hardware?: RobotTelemetry | null`; `PageProps.hardware?`, `PageProps.onSaveMap?`.

- [ ] **Step 1: Write failing tests:** healthPanel `combines ROS checks with hardware checks` (ros2 telemetry + hardware with `imuReady=false` → rows contain both "Localization" and "IMU"; headline counts the failing IMU); robotTwin `places hardware rows on ROS parts` (ros2 source + rows "IMU", "Motor driver", "battery" → imu/driver/battery parts available) and `marks hardware parts inapplicable in simulation` (mode simulation → imu value "Not in simulation", neutral); hook test `clears hardware when the gateway sends null` (pure helper `applyHardwareMessage(state, payload, now)` exported from the hook); OverviewPage `shows Save map in a robot session`; DetailsPage `uses hardware telemetry for the hardware cards in a ROS session`.
- [ ] **Step 2: Run** `npx vitest run` on those files → FAIL.
- [ ] **Step 3: Implement:** hook handles `hardware_status` (normalize with `normalizeFirmwareStatus`), stores `mode`, adds `saveMap` (same ack pattern as `sendLidarMotor`, 10 s timeout); healthPanel appends ESP32 `checkValues` rows from `hardware` when source is ros2 (labels unchanged so the twin mapping works) and counts them in the headline; robotTwin ros2 mapping adds the ESP32 labels to imu, battery, controller, wheels, driver, link parts, with "Not in simulation" when `mode === "simulation"`; Overview renders `SaveMapButton` (robot mode only) next to the LiDAR control; Details passes `hardware ?? telemetry` to IMU, motor, encoder and resource cards.
- [ ] **Step 4: Run** dashboard checks (Global Constraints) → all pass.
- [ ] **Step 5: Commit** `feat(dashboard): show robot hardware health and save maps in ROS sessions`.

### Task 4: Remove the 5173 operator dashboard

Model: Codex `gpt-6.1-terra` / medium — mostly deletions with a clear list; runs after Task 3 in the same worktree.

**Files:**
- Delete: `dashboard/lidarBridgePlugin.ts`, `dashboard/lidarBridgePlugin.test.ts`, `dashboard/src/lib/lidarConfig.ts` (+ test), `dashboard/src/pages/LidarPage.tsx`, `dashboard/src/pages/lidarHandshake.ts`, `dashboard/src/hooks/useLidarSummary.ts`, `dashboard/src/lib/lidarSummary.ts` (+ test)
- Modify: `dashboard/vite.config.ts` (no proxies, no plugin, no `__ROBOT_BASE_URL__`/`__LIDAR_RADAR_URL__`), `src/env.d.ts`, `src/hooks/useRobotTelemetry.ts` (drop ESP32 polling; off port 8765 → `MISSING_GATEWAY_URL` message, no requests), `src/services/robotTelemetry.ts` (drop `fetchFirmwareStatus` only), `src/app/App.tsx`, `src/layout/NoticeStack.tsx`, `src/pages/SettingsPage.tsx`, `src/pages/LidarPage.test.tsx` → `RosLidarPage.test.tsx`, `src/lib/healthPanel.ts` (drop the `lidar` summary input), `dashboard/.env.example`, `dashboard/README.md`, root `README.md`
- Modify: `ros2_ws/src/vehicle_lidar/vehicle_lidar/radar.py` and `test/test_radar.py` (remove `/api/summary`, now unused)

**Interfaces:**
- Produces: `MISSING_GATEWAY_URL` string exported from `useRobotTelemetry.ts`; `gatewaySession(port, hash)` now returns `{ token: string | null }` and the source is always `ros2`.

- [ ] **Step 1: Write failing test** `never calls a robot or radar API` (hook helper on port 5173 → state error `MISSING_GATEWAY_URL`, a spied `fetch` is never called) and update `RosLidarPage.test.tsx`.
- [ ] **Step 2: Run** → FAIL.
- [ ] **Step 3: Delete and edit** per the file list; `npm run dev` still starts Vite for component work and the README says operators use the gateway URL.
- [ ] **Step 4: Run** dashboard checks and `colcon test --packages-select vehicle_lidar` → pass; `git grep -n "VITE_ROBOT_BASE_URL\|lidarBridgePlugin\|api/robot\|api/lidar" -- dashboard README.md` → no matches outside CHANGELOG-like history.
- [ ] **Step 5: Commit** `feat(dashboard)!: remove the Vite bench dashboard`.

### P0 bench check (Claude, with the user)

Launch `robot_mapping.launch.py` with `static_directory` and `maps_directory`; open the gateway URL: twin shows IMU/driver/battery before LiDAR starts; Save map writes four files into `~/maps`; pulling Wi-Fi turns hardware parts to "No data" within 1.5 s.

---

## Phase P1 — Drive link with motion disabled (task level; detailed plan written when P0 is merged)

- **Task 5 — Firmware link protocol (pure, host-tested):** `lib/drive_link/` packet codec, HMAC-SHA256 (mbedTLS on target, a portable SHA-256/HMAC for `NATIVE_BUILD` tests), session/sequence state machine; native tests for framing, MAC failure, replay, session replacement. Codex `gpt-6.2-sol` / high.
- **Task 6 — Firmware UDP service + STATE stream:** `src/net/drive_link.*` on core 0, port 8771, `ORC_DRIVE_LINK_SECRET` in `wifi_secrets.h`, 20 Hz STATE (odometry, health, boot id, lease state), motion packets ignored behind a build flag; control deadline misses must stay 0. Codex `gpt-6.2-astra` / high — timing and concurrency on the ESP32. Depends on Task 5.
- **Task 7 — ROS `drive_bridge` (observe only):** UDP session from WSL, publishes `/odom` + TF, `/robot/hardware_status` (same wire format as Task 1), `/robot/drive_state`; `robot_mapping.launch.py drive:=true` replaces `odom_node`; fake-peer colcon tests (drop, reorder, duplicate, reconnect, boot change). Codex `gpt-6.2-sol` / medium. Parallel with Task 6 (protocol fixed by Task 5).
- Bench: STATE rate and gaps through WSL NAT under LiDAR load.

## Phase P2 — Remote teleop (task level)

- **Task 8 — Firmware lease, arming, takeover, clamps:** `lib/teleop/remote_lease.h` + `runtime_controller.h` wiring, keepalive thresholds (200 ms stop, 1 s disarm), PS4 activity takeover, envelope 0.10 m/s / 0.30 rad/s with acceleration limit; native tests. Codex `gpt-6.2-astra` / high — safety-critical control logic.
- **Task 9 — Bridge commands + mux in real launch:** 20 Hz keepalive sender, arm/disarm services, twist_mux in `robot_mapping` with `drive:=true`, gateway readiness from `/robot/drive_state`, `drive_arm`/`drive_disarm` commands. Codex `gpt-6.2-sol` / medium.
- **Task 10 — Dashboard drive panel:** Arm/Disarm/Stop, hold-to-drive (keyboard and pad), lease indicator. Codex `gpt-6.1-terra` / medium.
- Bench: wheels lifted with physical cutoff — signs, caps, Wi-Fi off, WSL suspend, browser close, PS4 takeover, reboot; last-command-to-zero ≤ 250 ms. Floor only after the user answers the open floor questions in the spec.

## Phase P3 — Nav2 goals and return home L1/L2 (task level)

- **Task 11 — Real Nav2 launch:** `nav2:=true` in `robot_mapping` with real footprint/limits ≤ firmware envelope, Collision Monitor on the Nav2 lane, live SLAM map. Codex `gpt-6.2-sol` / medium.
- **Task 12 — Return-home supervisor:** start-pose recording at first arm, 5 s dashboard-loss grace, link-quality trigger (loss > 30 % or p95 RTT > 300 ms over 3 s), Nav2 goal to start at return speed; colcon tests with fake presence/link inputs. Codex `gpt-6.2-sol` / high.
- **Task 13 — Dashboard goals and home:** click-to-goal with confirm/cancel, start-pose marker and reset, "returning home" banner with Stop/Resume. Codex `gpt-6.1-terra` / medium.

## Phase P4 — Onboard retrace L3 (task level; starts after P3 floor qualification and a physical E-stop)

- **Task 14 — Breadcrumb trail + retrace controller:** bounded trail (10 cm spacing, ≤ 20 m / 200 points), reverse path follower ≤ 0.05 m/s, hand-back on link return, PS4 override; native tests. Codex `gpt-6.2-astra` / high.
- **Task 15 — Onboard LiDAR proximity guard:** stop within 0.25 m in the travel direction from the firmware LiDAR decoder; no retrace when LiDAR is stale. Codex `gpt-6.2-astra` / high. Same worktree chain as Task 14.

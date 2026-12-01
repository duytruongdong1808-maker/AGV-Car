# Wi-Fi drive — robot test checklist (2026-11-19)

First on-robot run of P0–P3 (`docs/superpowers/plans/2026-11-18-ros-wifi-drive.md`).
Stop at the first failed step, write down what happened, and do not continue to
the floor until every lifted-wheel step passes.

## Safety rules for the whole session

- One person stands at the robot's power switch whenever the wheels can turn.
- Wheels lifted (chassis on a stand) for sections 3–5. Floor only from section 6,
  in a clear area, starting with Dashboard commands at 0.10 m/s and 0.30 rad/s.
  Firmware allows up to 0.35 m/s and 1.20 rad/s; verify those full-stick PS4
  caps with the wheels lifted before any floor use.
- Keep the PS4 paired and in hand. In **Manual**, PS4 activity takes over.
  While the Auto command lease is live, sticks/buttons/triggers/Circle are ignored
  except **Cross (✕)**:
  a fresh release-then-press stops and disarms (`ps4_estop`). PS4 can drive again
  immediately afterward; Cross is not a latched E-stop
  (`firmware/esp32_mecanum_controller/lib/teleop/remote_lease.h`,
  `firmware/esp32_mecanum_controller/lib/control_loop/runtime_controller.h`,
  `firmware/esp32_mecanum_controller/src/lidar_io/lidar_runtime.cpp`).
- Collision Monitor protects the Nav2 lane. The ESP32 directional guard checks
  Dashboard/Auto commands and PS4 Manual commands while LiDAR scans are fresh.
  With absent/stale scans, Dashboard/Auto motion is held; PS4 recovery is
  available after switching to Manual. PS4 Manual is intentionally an override
  while the scan is stale, so keep the chassis lifted and an operator at power.
- A physical E-stop is not part of this session's scope yet; P4 (onboard retrace)
  stays disabled until one exists.

The code changes described by this checklist have host-side tests, but every
check below still requires evidence from the robot. Do not use a successful
build as hardware acceptance.

## 1. Prepare (laptop)

- [ ] Choose a drive-link secret (≥ 32 ASCII characters, random). Put it in
      `firmware/esp32_mecanum_controller/include/wifi_secrets.h` as
      `#define ORC_DRIVE_LINK_SECRET "<secret>"` next to the Wi-Fi SSID.
- [ ] In WSL: `mkdir -p ~/.config/orc_k2`, write the same secret as the first line
      of `~/.config/orc_k2/drive_link_secret`, `chmod 600` it.
- [ ] `cd firmware/esp32_mecanum_controller && pio test -e native && pio run -e s3_serial`.
- [ ] `cd dashboard && npm ci && npm run build`.
- [ ] In WSL: `cd ros2_ws && colcon build --symlink-install && source install/setup.bash`.
- [ ] Measure the LiDAR mount (x, y, z relative to `base_footprint`, roll/pitch/yaw),
      or record the current estimate `0.200 0 0.1005` / `0 0 0`.
      x/y were measured on 2026-11-19; z = 0.0655 above `base_link` + 0.035
      `base_link` height. z and rpy still need measurement
      (`config/robot/robot_params_real.yaml`,
      `ros2_ws/src/vehicle_bringup/launch/robot_mapping.launch.py`).

## 2. Flash and link up (no motion)

- [ ] Complete passive discovery with motor power disconnected and no flashing
      ([first connection](../firmware/first-connection-checklist.md)). Then, for
      this authorized flashing stage, close any serial monitor and standalone
      radar; flash `s3_serial` over USB with PlatformIO's configured layout.
      Read back and match image identity before motion
      ([build identity](../firmware/build-identity.md)).
- [ ] Update the ROS bridge together with firmware: both must use protocol v3
      CHALLENGE/JOIN (`firmware/esp32_mecanum_controller/lib/drive_link/protocol.h`,
      `ros2_ws/src/vehicle_robot_link/vehicle_robot_link/drive_link.py`).
- [ ] Serial log shows the Wi-Fi IP and no "Drive link disabled" line.
- [ ] Unplug hub USB and use robot battery power; retain the separate regulated
      external 5 V LiDAR/TB6612 supply, never connect it to the battery rail
      (`firmware/esp32_mecanum_controller/docs/hardware/lidar-specification.md`).
      Check dashboard battery > 0 V later.
- [ ] Launch (robot IP from the serial log):

      ros2 launch vehicle_bringup robot_mapping.launch.py \
        robot_host:=<IP> lidar_xyz:="<x y z>" lidar_rpy:="<r p y>" \
        static_directory:=/mnt/d/mecanum-autonomous-robot/dashboard/dist \
        drive:=true nav2:=true rviz:=false

- [ ] Open `http://127.0.0.1:8765/` (one tab only).
- [ ] Overview: hardware health shows IMU, motor driver, battery before LiDAR starts.
- [ ] Drive panel shows "Linked · Disarmed"; `ros2 topic hz /odom` ≈ 20 Hz;
      `/robot/drive_state` `loss` near 0 and `rtt_ms_p95` noted: ______ ms.

## 3. LiDAR and map (wheels lifted)

- [ ] Before Start LiDAR, verify RX GPIO9 / PWM GPIO8, external TB6612 on Grove
      D5/D6 (`firmware/esp32_mecanum_controller/include/hardware_map.h`). Use
      regulated external 5 V for LiDAR/TB6612, never the battery rail; follow
      `firmware/esp32_mecanum_controller/docs/hardware/lidar-specification.md`.
- [ ] Identify the M4 load, verify its rating, and guard it before the first
      START. GPIO14 IN1 HIGH / GPIO13 IN2 LOW drives M4 full on whenever LiDAR
      runs, independently of the LiDAR PWM ceiling; both pins are LOW at boot
      and on LiDAR emergency stop
      (`firmware/esp32_mecanum_controller/src/drivers/local_motor_pwm.h`,
      `firmware/esp32_mecanum_controller/src/lidar_io/lidar_runtime.cpp`).
- [ ] Keep the default LiDAR target at 5 Hz (accepted range 5–6 Hz;
      `firmware/esp32_mecanum_controller/docs/hardware/lidar-specification.md`).
- [ ] Start LiDAR on Overview → "Running · started from dashboard", map appears.
- [ ] Save map → four files in `~/maps` (`.pgm`, `.yaml`, `.posegraph`, `.data`).

## 4. Arm and drive (wheels lifted, someone at the power switch)

- [ ] Arm → "Linked · Armed". If arming is refused with `ps4_takeover` while nobody
      touches the PS4, note the trigger values (analog trigger resting above zero).
- [ ] Hold W: wheels spin forward; S back; A/D strafe; Q/E rotate. Note any wrong
      sign per wheel: ______
- [ ] Release → wheels stop immediately.
- [ ] Measure last-command-to-zero when releasing (target ≤ 250 ms): ______ ms.
- [ ] In Manual, hold W and touch a PS4 stick → remote disarms at once, PS4 drives
      (`firmware/esp32_mecanum_controller/lib/teleop/remote_lease.h`).
- [ ] With wheels lifted, at full PS4 translation stick (including diagonal)
      and full yaw stick, verify firmware caps: translation ≤ 0.35 m/s and
      |yaw| ≤ 1.20 rad/s.
      Record observed maxima: ______ m/s, ______ rad/s
      (`firmware/esp32_mecanum_controller/include/hardware_map.h`).
- [ ] Re-arm with PS4 released; select Auto and a goal. Verify `auto_locked`;
      sticks, Circle and L2/R2 cannot take over or toggle LiDAR, and the conveyor
      is stopped, including if it was running before Auto
      (`firmware/esp32_mecanum_controller/lib/control_loop/runtime_controller.h`,
      `firmware/esp32_mecanum_controller/src/lidar_io/lidar_runtime.cpp`).
- [ ] In Auto, release then press Cross (✕) → stop + disarm, reason `ps4_estop`,
      goal cancelled, fallback to Manual. Confirm PS4 can drive again immediately
      without a latched E-stop reset; release sticks after this check
      (`firmware/esp32_mecanum_controller/lib/control_loop/runtime_controller.h`,
      `ros2_ws/src/vehicle_dashboard_gateway/vehicle_dashboard_gateway/gateway.py`).
- [ ] Re-arm, select Auto and a goal; switch Auto → Manual → stop + cancel goal,
      remain armed (`ros2_ws/src/vehicle_dashboard_gateway/vehicle_dashboard_gateway/gateway.py`).
- [ ] Stop button while holding W → stop + "Linked · Disarmed".

## 5. Failure cases (wheels lifted, re-arm before each case)

- [ ] Separately test Return home without home: in a fresh supervisor session,
      arm without a map pose and verify home is unset; request Return home →
      "No home pose is set", no motion. Do not use a disconnect to test this
      (`ros2_ws/src/vehicle_robot_link/vehicle_robot_link/return_home.py`,
      `ros2_ws/src/vehicle_robot_link/vehicle_robot_link/return_home_node.py`).
- [ ] Before **every** disconnect or return-home test below and in section 6,
      confirm home is set and displayed. Home is recorded only on an arm edge
      with a map pose while unset, or via Set home; merely obtaining a pose
      while already armed does not set home. If needed, Set home or disarm and
      re-arm with a fresh map pose
      (`ros2_ws/src/vehicle_robot_link/vehicle_robot_link/return_home.py`,
      `ros2_ws/src/vehicle_robot_link/vehicle_robot_link/return_home_node.py`).
- [ ] With home displayed, close the dashboard tab for 10 s with the robot
      **disarmed** → LiDAR motor stops within ~5 s; reopen the URL. This checks
      the LiDAR lease separately from the armed L1 return below
      (`firmware/esp32_mecanum_controller/src/lidar_io/lidar_runtime.cpp`).
- [ ] With fresh LiDAR and wheels lifted, command toward a box until the guard
      stops motion. Command reverse and then a clear strafe; each safe direction
      should be available without clearing the guard manually. Record the
      direction, command, scan sequence and observed gap: ______
      (`firmware/esp32_mecanum_controller/lib/lidar/proximity_guard.h`).
- [ ] After that stop, keep the same direction commanded while removing the
      obstacle from view. Verify the first distinct clear scan keeps the hold
      and the second distinct clear scan permits motion. Record elapsed time:
      ______ ms (about 400 ms at the 5 Hz target).
- [ ] Stop LiDAR or wait until its scan is stale. Dashboard/Auto motion must
      remain stopped. In Auto, PS4 sticks remain ignored; switch to Manual, then
      confirm PS4 recovery works as the stale-scan override. With fresh scans,
      verify PS4 motion toward an obstacle is blocked and reverse/strafe away is
      allowed.
- [ ] In Manual, armed and holding W with PS4 released, induce a controlled short command interruption
      (200–999 ms, measured at the lease): stop, stay armed, resume on fresh
      commands. Record gap: ______ ms. Do not use an unmeasured Wi-Fi toggle
      as evidence of this boundary
      (`firmware/esp32_mecanum_controller/lib/teleop/remote_lease.h`,
      `firmware/esp32_mecanum_controller/test/test_remote_lease.cpp`).
- [ ] Hold W, turn laptop Wi-Fi off for ≥ 1 s → stop at ~200 ms, disarm at 1 s;
      restore Wi-Fi → stay disarmed, re-arm required. Repeat with an Auto goal
      instead of W; confirm the PS4 lock drops when the command lease goes stale
      (`firmware/esp32_mecanum_controller/lib/teleop/remote_lease.h`,
      `firmware/esp32_mecanum_controller/test/test_remote_lease.cpp`).
- [ ] Suspend WSL (`wsl --shutdown` from PowerShell) → wheels stop; robot disarms.
- [ ] Reboot the robot while armed → comes back disarmed.
- [ ] Auto IMU/odometry fault → stop + disarm with reason `odom_fault`; recovery
      needs re-arm. Manual remains unaffected by this fault. **Verify when a
      fault can be induced**: no documented safe fault-injection diagnostic was
      found; do not unplug powered hardware to provoke it
      (`firmware/esp32_mecanum_controller/lib/control_loop/runtime_controller.h`,
      `firmware/esp32_mecanum_controller/lib/teleop/remote_lease.h`;
      intended parallel fault fix).
- [ ] With home displayed, armed in Auto and **not** holding a key, close the
      dashboard → fallback to Manual; after 5 s absent, L1 return home starts.
      On lifted wheels confirm commanded motion, then Stop from the reopened
      dashboard or take over with PS4 in Manual
      (`ros2_ws/src/vehicle_dashboard_gateway/vehicle_dashboard_gateway/gateway.py`,
      `ros2_ws/src/vehicle_robot_link/vehicle_robot_link/return_home.py`;
      intended parallel Auto-close fix).

## 6. Floor (clear area, supervised)

- [ ] Teleop around the room at 0.10 m/s while mapping; map grows; Save map.
- [ ] Select Auto, click a goal 1–2 m away, confirm → Nav2 drives there; Cancel works mid-way.
- [ ] Place an obstacle on the path → Collision Monitor / Nav2 stops or detours.
- [ ] Set home and confirm it is displayed; drive away, Return home → robot drives
      back at half speed (`ros2_ws/src/vehicle_robot_link/vehicle_robot_link/return_home.py`).
- [ ] Confirm home is displayed, then close dashboard while armed in Auto →
      fallback to Manual, L1 return after 5 s (same acceptance as section 5).
- [ ] During a return in Manual, PS4 stick → return ends, PS4 drives, no automatic
      resume. In Auto, use release-then-press Cross to stop + disarm instead
      (`ros2_ws/src/vehicle_robot_link/vehicle_robot_link/return_home.py`,
      `firmware/esp32_mecanum_controller/lib/teleop/remote_lease.h`).
- [ ] Measure physical stop distance from the release/stop event: ______ m;
      record starting speed, surface and load: ______.

## Record

Firmware commit: ______  ROS/dashboard commit: ______  Robot IP: ______

Under concurrent LiDAR/drive load, record:

- STATE gap max: ______ ms; `/odom` gap max: ______ ms.
- Control deadline misses: ______ (must be **0**;
  `firmware/esp32_mecanum_controller/lib/control_loop/runtime_controller.h`).
- Last-command-to-zero: ______ ms; physical stop distance: ______ m.
- P3 p99 command latency: ______ ms (must be **≤ 100 ms**;
  `docs/superpowers/specs/2026-11-18-ros-wifi-drive-design.md`, P3 acceptance).
- p95 RTT echo: ______ ms. This is not actuation latency: it measures echoed
  CMD timing, not motor response; record the actuation measurement method:
  ______ (`ros2_ws/src/vehicle_robot_link/vehicle_robot_link/session.py`).

Issues found:

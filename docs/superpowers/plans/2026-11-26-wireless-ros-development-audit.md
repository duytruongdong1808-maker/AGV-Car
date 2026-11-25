# Wireless ROS Development Audit and Plan

> **For agentic workers:** The user asked for an audit followed by implementation of WIFI-01 and WIFI-02 in this session. Use `superpowers:executing-plans` and `superpowers:test-driven-development` for those code changes. Keep hardware-only acceptance marked as required until it is run on the robot.

**Goal:** Audit the current branch against the wireless ROS master plan and begin the motor-control and safety work without assuming hardware behavior.

**Architecture:** Keep the ESP32 as the final motor and safety authority. Reuse the existing authenticated UDP drive link, single ROS command mux, Nav2 collision monitor, LiDAR scan path, and dashboard gateway. Use the existing `s3_wheel_test` image for a repeatable lifted-wheel calibration procedure; do not enable feedforward or yaw correction without measurements.

**Tech Stack:** ESP32-S3, C++17/PlatformIO, ROS 2 Jazzy/Nav2/SLAM Toolbox, Python, React/Vite.

**Spec:** User-provided “AGV Mecanum — Wireless ROS 2 Development Master Plan”; supporting repository design: `docs/superpowers/specs/2026-11-25-autonomous-mapping-design.md`.

## Global Constraints

- ESP32 retains the final safety authority over every motor command.
- Do not disable collision protection to address a motion lockout.
- Exploration sends goals through Nav2 and the existing command arbitration path; it never commands motors directly.
- Do not automatically resume motion after reconnect or emergency stop without a new valid command.
- Do not claim hardware validation or PASS without measurements from the robot.
- Preserve existing user changes in `ros2_ws/src/vehicle_navigation/rviz/navigation.rviz` and the untracked `.claude/` directory.
- Do not merge or rebase this branch into `main` or `android-integration`.

## Review Focus

- **Encoder topology:** The installed board uses E1 and E2 only; per-wheel PID is not available. Keep control changes compatible with two rear encoders and the gyro.
- **Geometry provenance:** Real wheel radius and wheelbase are nonzero, but `robot_params_real.yaml` calls them user-confirmed/refinable while the bring-up checklist says to retain zero sentinels until measured. Do not change or treat them as validated until this conflict is resolved.
- **LiDAR freshness:** Dashboard/Auto motion must not continue blindly on stale scans. The user chose to retain PS4 as a manual recovery override when LiDAR is stale.
- **Auto lock:** An armed Auto session stays PS4-locked through command lease expiry and safety holds; PS4 sticks remain ignored except for the existing Cross stop. Manual recovery requires an explicit switch to Manual.
- **Physical limits:** Unit tests do not establish actual stop distance, motor direction, mapping quality, or 2 m straight-line accuracy.

---

## Branch Audit Snapshot

Audit date: 2026-11-26. Branch: `feat/dashboard-glass-redesign`, one commit ahead of `origin/feat/dashboard-glass-redesign`. The ahead commit adds the autonomous-mapping design and plan. Existing user changes are present in `navigation.rviz` and `.claude/`; neither was modified. No tests were run during this read-only audit.

Execution ruling: Work in the named branch in place. Creating a second worktree would move implementation away from the user-specified branch and require carrying user-owned working-tree state across; scope all edits and commits to this plan instead.

| Task | Current implementation | Remaining work | Priority | Dependencies | Verification |
| --- | --- | --- | --- | --- | --- |
| WIFI-01 Motor Control | Mecanum mapping, desaturation, E1/E2 odometry, gyro feedback, per-wheel feedforward, and yaw-rate PID exist. Feedforward and yaw-rate PID are disabled. | No hardware root cause for straight-line drift is established. Make the documented per-wheel sweep executable; resolve geometry provenance; tune only from measurements. | P0 | First phase | Native tests and `s3_wheel_test` build; then 3 supervised 2 m runs recording cross-track error and yaw. Hardware status: **Required**. |
| WIFI-02 Safety & Obstacle Avoidance | ESP32 has a direction-aware translation guard, a conservative full-footprint rotation check, a 500 ms scan freshness limit, 200 ms stop and 1 s disarm leases, STOP and PS4 Cross stop paths. Reverse/strafe escape is tested for remote motion. | Remote commands currently fail open on absent/stale LiDAR; PS4 bypasses the guard; Auto PS4 lock is released by proximity hold and by command lease expiry. Apply freshness policy, check fresh-scan PS4 motion, and preserve Auto lock. Geometry/stop distance need bench evidence. | P0 | WIFI-01 source work; no hardware dependency for host logic | Native regression tests; then bench with wheels lifted, cutoff operator present, fresh/stale scans and manual recovery. Hardware status: **Required**. |
| WIFI-03 Wireless ROS & SLAM | Wi-Fi v3 authenticated drive link, TCP LiDAR, `/scan`, `/odom`, `/map`, SLAM, mutually exclusive TF publishers, map save/load, and localization are implemented. | Hardware reliability, packet/scan quality, timestamps, 5 Hz operation, TF accuracy, mapping quality, and a 30-minute run are unverified. `time_increment` is zero; LDS02RR range assumptions differ between docs/config. | P0 | WIFI-01, WIFI-02 | ROS package tests and headless acceptance, followed by rosbag/log evidence and a supervised 30-minute hardware run. |
| WIFI-04A Auto Navigation | Nav2 MPPI, real-robot command mux, Collision Monitor, dashboard goals, cancel, mode switching, and Return Home are implemented; Gazebo acceptance exists. | Real-robot validation is outstanding. Real launch starts Nav2 alongside SLAM without the simulation readiness gate; startup readiness lacks a real-launch test. | P0 | WIFI-01–03 | Headless acceptance first; then goal/obstacle/takeover/Return Home checklist on hardware. |
| WIFI-04B Auto Mapping | No frontier/exploration implementation exists. A 2026-11-25 design and unchecked implementation plan are present. The design reuses a gateway-owned session and existing Nav2 goal path rather than adding another velocity authority. | Implement frontier selection, Nav2 known-space exploration behavior, gateway session and cancellation, dashboard status/actions, simulation tests, and honest partial-completion reporting. | P0 | WIFI-01–03 and WIFI-04A | Unit and Gazebo tests, then supervised hardware exploration. |
| WIFI-05 Stable Release | Firmware and dashboard checks run in CI; ROS tests and Gazebo acceptance scripts exist locally. | ROS build/test and simulation acceptance are not in CI; full end-to-end checks, documentation reconciliation, test reports, and Android baseline handoff remain. | P0 | WIFI-01–04 | Firmware, dashboard, colcon, Gazebo acceptance, and end-to-end evidence. No merge/rebase to Android branch. |

## Findings and Decisions

1. **Straight-line drift is not yet attributable to a source defect.** Wheel duty is open-loop. Feedforward and yaw-rate correction are present but disabled, and only the two rear wheels have encoders. Motor deadband, wheel speed mismatch, floor friction/load, signs, geometry, and measured yaw must be separated by hardware data before tuning.
2. **The feedforward procedure is not executable as written.** `docs/hardware/drive-tuning.md` directs the operator to sweep motor duty through the diagnostic console, but that console explicitly never drives motors. `s3_wheel_test` currently permits only fixed 15%/750 ms pulses.
3. **There is a stale-scan safety gap.** `RuntimeController::guard_proximity()` ignores missing or older-than-500 ms scans. Nav2's source timeout protects only the Nav2 lane; direct Dashboard commands do not receive that protection.
4. **Auto lock can be lost while Auto is armed.** `RemoteLease::hold()` clears `auto_locked`, and `auto_locked` also currently depends on a fresh command lease. `RuntimeController` can then select a live PS4 command while a proximity or lease stop is active. Existing tests cover neither combination.
5. **PS4 bypass is an explicit recovery trade-off.** The user chose to keep PS4 as a manual recovery override when LiDAR is stale. With a fresh scan, PS4 commands will be checked directionally. An armed Auto session remains locked to PS4 movement except for the existing Cross emergency stop; PS4 recovery is available after an explicit switch to Manual.
6. **The bench checklist has stale speed claims.** It expects 0.10 m/s and 0.30 rad/s from full PS4 input, while current firmware profile and tests deliberately restore 0.35 m/s and 1.20 rad/s. Preserve the current limits during this work; reconcile the checklist before hardware use.
7. **Additional audit gaps:** estimated footprint/LiDAR yaw, conflicting LDS02RR range assumptions, no real-launch Nav2 readiness gate, and an older Wi-Fi plan note that says odometry covariance is missing although current `drive_bridge` publishes covariance and tests it.

## Implementation Plan

### Task 1: Make the lifted-wheel calibration repeatable

**Files:**
- Modify: `firmware/esp32_mecanum_controller/src/tools/wheel_test.cpp`
- Modify: `firmware/esp32_mecanum_controller/platformio.ini`
- Create: `firmware/esp32_mecanum_controller/lib/calibration/wheel_test_command.h`
- Create: `firmware/esp32_mecanum_controller/test/test_wheel_test_command.cpp`
- Modify: `docs/hardware/drive-tuning.md`

**Interface:** Add a pure parser for `PULSE <wheel 1-4> <duty 1-100> <duration_ms 100-10000>`; accept a pulse only after the existing `ARM` command. Each pulse drives one wheel, stops on timeout or any serial input, and disarms afterward. Report E1/E2 encoder deltas for the two encoder wheels; M1/M2 remain a visual-mark revolution count because they have no encoders.

- [ ] Add `WheelTestCommand.ParsesPulse`, `RejectsInvalidWheel`, `RejectsInvalidDuty`, `RejectsInvalidDuration`, and `RejectsMalformedOrTrailingTokens` in `test/test_wheel_test_command.cpp`.
- [ ] Assert `PULSE 1 15 1000` parses to wheel index 0, 15 percent duty, and 1000 ms; every malformed/out-of-range input returns false.
- [ ] Run `GTEST_FILTER="WheelTestCommand.*" pio test -e native`; expected: the parser test fails because the command parser is not implemented. PlatformIO's `--filter` selects test environments, not GoogleTest cases.
- [ ] Run the native firmware test suite and `pio run -e s3_wheel_test`; expected: all tests pass and the one-wheel image builds.
- [ ] Update the drive-tuning procedure to use this isolated image, record all four wheel curves, and separate lifted-wheel calibration from floor tracking runs.
- [ ] Do not set measured gains or enable feedforward/yaw correction without real measurements.
- [ ] Commit only Task 1 files as `feat(firmware): add repeatable wheel calibration sweep`.

### Task 2: Close the remote stale-LiDAR and Auto-lock gaps

**Files:**
- Modify: `firmware/esp32_mecanum_controller/lib/control_loop/runtime_controller.h`
- Modify: `firmware/esp32_mecanum_controller/lib/teleop/remote_lease.h`
- Modify: `firmware/esp32_mecanum_controller/test/test_runtime_controller.cpp`

**Behavior:** Hold nonzero Dashboard/Auto commands when the scan is absent or older than 500 ms. Keep Auto's PS4 lock while the Auto session is armed, independent of command lease age or safety holds; a fresh Manual-mode command or disarm ends the lock. When the scan is fresh, apply the directional guard to both the remote command and PS4 Manual command. When the scan is stale, preserve the user's PS4 Manual recovery override; Auto ignores PS4 movement and still accepts the existing Cross emergency stop. Do not add a new motor-command path.

- [ ] Add failing tests `StaleOrMissingScanHoldsRemoteMotion`, `StaleScanAllowsPs4RecoveryInManualMode`, `FreshScanBlocksPs4MotionTowardObstacle`, `FreshScanAllowsPs4MotionAwayFromObstacle`, `AutoLockSurvivesProximityHoldAndIgnoresPs4Movement`, and `AutoLockSurvivesLeaseStopAndIgnoresPs4Movement` in `test/test_runtime_controller.cpp`.
- [ ] Assert remote output is zero on absent/stale scan while remaining armed; stale PS4 Manual recovery moves; fresh PS4 motion toward/away from a detected obstacle is blocked/allowed; armed Auto remains locked and stopped through holds/timeouts despite active PS4 sticks.
- [ ] Run `GTEST_FILTER="RuntimeRemoteTest.*" pio test -e native`; expected: the new safety regressions fail against the current behavior.
- [ ] Implement the smallest state/selection changes in the existing runtime and lease.
- [ ] Run the native firmware suite and build `s3_serial`; expected: all tests pass and the board image builds.
- [ ] Commit only Task 2 files as `fix(safety): guard stale lidar and preserve auto lock`.

### Task 3: Reconcile documentation after code verification

- [ ] Modify only `docs/hardware/2026-11-19-wifi-drive-bench-checklist.md` to match the verified stale-LiDAR/PS4/Auto behavior and current firmware speed limits.
- [ ] Keep the estimated/confirmed geometry conflict visible; do not alter measurement constants or claim hardware validation.
- [ ] Keep the user-owned `navigation.rviz` change and `.claude/` untouched.
- [ ] Commit the bench-checklist update as `docs(hardware): align Wi-Fi safety checklist`.

Later stable-release documentation work: reconcile the old bridge-covariance note and LiDAR range assumptions during WIFI-05, after reviewing source and hardware data.

## Hardware Validation Required

- Lift chassis, have an operator at the power switch, and use the isolated wheel-test firmware before floor tests.
- Check all four wheel signs, E1/E2 encoder signs, motor sweep/deadband and IMU yaw polarity/bias.
- After measured tuning, perform at least three supervised 2 m forward runs and record cross-track drift and yaw for each.
- With fresh scans, test forward/reverse/strafe/diagonal/rotation against obstacles; with stale scans, verify remote stop and PS4 manual recovery.
- Verify Wi-Fi loss, LiDAR loss, STOP, Cross, Auto lock, reconnect, and no unintended automatic restart.
- Do not claim the physical emergency-stop requirement is satisfied: the repository checklist states there is no independent hardware E-stop.

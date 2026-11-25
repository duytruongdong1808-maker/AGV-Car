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
- **LiDAR freshness and hysteresis:** Dashboard/Auto motion must not continue blindly on stale scans, including very small nonzero twists. Use monotonic scan-sequence age across the 32-bit microsecond rollover. Require two distinct fresh clear scans before releasing a proximity stop on the same heading; a materially changed heading that the current scan judges safe remains available immediately. The user chose to retain PS4 as a manual recovery override when LiDAR is stale.
- **Auto lock:** A live Auto command stays PS4-locked through a safety hold. Preserve the existing, tested behavior that a 200 ms Auto command lease stop returns control to PS4; manual recovery from stale LiDAR requires an explicit switch to Manual.
- **Emergency stop restart:** Do not replay the cached PS4 packet that pressed Cross, including wheel or conveyor inputs; wait for a new non-Cross PS4 packet before local motion resumes.
- **Calibration stop:** The wheel-sweep image must verify each STOP transaction before it reports stopped or permits another ARM.
- **Physical limits:** Unit tests do not establish actual stop distance, motor direction, mapping quality, or 2 m straight-line accuracy.

---

## Branch Audit Snapshot

Audit date: 2026-11-26. Branch: `feat/dashboard-glass-redesign`, one commit ahead of `origin/feat/dashboard-glass-redesign` at audit start. The ahead commit adds the autonomous-mapping design and plan. Existing user changes are present in `navigation.rviz` and `.claude/`; neither was modified. No tests were run during the read-only audit. The implementation status below includes the verified WIFI-01 and WIFI-02 changes made after that audit.

Execution ruling: Work in the named branch in place. Creating a second worktree would move implementation away from the user-specified branch and require carrying user-owned working-tree state across; scope all edits and commits to this plan instead.

| Task | Current implementation | Remaining work | Priority | Dependencies | Verification |
| --- | --- | --- | --- | --- | --- |
| WIFI-01 Motor Control | Mecanum mapping, desaturation, E1/E2 odometry, gyro feedback, per-wheel feedforward, and yaw-rate PID exist. Feedforward and yaw-rate PID remain disabled. A bounded one-wheel sweep command and procedure now exist, with the documented numeric port shortcut retained. | Straight-line drift still has no proven hardware root cause. Collect wheel sweeps, resolve geometry provenance, tune from measurements, then perform 3 supervised 2 m runs. Hardware status: **Required**. | P0 | First phase | Final native suite: 351/351; `s3_wheel_test` build: pass. Hardware runs still required. |
| WIFI-02 Safety & Obstacle Avoidance | ESP32 holds every nonzero Dashboard/Auto twist on absent/stale LiDAR; freshness uses monotonic scan-sequence age observed while idle plus the source timestamp. Fresh remote and PS4 Manual motion is directionally checked. Safety holds preserve Auto lock; same-heading release needs two distinct clear sequences, while a guard-approved changed heading is immediate. Cross/Dashboard STOP now gate cached PS4 input until a new report. | Geometry, self-return filtering, physical stop distance, PS4 stale-scan override, and stop behavior still need hardware validation. Physical E-stop is absent. | P0 | WIFI-01 source work; no hardware dependency for host logic | Final native suite: 351/351; `s3_serial` and `s3_wheel_test` builds pass. Bench and floor tests remain required. |
| WIFI-03 Wireless ROS & SLAM | Wi-Fi v3 authenticated drive link, TCP LiDAR, `/scan`, `/odom`, `/map`, SLAM, mutually exclusive TF publishers, map save/load, and localization are implemented. | Hardware reliability, packet/scan quality, timestamps, 5 Hz operation, TF accuracy, mapping quality, and a 30-minute run are unverified. `time_increment` is zero; LDS02RR range assumptions differ between docs/config. | P0 | WIFI-01, WIFI-02 | ROS package tests and headless acceptance, followed by rosbag/log evidence and a supervised 30-minute hardware run. |
| WIFI-04A Auto Navigation | Nav2 MPPI, real-robot command mux, Collision Monitor, dashboard goals, cancel, mode switching, and Return Home are implemented; Gazebo acceptance exists. | Real-robot validation is outstanding. Real launch starts Nav2 alongside SLAM without the simulation readiness gate; startup readiness lacks a real-launch test. | P0 | WIFI-01–03 | Headless acceptance first; then goal/obstacle/takeover/Return Home checklist on hardware. |
| WIFI-04B Auto Mapping | No frontier/exploration implementation exists. A 2026-11-25 design and unchecked implementation plan are present. The design reuses a gateway-owned session and existing Nav2 goal path rather than adding another velocity authority. | Implement frontier selection, Nav2 known-space exploration behavior, gateway session and cancellation, dashboard status/actions, simulation tests, and honest partial-completion reporting. | P0 | WIFI-01–03 and WIFI-04A | Unit and Gazebo tests, then supervised hardware exploration. |
| WIFI-05 Stable Release | Firmware and dashboard checks run in CI; ROS tests and Gazebo acceptance scripts exist locally. | ROS build/test and simulation acceptance are not in CI; full end-to-end checks, documentation reconciliation, test reports, and Android baseline handoff remain. | P0 | WIFI-01–04 | Firmware, dashboard, colcon, Gazebo acceptance, and end-to-end evidence. No merge/rebase to Android branch. |

## Findings and Decisions

1. **Straight-line drift is not yet attributable to a source defect.** Wheel duty is open-loop. Feedforward and yaw-rate correction are present but disabled, and only the two rear wheels have encoders. Motor deadband, wheel speed mismatch, floor friction/load, signs, geometry, and measured yaw must be separated by hardware data before tuning.
2. **The feedforward procedure is executable but still unmeasured.** `s3_wheel_test` accepts bounded one-wheel pulses, reports E1/E2 deltas, and preserves the `1`–`4` mapping shortcut. The documented gain uses effective slope `k_i(1-b_i)`, and compensation verification goes through `s3_serial`. No measurement or gain has been entered.
3. **The stale-scan safety gap is fixed in code.** Nonzero remote Dashboard/Auto commands stop on absent/stale scans. Scan sequence age is observed during idle using the 64-bit monotonic clock, so a retained sequence cannot become fresh at `micros()` rollover. Nav2's collision monitor remains on its lane; ESP32 remains final authority.
4. **Proximity recovery is guarded.** Auto lock remains during a live lease's safety hold; same-heading resumption needs two distinct clear scan sequences; a materially changed heading is allowed immediately if the current scan says it is safe. The existing 200 ms Auto lease takeover remains green.
5. **PS4 bypass is an explicit recovery trade-off.** The user chose to keep PS4 as a manual recovery override when LiDAR is stale. Require an explicit switch to Manual, apply the directional guard while the scan is fresh, and leave Auto's existing Cross emergency stop intact.
6. **The bench checklist is reconciled.** The floor starting command is 0.10 m/s/0.30 rad/s; full PS4 firmware limits are 0.35 m/s/1.20 rad/s and are checked with wheels lifted.
7. **Cross/Dashboard STOP no longer replays a cached PS4 command.** Wheels and conveyor remain suppressed until a newer, non-Cross PS4 report arrives.
8. **Wheel pulse STOP is confirmed before rearming.** An unconfirmed STOP tells the operator to use the power cutoff; documented mapping shortcuts work again.
9. **Later audit gaps:** estimated footprint/LiDAR yaw, conflicting LDS02RR range assumptions, no real-launch Nav2 readiness gate, and an older Wi-Fi plan note that says odometry covariance is missing although current `drive_bridge` publishes covariance and tests it.

## Implementation Plan

### Task 1: Make the lifted-wheel calibration repeatable

**Files:**
- Modify: `firmware/esp32_mecanum_controller/src/tools/wheel_test.cpp`
- Modify: `firmware/esp32_mecanum_controller/platformio.ini`
- Create: `firmware/esp32_mecanum_controller/lib/calibration/wheel_test_command.h`
- Create: `firmware/esp32_mecanum_controller/test/test_wheel_test_command.cpp`
- Modify: `docs/hardware/drive-tuning.md`

**Interface:** Add a pure parser for `PULSE <wheel 1-4> <duty 1-100> <duration_ms 100-10000>`; accept a pulse only after the existing `ARM` command. Preserve `ARM` plus a single `1`–`4` shortcut at 15% for 750 ms. Each pulse drives one wheel, stops on timeout or any serial input, and disarms afterward. Report E1/E2 encoder deltas for the two encoder wheels; M1/M2 remain a visual-mark revolution count because they have no encoders.

- [x] Add `WheelTestCommand.ParsesPulse`, `ParsesLegacyPortShortcut`, `RejectsInvalidWheel`, `RejectsInvalidDuty`, `RejectsInvalidDuration`, `RejectsMalformedOrTrailingTokens`, and stop-confirmation coverage in `test/test_wheel_test_command.cpp`.
- [x] Assert `PULSE 1 15 1000` parses to wheel index 0, 15 percent duty, and 1000 ms; every malformed/out-of-range input returns false.
- [x] Observe RED, then GREEN: `GTEST_FILTER="WheelTestCommand.*" pio test -e native` → 5/5.
- [x] Run the native firmware test suite and `pio run -e s3_wheel_test` → 339/339 tests and image build pass.
- [x] Update the drive-tuning procedure to use this isolated image, record all four raw wheel curves, give the corrected normalized feedforward gain formula, and use `s3_serial` on the stand to verify compensated output through the production control path.
- [x] Do not set measured gains or enable feedforward/yaw correction without real measurements.
- [x] Commit only Task 1 files as `feat(firmware): add repeatable wheel calibration sweep` (`f5f153d`).

### Task 2: Close the remote stale-LiDAR and Auto-lock gaps

**Files:**
- Modify: `firmware/esp32_mecanum_controller/lib/control_loop/runtime_controller.h`
- Modify: `firmware/esp32_mecanum_controller/lib/teleop/remote_lease.h`
- Modify: `firmware/esp32_mecanum_controller/test/test_runtime_controller.cpp`

**Behavior:** Hold nonzero Dashboard/Auto commands when the scan is absent or older than 500 ms. Keep Auto's PS4 lock through a proximity/stale-scan hold while the Auto command lease is fresh. Preserve the existing behavior that a 200 ms Auto lease stop returns control to PS4. When a proximity stop has latched, require two distinct fresh clear scan sequences before resuming the same direction; a changed direction that passes the guard is allowed immediately. When the scan is fresh, apply the directional guard to both the remote command and PS4 Manual command. When the scan is stale, preserve the user's PS4 recovery override after an explicit switch to Manual; Auto ignores PS4 movement and still accepts the existing Cross emergency stop. Do not add a new motor-command path.

- [x] Add failing tests for stale/missing scans, the two-clear-scan latch, stale Manual PS4 recovery, fresh-scan PS4 direction checks, and Auto lock during proximity holds in `test/test_runtime_controller.cpp`.
- [x] Assert absent/stale remote commands stop while remaining armed; same-direction motion requires two distinct clear scan sequences; guard-approved escape direction is immediate; stale PS4 Manual recovery works; fresh PS4 motion toward/away from an obstacle is blocked/allowed; Auto stays locked through a safety hold. Existing 200 ms Auto lease takeover remains green.
- [x] Observe RED, then GREEN: `GTEST_FILTER="RuntimeRemoteTest.*" pio test -e native` → 33/33.
- [x] Run the native firmware suite and build `s3_serial` → 343/343 tests and board build pass.
- [x] Commit only Task 2 source/tests as `fix(safety): guard stale lidar and preserve auto lock` (`f2f9063`).

### Task 3: Reconcile documentation after code verification

**Files:**
- Modify: `docs/hardware/drive-tuning.md`
- Modify: `docs/hardware/2026-11-19-wifi-drive-bench-checklist.md`
- Modify: `docs/superpowers/plans/2026-11-26-wireless-ros-development-audit.md`

- [x] Modify `docs/hardware/drive-tuning.md` and `docs/hardware/2026-11-19-wifi-drive-bench-checklist.md` to match the verified stale-LiDAR/PS4/Auto behavior, two-clear-scan release, and current firmware speed limits.
- [x] Keep the estimated/confirmed geometry conflict visible; do not alter measurement constants or claim hardware validation.
- [x] Update this plan's status table/findings and check off completed WIFI-01/02 work.
- [x] Keep the user-owned `navigation.rviz` change and `.claude/` untouched.
- [x] Commit the bench-checklist and plan updates as `docs(hardware): align Wi-Fi safety checklist`.

Later stable-release documentation work: reconcile the old bridge-covariance note and LiDAR range assumptions during WIFI-05, after reviewing source and hardware data.

### Task 4: Close final review findings

Independent review at `19239a1` found issues against the safety contract. Reproduce before implementation, fix in one pass, then rerun the full native suite and both firmware board builds.

**Files:**
- Modify: `firmware/esp32_mecanum_controller/lib/control_loop/runtime_controller.h`
- Modify: `firmware/esp32_mecanum_controller/test/test_runtime_controller.cpp`
- Modify: `firmware/esp32_mecanum_controller/lib/calibration/wheel_test_command.h`
- Modify: `firmware/esp32_mecanum_controller/src/tools/wheel_test.cpp`
- Modify: `firmware/esp32_mecanum_controller/test/test_wheel_test_command.cpp`
- Modify: `firmware/esp32_mecanum_controller/test/test_control_loop.cpp`
- Modify: `firmware/esp32_mecanum_controller/platformio.ini`
- Modify: `docs/hardware/drive-tuning.md`

- [x] Add RED tests `Ps4EStopRequiresNewPacketBeforeManualDrive`, `DashboardStopRequiresNewPs4PacketBeforeManualDrive`, `StaleScanStopsSubThresholdNonzeroRemoteCommand`, `StaleScanBoundaryIncludes500000ButRejects500001Microseconds`, `RetainedScanStaysStaleAfterMicrosWrap`, `ProximityHoldAllowsSafeDiagonalEscapeImmediately`, `StopAndConfirmReturnsDriverStatus`, `ParsesLegacyPortShortcut`, and `EffectiveSlopeGainCompensatesDifferentDeadbands`.
- [x] Require a PS4 report newer than the Cross emergency-stop report before accepting sticks or conveyor triggers again; preserve same-cycle STOP and recovery on the first new non-Cross report.
- [x] Hold every nonzero Dashboard/Auto twist on stale scans, including command magnitudes below the directional collision threshold.
- [x] Track the last observed scan sequence against the monotonic 64-bit firmware clock while idle so a retained sequence remains stale across `micros()` rollover; verify 500,000/500,001 µs and a 71-minute rollover.
- [x] Keep two-clear-scan hysteresis for the same heading, while allowing a guard-approved heading change past the 0.999 alignment threshold immediately; test a 45-degree diagonal escape.
- [x] Require an acknowledged wheel STOP before arming or accepting another one-wheel pulse; restore the documented `1`–`4` low-speed mapping shortcut.
- [x] Correct feedforward gain to normalize measured effective slopes `k_i * (1 - b_i)`; verify the formula in a host test and document production control-path verification on the stand, not through the raw-PWM pulse image.
- [x] Run `pio test -e native` → 351/351, `pio run -e s3_serial` → pass, and `pio run -e s3_wheel_test` → pass; no hardware acceptance is implied.
- [x] Commit the safety, wheel-test, and calibration-documentation changes separately with Conventional Commit messages; do not include the user-owned RViz or `.claude/` changes.

## Hardware Validation Required

- Lift chassis, have an operator at the power switch, and use the isolated wheel-test firmware before floor tests.
- Check all four wheel signs, E1/E2 encoder signs, motor sweep/deadband and IMU yaw polarity/bias.
- After measured tuning, perform at least three supervised 2 m forward runs and record cross-track drift and yaw for each.
- With fresh scans, test forward/reverse/strafe/diagonal/rotation against obstacles; with stale scans, verify remote stop and PS4 manual recovery.
- Verify Wi-Fi loss, LiDAR loss, STOP, Cross, Auto lock, reconnect, and no unintended automatic restart.
- Do not claim the physical emergency-stop requirement is satisfied: the repository checklist states there is no independent hardware E-stop.

# SDD ledger — plan: /workspace/attachments/a3483f78-1a0d-4934-95e2-cbf3ca7f0558/2026-12-15-android-full-usb.md

## Authorization and baseline

- User explicitly authorized offline T0–T8 implementation on `feat/android-full-usb`, local commits only, with no push, firmware flash, ARM, or real robot operation.
- User explicitly waived hybrid hardware acceptance as a prerequisite for offline work. H0–H3 remain owner-run; Full USB cannot be called hardware-complete without H3.
- Worktree: `/workspace/AGV-Car-full-usb`; base `origin/simplify` = `e13e7a85d4685886d48d37a1d304962dbe3e797e`.
- A0 observed: main `63117ad5041ae0d31af532a1cb2e2d77d0e38e91`; remote map/home head `69f46c3e0e5d4b603df5e90d558bb77f3c857d60`; current remote `fix/wifi_controller` `9f5a7d3e996894a27eee3a1d46434578d4cf616f`.
- The repo was clean before worktree creation. Existing `/workspace/AGV-Car` and `/workspace/AGV-Car-baseline` worktrees were left untouched.

## A0 rulings and scope

- Ruling: The requested Full USB offline implementation proceeds without hybrid hardware acceptance — the user explicitly waived that prerequisite; H0–H3 remain mandatory for hardware acceptance — cost if wrong: software may need rework after lab findings.
- Ruling: Commit `782d97c` / `feat/note20-hybrid-usb-wifi` is absent from local objects and remote heads. Use the plan's recorded 5 Hz / ~5.7 Hz observations as regressions, and inspect available `android-integration` code only as historical reference; do not infer or import unavailable callback behavior — cost if wrong: a hybrid-specific edge case may be missed.
- Ruling: Implement the stated P0 live SLAM + single-goal flow. Do not restore P1 Save/Home/Localization/Exploration/dashboard/manual features unless P0 source dependencies require them — cost if wrong: the result will not preserve older main/map-home behaviors outside the user's stated flow.
- Ruling: Apply A3 fail-closed defaults: USB loss while RViz owns motion stops/disarms without PS4 auto-handoff; independent PS4 policy remains as implemented; handoff success requires fresh firmware proof and neutral — cost if wrong: owner may prefer a different supervised source-loss policy, which must be decided before H1/H2.

## Pre-flight interface map

- T1 wire contract is consumed by T2 firmware and T3 Termux relay; both must use shared fixtures before T4 ROS transport.
- T2 STATE/HW/scan producers feed T4; one usb_task writer and mailbox/lease ownership remain firmware authorities.
- T3 one-FD relay IPC feeds T4's single DriveSession; ROS owns one session/odometry publisher.
- T4 freshness and status proof feed T5 guards, T6 operator/LiDAR admission, and T7 single-goal graph.
- T5 revocation/STOP semantics constrain T6 handoff, T7 goal epoch/barrier, and T8 fault matrix.
- T7 launch/topology feeds T8 packaging and local validation; H0–H3 are explicitly owner-run and not remote actions.

## Progress

- A0: complete; exact hybrid source unavailable, offline implementation authorized as above.
- T0: complete, captured in `docs/android-full-usb.md`; native firmware 382/382 and baseline `s3_serial` PASS with SHA256. ROS P0 core build is partial: 9 packages succeeded, bringup was blocked by skipped simulation/control packages; `rosdep check` shows eight simulator/ros2_control keys missing after disk pressure. Baseline ROS tests ran 619 cases; colcon counted 3 failures (two `vehicle_bringup` lookup assertions plus wrapper accounting) and 3 skipped. H0–H3 not run.
- T1: complete; commit `e506b9a`. Frozen `ORCU` v1 framing in Python/C++, COBS delimiter recovery, bounded 512-byte records, HMAC key separation, epoch/sequence replay checks, fixed unauthenticated display-only discovery, and a 20-byte LiDAR source/sequence/time fragment header. Shared fixtures cover both directions, nested ORCD STOP/STATE, scan fragments, malformed tags, discovery, partial/coalesced frames, overflow recovery, replay and sequence wrap. Verification: Python protocol tests 5/5 PASS; PlatformIO native 387/387 PASS; `git diff --cached --check` PASS before commit. No target firmware build or hardware action at T1.
- T2: complete; commit `d4b4e5c`. Verification: PlatformIO native 406/406 PASS; ESP32-S3 `s3_usb_only` and `s3_serial` builds PASS; target memory was 46,060 B RAM / 382,769 B flash and 89,916 B RAM / 877,393 B flash, respectively. `git diff --cached --check` PASS. No radio source is in the USB target filter and WiFi/WebServer libraries are ignored. No hardware action was taken; runtime stack watermark/USB deadlines still require hardware measurement.
- T3: complete; commit 8e9bf2e. Added bounded one-client AF_UNIX relay, first-byte monotonic timestamps, prioritized bounded sensor queue, observer lease, exact-offset CDC writes and timeout-preserved reads. serve-full has no START/reconnect behavior and only opens CDC after one local client arrives. Added an executable Termux callback and included it in package data. Verification: 12 relay tests PASS; 120 related existing/new host tests PASS, 1 skipped; package build_py PASS; callback mode 0755 in source and package output; AF_UNIX self-test server/client round-trip PASS on local /tmp/agv. Note20 Termux ↔ PRoot mapping is still hardware/environment BLOCKED.
- T4: complete; code commit `a43c63d`. Added the ROS-side authenticated AF_UNIX transport around the existing Drive Link v4 session, independent SCAN/HARDWARE dispatch, one odometry/TF path, shared scan conversion, bounded diagnostics, and schema v2 hardware stop-reason/status fields. Unlinked `armed`/`motion_enabled`/`auto_locked` are now unknown (`null`); stationarity fallback requires a fresh hardware snapshot that explicitly proves all drive/PS4 flags clear and command, odometry, and duty zero. Verification: `colcon build --packages-up-to vehicle_robot_link vehicle_lidar vehicle_dashboard_gateway --symlink-install --executor sequential` PASS (8 packages); `colcon test --executor sequential --packages-select vehicle_robot_link vehicle_lidar vehicle_dashboard_gateway` PASS (558 tests, 0 errors/failures/skips); exact USB transport/ROS graph pytest PASS (8); native PlatformIO 406/406 PASS. A post-schema-change `s3_usb_only` target rebuild was attempted but BLOCKED because the target toolchain was not cached and the Cloud overlay reached 100% during package unpack; no firmware was flashed and no hardware was operated.
- T5: complete; added a fail-closed USB authority state machine, short-lived supervisor motion proof, firmware-bound authenticated observe-only mode, and one-shot STOP handling. Both outbound queues now coalesce unsent CMDs; STOP clears unsent CMD/ARM/SET_SOURCE records while finishing any partially written frame at its exact offset. Verification: affected ROS packages build PASS (3 packages); full affected package tests PASS (574, 0 errors/failures/skips); direct relay/transport/guard tests PASS (31); native PlatformIO PASS (408/408); `git diff --check` PASS. ESP32-S3 `s3_usb_only` build BLOCKED by Cloud filesystem exhaustion while installing the Arduino framework; after cleanup an incomplete framework lacked `Arduino.h`, so this was an environment/package installation failure before project source compilation. No firmware was flashed and no hardware was operated. T5 commit follows this ledger update.
- T6: not started.
- T7: not started.
- T8: not started.

## T2 rulings

- Ruling: Treat LIDAR request IDs as strictly increasing within the current USB epoch — T1 says unique, while an unbounded uniqueness set is unsuitable for firmware and the relay plan forbids automatic retries; this rejects duplicate and delayed requests with one counter — cost if wrong: the T3 host must use a monotonic counter rather than random unique IDs.
- Ruling: Require a status snapshot no older than 250 ms for START and an exact generation match, while STOP ignores status/generation — the control task publishes status each cycle and STOP must remain an unconditional safety action — cost if wrong: slow status sampling can reject START and require the host to observe a fresh status.
- Ruling: LiDAR START requires an established authenticated Drive Link session, while STOP remains allowed without one — this keeps actuation tied to the existing session and never blocks a safety stop — cost if wrong: a host must perform HELLO/JOIN before starting LiDAR even when drive remains disarmed.
- Ruling: Refresh the existing LiDAR host heartbeat only when control task observes an authenticated packet no older than 50 ms, preserving the current 4 s policy timeout — this avoids a second timer or firmware-generated heartbeat — cost if wrong: host traffic gaps longer than one control interval can reduce liveness and stop LiDAR as designed.
- Ruling: Tag queued protocol STARTs and LiDAR ownership with both the USB transport epoch and current Drive Link session, then reject/stop on either changing — an epoch alone stays constant across Drive Link re-handshake, so a stale START could otherwise cross session replacement — cost if wrong: a legitimate START racing a new session is rejected and must be explicitly requested again.
- Ruling: Use a private AF_UNIX endpoint under $TMPDIR/agv, accept one same-UID client, and require an observer heartbeat before forwarding any host record — USB-side HMAC remains verified by firmware/ROS and the relay closes the CDC FD when the observer disappears — cost if wrong: unsupported PRoot mappings block Full USB until the device's shared-temp path is verified or a separately reviewed endpoint is implemented.

## T5 rulings

- Ruling: Assign authenticated ORCU v1 header Flags bit 0 to host-selected `OBSERVE_ONLY`; keep device flags zero, byte 7 zero, and reject all other flag bits — A3/T5 require firmware to bind the session mode to an authenticated handshake, and the original all-zero flags contract had no field to carry that choice; preserving record sizes and HMAC coverage keeps active mode at flags zero and makes old firmware drop observe-only traffic — cost if wrong: mixed host/firmware revisions will not interoperate for observe-only, so Full USB requires matched software revisions.

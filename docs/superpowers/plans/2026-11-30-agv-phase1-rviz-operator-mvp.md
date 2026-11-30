# AGV Phase 1 RViz Operator Station MVP Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Deliver a simple Gateway-backed RViz operator station and isolated offline preview for owner review, without connecting to or moving the physical robot.

**Architecture:** Keep RViz as the application and extend the existing `vehicle_rviz_control` dock plugin. Preserve the Gateway/operator lease as command authority and the ESP32 as final motor authority. Add only the firmware/protocol fields and launch/mock pieces required for an authoritative source selector and isolated preview.

**Tech Stack:** ROS 2 Jazzy, RViz pluginlib, C++17/Qt5, existing Python Gateway and tests, existing ESP32 C++/PlatformIO protocol and native tests, ROS launch and fixtures.

**Spec:** `docs/superpowers/specs/2026-11-30-phase1-rviz-operator-mvp.md`

## Global Constraints

- No ESP32 connection, real Drive Bridge, real LiDAR Radar bridge, hardware command, firmware flash, arm, or robot motion during preview.
- Offline preview uses a separate `ROS_DOMAIN_ID` and prominently displays `OFFLINE PREVIEW`.
- Motion commands go through the Gateway; never publish directly to motor topics or bypass safety protections.
- Preserve lease/watchdog, STOP, Arm/Disarm, PS4 STOP, LiDAR watchdog/stale-scan protection, speed limits, and guarded Nav2 path.
- Missing live telemetry is shown as `Unavailable`; mock values are explicitly labeled simulated.
- Do not redesign the Dashboard, tune Nav2, create another map/mission manager, or merge into protected branches.

## Review Focus

- A source-switch request fails midway or the selected source disconnects: robot stays stopped/disarmed and no other source takes over.
- A reboot/session loss leaves an old input pending: no motion resumes until a fresh explicit action.
- Keyboard control loses focus or a held key is released: heartbeat stops and a zero/STOP is sent.
- ROS preview domain is misconfigured: the preview cannot see or command real-robot sessions.
- LiDAR stop is requested during an active autonomous workflow: Gateway safety checks prevent an unsafe stop/motion state.

## Task 1: Reconcile baseline and audit control path

**Files:**
- Read: `operator_panel.cpp`, `gateway.py`, `operator_session.py`, `drive_bridge.py`, `robot_mapping.launch.py`, `runtime_controller.h`, `orc_hardware.cpp`, existing protocol/status tests.
- Modify: `docs/superpowers/plans/2026-11-26-agv-software-completion.md` only for verified findings relevant to this MVP.
- Test: focused operator session, Gateway, drive-link, firmware arbitration tests.

- [x] Record baseline and trace lease, command acknowledgement, arm/mode, PS4 arbitration, LiDAR ownership, freshness, readiness, and firmware stop/interlock paths.
- [x] Add a regression test for the confirmed implicit PS4 takeover defect; the reported LiDAR button failure was not reproduced as a separate defect.
- [x] Run focused protocol, Gateway switch, LiDAR stop-policy, bringup and host C++ checks; implementation commits are being prepared on this branch.

## Task 2: Authoritative RViz/PS4 source selection

**Files:**
- Modify: existing firmware remote-control protocol/status, `runtime_controller.h`, Gateway/Drive Bridge status adapter, RViz panel.
- Test: firmware native arbitration/protocol tests; ROS Gateway and link compatibility tests; RViz plugin tests where available.

- [x] Add regression coverage proving selected-source authority and preserving PS4 STOP behavior.
- [x] Add authenticated source request/status with pending/rejected reason; firmware defaults to RViz after reboot and remains stopped.
- [x] Enforce safe switch order (stop, cancel, disarm, confirm stopped/neutral PS4, apply, confirm) and disconnect stop/disarm with no fallback.
- [x] Require neutral/fresh input after PS4 stop or reconnect; update firmware and ROS protocol endpoints to v4/v3 status.

## Task 3: RViz panel and guarded controls

**Files:**
- Modify: `vehicle_rviz_control` panel sources, headers, RViz profiles and plugin tests.
- Test: widget/service contract tests plus the narrow plugin build/test suite.

- [x] Add panel source/status controls, disarmed/source gating, hold/release/focus-loss keyboard motion, directional/diagonal/rotation buttons, speed bounds and STOP.
- [x] Reflow the existing dock panel into a prominent status/common drive area and collapsible diagnostics while preserving the central map view.
- [x] Reuse the teleop heartbeat and operator Gateway path; the Gateway remains the motion-command boundary.
- [x] Add a click-drag map-frame Nav Goal tool routed through the panel's guarded `navigate_goal` service and retain Cancel Goal/coordinate fallback.
- [x] Keep current map mode, exploration, map persistence, initial pose, and Home service calls; do not add another manager.

## Task 4: Isolated offline preview

**Files:**
- Create: preview mock node/fixtures and `vehicle_bringup/launch/rviz_operator_preview.launch.py`.
- Modify: bringup package install metadata and RViz profile only as needed.
- Test: launch isolation and interface-contract tests; manual RViz plugin loading if Jazzy/GUI exists.

- [x] Add launch contract tests that allow only the mock, robot-state publisher and RViz nodes and require local-only discovery plus a reserved, non-overridable ROS domain.
- [x] Add fixed map, scan, path, costmap, robot-description and telemetry fixtures with simulated command replies and the requested scenarios.
- [x] Launch only mock nodes, safe robot-state publishing and RViz; no Drive Bridge or LiDAR Radar process is launched.
- [x] Mark the entire interface `OFFLINE PREVIEW` and show unavailable live values explicitly.

## Task 5: Verification and owner gate

- [x] Run ROS workspace build and regression tests, host firmware arbitration/protocol checks, source compatibility tests, and preview contract tests.
- [ ] Launch `ros2 launch vehicle_bringup rviz_operator_preview.launch.py`, visually confirm the rebuilt preview window and controls, and leave it open for owner review. The Computer Use check was stopped with Escape, so the visible-content gate remains open.
- [ ] Report changed files, SHAs, exact commands/results, hardware-dependent gaps, and an owner checklist. Stop for owner acceptance before physical testing.

## Execution Notes

- Current base is `284042676525b45a956a0a64000aebafde145be2` on `codex/phase1-rviz-operator-mvp`; it contains patch-equivalent forms of local stabilization changes `b430c8c`, `781c55d`, and `6ce3683`.
- Original checkout contained unrelated dirty work; it remains untouched.
- Latest verified full ROS run: 12 packages built; `colcon test-result --verbose` reported 940 tests, 0 errors, 0 failures, 4 skips. The follow-up bringup run after the preview profile adjustment passed all 13 package checks.
- Host C++ checks exercised the authenticated firmware v4 source packet and source arbitration. PlatformIO was unavailable in WSL; no ESP32-S3 build or flash was done.
- The current preview launch remains running in WSL. RViz rendered the map fixture, but one initial shared profile logged an OGRE indexed-map shader link warning; a preview-specific profile now disables the saved-map and costmap overlays by default. Visual confirmation of that final profile is still pending.
- Owner explicitly directed that the current safety edits to `firmware/esp32_mecanum_controller/lib/lidar/proximity_guard.h` and `ros2_ws/src/vehicle_navigation/config/nav2_mecanum.yaml` be included in the feature push; their values are preserved exactly. The firmware proximity test expectations were updated to the supplied conservative stop bounds.
- Before the final review fixes, `git ls-remote` confirmed remote `feat/dashboard-glass-redesign` remained at `6cd46a3`; the local branch base includes nine unpublished commits beyond that reviewed ref. Push only by normal fast-forward, never force-update.
- Final review fixes: preview domain is fixed at 42 and refuses inherited domain 42; the panel/Gateway disable or reject source switching until fresh PS4 telemetry is known; the mock publishes those PS4 fields in the panel's `control_source` contract.
- If a new hardware behavior choice becomes necessary, pause only that dependent change. Continue independent UI/mock work and report the boundary.

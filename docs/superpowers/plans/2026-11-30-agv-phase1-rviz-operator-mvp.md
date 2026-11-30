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

- [ ] Record baseline and trace lease, command acknowledgement, arm/mode, PS4 arbitration, LiDAR ownership, freshness, readiness, and firmware stop/interlock paths.
- [ ] Add a regression test for each confirmed reproduced defect before changing production code.
- [ ] Run the narrow tests and commit each confirmed correction with its regression.

## Task 2: Authoritative RViz/PS4 source selection

**Files:**
- Modify: existing firmware remote-control protocol/status, `runtime_controller.h`, Gateway/Drive Bridge status adapter, RViz panel.
- Test: firmware native arbitration/protocol tests; ROS Gateway and link compatibility tests; RViz plugin tests where available.

- [ ] Add failing tests proving exactly one selected source can command motion while PS4 STOP remains effective.
- [ ] Add source request/status with acknowledged selection and explicit pending/rejected reason; keep default after boot stopped and disarmed.
- [ ] Enforce safe switch order (stop, cancel, disarm, confirm stopped, apply, confirm) and disconnect stop/disarm with no fallback.
- [ ] Require a fresh explicit command before motion after a switch or reconnect; verify both protocol endpoints remain compatible.

## Task 3: RViz panel and guarded controls

**Files:**
- Modify: `vehicle_rviz_control` panel sources, headers, RViz profiles and plugin tests.
- Test: widget/service contract tests plus the narrow plugin build/test suite.

- [ ] Add focused failing tests for status/source display, hold/release/focus-loss, disarmed gating, selected-source gating, and rejection visibility.
- [ ] Reflow the existing dock panel into status/common drive controls and collapsible diagnostics while preserving the central map view.
- [ ] Reuse the teleop heartbeat and operator Gateway path; retain speed bounds and STOP.
- [ ] Add minimal click-drag map-frame Nav Goal tool routed through the existing guarded `navigate_goal` command and retain Cancel Goal.
- [ ] Keep current map mode, exploration, map persistence, initial pose, and Home service calls; do not add another manager.

## Task 4: Isolated offline preview

**Files:**
- Create: preview mock node/fixtures and `vehicle_bringup/launch/rviz_operator_preview.launch.py`.
- Modify: bringup package install metadata and RViz profile only as needed.
- Test: launch isolation and interface-contract tests; manual RViz plugin loading if Jazzy/GUI exists.

- [ ] Write failing launch tests that reject real Bridge/Radar processes and assert domain isolation plus preview label.
- [ ] Add fixed representative map/status fixtures and controllable simulated command replies for all specified scenarios.
- [ ] Launch only mock nodes and RViz in an isolated domain; never import or run hardware command publishers in preview mode.
- [ ] Verify no traffic crosses into the existing robot domain and every displayed mock value is labeled simulated.

## Task 5: Verification and owner gate

- [ ] Run ROS workspace build and regression tests, focused firmware native tests, protocol compatibility tests, and preview isolation tests where tools are available.
- [ ] Build and load the plugin, launch `ros2 launch vehicle_bringup rviz_operator_preview.launch.py`, confirm the RViz window and controls, and leave it open for owner review.
- [ ] Report confirmed root causes only, changed files, SHAs, exact commands/results, hardware-dependent gaps, and an owner checklist. Stop for owner acceptance before physical testing.

## Execution Notes

- Current base is `284042676525b45a956a0a64000aebafde145be2` on `codex/phase1-rviz-operator-mvp`; it contains patch-equivalent forms of local stabilization changes `b430c8c`, `781c55d`, and `6ce3683`.
- Original checkout contained unrelated dirty work; it remains untouched.
- A fresh fetch could not update `FETCH_HEAD` due local permissions. Recheck upstream only if permissions become available; do not reset or overwrite existing refs.
- If a new hardware behavior choice becomes necessary, pause only that dependent change. Continue independent UI/mock work and report the boundary.

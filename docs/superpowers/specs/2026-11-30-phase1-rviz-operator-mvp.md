# AGV Phase 1 — RViz Operator Station MVP

**Status:** Owner-approved requirements; implementation in progress.
**Acceptance boundary:** Local offline preview only. Never connect to, flash, arm, or move the physical robot in this phase.

## Goal

Make the existing `vehicle_rviz_control` plugin the Phase 1 operator station. Keep the central RViz map/scan/model/navigation view large, group status and common drive controls together, and retain existing Gateway-backed map and mission functions. Include a guarded graphical map-frame Nav Goal tool and W/S/A/D/Q/E hold-to-move controls with release, focus-loss, lease-loss, stale-input, and disarmed stops.

## Authority and safety

- Route commands through the existing shared operator lease and Gateway APIs. Keep ESP32 firmware as final motor authority; never publish directly to motor topics.
- Add an explicit RViz/PS4 motion-source selection only after confirming the authoritative source, PS4 receiver/connection/active state, command acknowledgement, and rejection path. Source changes stop, cancel, disarm, confirm stopped, then apply and confirm the new source. Require a fresh operator action before motion resumes.
- On selected-source loss, stop and disarm without automatic takeover. Preserve PS4 STOP, firmware interlocks, LiDAR watchdog, stale-scan protection, Nav2 proxy checks, and existing speed limits.
- Render missing telemetry as `Unavailable`; expose actual command results and rejection text.

## Offline preview acceptance gate

Add a minimal mock backend and `vehicle_bringup` launch entry point in a separate ROS domain. The preview must start neither ESP32 connectivity, real Drive Bridge, nor real LiDAR Radar bridge; it must send no hardware commands and prominently show `OFFLINE PREVIEW`. Supply fixed, representative map/telemetry fixtures and controllable scenarios for disconnected/disarmed state, RViz/PS4 selection and PS4 connection, source switch, LiDAR running/stopped/fault, Manual/Auto, accepted/rejected Nav Goal, obstacle wait, STOP, and stale data. Mock results demonstrate UI command flow only, never hardware validation.

## Required investigation and delivery

Trace RViz → operator service → Gateway → Drive Bridge/LiDAR → firmware, including leases, acknowledgements, arm/mode, PS4 arbitration, LiDAR ownership, sensor freshness, readiness, and interlocks. Reproduce reported failures with tests or mocks before fixing confirmed defects. Reuse the existing runtime mode manager and map/home APIs. Deliver a focused implementation plan, verified changes and commit SHAs, exact preview and real launch commands, actual test results, hardware limitations, and an owner-review checklist.

## Explicit exclusions

No Dashboard redesign, standalone Qt app, new map/mission manager, direct Nav2 goal path, physical robot connection, firmware flash, arming, motion, weakened safety gate, or merge into `main`, `android-integration`, or the Phase 1 integration branch.

## Stop condition

Build and launch the preview locally, verify the RViz window is visible, leave it open, then stop and request owner acceptance before any physical testing.

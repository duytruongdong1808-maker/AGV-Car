# AGV Mecanum Software Completion Plan

### Local Gazebo results — 2026-11-30

Source revision `781c55d`; local WSL Ubuntu 24.04 / ROS Jazzy / Gazebo Harmonic, software rendering. These are not physical tests and the software candidate remains **IN PROGRESS**.

- The first Corner attempt did not reach Nav2: a Windows CRLF checkout broke the `simulated_odometry` shebang. After local LF normalization, a second attempt exposed `ParameterAlreadyDeclaredException` for `use_sim_time`. Regression with a real Jazzy node reproduced this exception; `781c55d` removes the duplicate declaration, preserving the launch override. Four simulation contract tests and the full workspace suite passed after the fix: 919 tests, 0 errors, 0 failures, 4 skipped.
- Corner **PASS**: goal errors 0.055 m and 0.017 m, zero recorded collision samples. Headless **PASS**: drivetrain, mux, mapping goal (0.144 m), saved-map AMCL goal (0.025 m), zero recorded collision samples.
- Docking **PASS**: goal error 0.019 m, zero recorded collision samples. Slalom **FAIL**: conservative collision-envelope validator recorded 23 samples, first at (4.366, -0.882). Determine the robot yaw, obstacle identity and synchronized poses before attributing this to physical contact or a false positive.
- Dynamic Obstacle **FAIL**: five collision-envelope samples, first at (1.906, -0.611), despite goal success. Preserve conservative checks; inspect synchronized robot/cart poses and sensor/costmap data before changing behavior or acceptance criteria.
- Warehouse **FAIL**: phase 0 reported collision envelope at (3.261, -1.297); phase 120 passed with 0.177 m goal error and 0.157 m minimum measured cart clearance; phase 240 aborted after controller `Failed to make progress`. Root causes remain open.
- Frontier **FAIL/BLOCKED**: Start accepted, zero distinct goals, no reachable safe frontier viewpoint; map near the starting pose contained unknown cells and conservative clearance was 0.015 m. Filtered scan had 104 NaNs and no valid rays in the two rear diagonal sectors; no clearance or mask reduction is justified by this observation. Pausing, resuming, stopping, saving and optional return home were not accepted end to end.
- Evidence is retained under the original checkout's ignored `_work/phase1-{corner-fixed,headless,dynamic,warehouse,slalom,docking,frontier}/` directories. The preceding CI artifact is `_work/phase1-ci-45973997742.zip`, SHA-256 `811f9b6daf4507810614ab2dea57297113ff79257835365009d9d58effed3689`. Do not treat a partial pass or earlier test results as a full same-revision release gate.

## Local audit — 2026-11-30 (in progress)

Source baseline `6cd46a3`; isolated LiDAR fix `b430c8c`. This is not a release candidate: same-revision Gazebo acceptance and physical validation remain outstanding. The original checkout contains independent uncommitted work and was not incorporated into this isolated candidate.

- GitHub Actions [45973997742](https://github.com/duytruongdong1808-maker/mecanum-autonomous-robot/actions/runs/45973997742), source `df3d8da`: Corner goal one succeeded with 0.031 m error and zero recorded collision samples. The next goal reported rejected, but the harness treats a missing action response as rejection; Nav2 logged a failure to send its goal response. The underlying transport or scheduling cause is unconfirmed. Frontier timed out waiting for `/navigate_to_pose`; lifecycle responses for velocity smoother and controller server timed out during startup. Do not infer that these are exclusively CI infrastructure failures.
- Mirrored scan footprint filtering previously evaluated the reflected output using the pre-reflection angle. With the configured off-centre sensor this masks the wrong end of an asymmetric scan. `b430c8c` uses the published ray direction; the new regression failed before the change and the 12 footprint tests passed afterward. Sensor mounting and firmware proximity-direction consistency require physical verification; no mount geometry was inferred.
- Local candidate tree: ROS Jazzy build 12 packages; `colcon test-result` 918 tests, 0 errors, 0 failures, 4 skipped. Dashboard lint, typecheck, 216 tests and build passed; npm reported 11 dependency vulnerabilities and a large-chunk warning. Firmware native 351/351 passed and `s3_serial`, `s3_diagnostic`, `s3_wheel_test`, `s3_i2c_scan` built. These ran on the tree committed as `b430c8c`; no firmware was flashed.
- Initial local Corner invocation did not start because an ephemeral WSL build path disappeared; no acceptance result can be inferred. Full Headless, Dynamic, Warehouse, Corner, Slalom, Docking and Frontier runs remain required on the same candidate source revision. CI quota has not been established, so no expensive workflow was triggered.
- Hardware handoff: follow [validation checklist](../../hardware/2026-11-26-agv-validation-checklist.md) and [RViz control center handoff](../../simulation/rviz-control-center-local-handoff.md); record exact commit and build identities, validate scan direction and TF against measured asymmetric obstacles before Auto, retain the existing proximity and collision guards, and run only supervised staged tests. Do not claim physical acceptance from these software results.

## Authoritative execution plan — 2026-11-29

This section supersedes older status snapshots below. Their dated evidence is
retained as history. Current design: [ORC K2 Autonomous AGV, Digital Twin &
RViz Control Center](../specs/2026-11-29-orc-k2-autonomous-rviz-design.md).

### Repository and execution strategy

- Refreshed `origin/feat/dashboard-glass-redesign`; its current remote HEAD is
  `a5bd9e822d1f8e2ba4adc1727c94aec5d5b08ea9`. PR #6 targets this branch from
  `codex/phase1-mode-manager`; current source candidate `5b3ff90` is pushed.
- The active isolated worktree is `/workspace/work/phase1-stop-wait` on
  `codex/phase1-stop-wait`, based on PR #6. It contains the approved Mode
  Manager and Stop-Wait changes plus managed Auto Return Home integration.
  Commit `5b3ff90` was pushed as a fast-forward update to PR #6's
  `codex/phase1-mode-manager` head. The primary
  `/workspace/mecanum-autonomous-robot` checkout remains on `work` at
  `d8ab4eb`; remote `android-integration` remains at `5a70812` and is untouched.
- Requirements remain unchanged. Codex Cloud owns software, available builds,
  tests, debugging, review, and local-validation preparation. The owner runs
  full Gazebo GUI/RViz scenarios on Ubuntu 24.04 / Jazzy. Do not block coding
  on Cloud GPU/EGL/GUI restrictions or unrelated package-install limits.
- Run supported ROS, firmware, Dashboard, static, unit, and integration checks
  on the candidate SHA. Report exact results and any environment-blocked test;
  never infer a pass. Do not run physical robot operations from Cloud.
- Make focused reviewable commits at the milestones below. Do not force-push
  or merge to `main` or `android-integration`. Prepare the verified local
  runbook and exact commit/commands for each owner-validation handoff.

### Current status

| Workstream | Status | Current evidence / next gate |
| --- | --- | --- |
| Baseline audit | IN PROGRESS | Current branch and PR state are reconciled; earlier Frontier and Corner acceptance failures remain open pending source-specific evidence and owner simulation. |
| Digital Twin | IN PROGRESS | Simulated encoder/IMU interfaces and existing visual/collision geometry are implemented; Gazebo fidelity and comparison with unmeasured physical parameters remain open. |
| Shared operator API | IN PROGRESS | Exclusive ROS lease, Dashboard adapter, and RViz client are implemented; PR #6 Jazzy CI passed at `5b3ff90`. Owner handoff and local runtime checks remain. |
| RViz Control Center | IN PROGRESS | Leased panel, Mapping/Navigation profiles, map/Home controls, and focus-loss stop are implemented; PR #6 Jazzy CI passed at `5b3ff90`. Owner RViz runtime remains pending. |
| Mode and map manager | IN PROGRESS | Operator-pose `START_AT_GIVEN_POSE` restoration, graph identity checks, stopped/disarmed gates, and runtime topology switching are implemented; PR #6 Jazzy CI passed, with local simulation still pending. |
| Autonomous navigation | IN PROGRESS | Mission-held Stop-Wait-Auto-Resume, no recovery motion, and no active route replanning are implemented; PR #6 Jazzy CI passed, with obstacle-world acceptance pending. |
| Autonomous mapping | IN PROGRESS | Frontier lifecycle, Home-at-start, and managed Return Home are implemented with regression coverage; the earlier Frontier refusal remains a simulation acceptance gate. |
| Auto Save and Return Home | IN PROGRESS | Natural completion uses a known-free path check and shared mission manager; PR #6 Jazzy, Dashboard and firmware CI passed, with owner-run end-to-end acceptance pending. |
| Simulation readiness | IN PROGRESS | A consolidated Gazebo/RViz/Extend Map/Stop-Wait handoff is documented in `docs/simulation/rviz-control-center-local-handoff.md`; owner simulation evidence is pending. |
| Physical readiness | BLOCKED | No Cloud physical operation, measured LiDAR geometry, or hardware acceptance is available. |
| Release and Android handoff | NOT STARTED | Release gates are open; Android implementation and changes to `android-integration` remain excluded. |

Local candidate verification at `5b3ff90`: `669 passed, 120 skipped, 2
deselected, 15 subtests passed`. The Python run excluded three ROS-only test
modules because this shell has no ROS 2 message packages; two additional map
timestamp tests were deselected because `nav_msgs` is unavailable. Candidate
ROS 2 Jazzy and Dashboard/firmware GitHub CI passed at `5b3ff90`. The preceding
candidate `ca1e123` also passed both workflows. Local Gazebo/RViz
acceptance remains pending the owner's Ubuntu 24.04 / Jazzy run.

### Current implementation update — Extend Existing Map

The current candidate adds a Mapping-profile RViz pose selector and a saved
map preview topic. It validates the selected map UUID and all four map-bundle
file hashes, rejects invalid/non-free starting poses, then requests Jazzy
`DeserializePoseGraph` with `START_AT_GIVEN_POSE` and `Pose2D` coordinates.
Restoration is not accepted from the service response: Jazzy returns an empty
response. The gateway checks every saved graph-node position and edge segment,
then waits for a fresh accepted scan and same-stamp `/slam_toolbox/pose`, a
result within the configured scan-matcher position/yaw window, and valid fresh
`map -> base_footprint` TF/odometry. The Mapping and Localization launch paths
select one `map -> odom` publisher; the saved map preview MapServer publishes
no TF. A verified extension records Home at its aligned pose before Auto
Mapping is allowed; previous files remain untouched and later map saves use a
new name. Corrected-pose retry is allowed after graph identity is confirmed;
graph identity failure or an unknown service timeout keeps motion locked until
a stopped Mapping restart.

New metadata version 4 stores the graph-node count, every graph-node position,
and all visualized edge segments. Version-one through version-three bundles
remain previewable, but extension requires the complete node-and-edge
signature. The Nav2 RViz profile now also includes the saved-map preview and
operator alignment-pose tool used by Auto Mapping.

The official `slam_toolbox` `jazzy` branch reports package version 2.8.5; its
`srv/DeserializePoseGraph.srv` confirms `match_type` plus
`geometry_msgs/Pose2D initial_pose`, with an empty response. Jazzy CI at
`ca1e123` installed `ros-jazzy-slam-toolbox` version
`2.8.5-1noble.20261105.115130` and passed the wire-contract regression against
the installed interface. Follow-up PR run `46319194220` passed 918 ROS test
results with zero failures/errors and four `cppcheck` skips. Local simulation
acceptance is pending the owner's Ubuntu 24.04 / Jazzy run.

### Current implementation update — runtime mode control

The opt-in runtime Control Center now leaves the base, gateway, map preview,
and RViz running while a supervisor stops the old child topology before
starting either Mapping or saved-map Localization/Nav2. Physical mode is
available through `robot_mapping.launch.py runtime_mode_manager:=true`; the
simulation Control Center is `runtime_control_center.launch.py`. Mode changes
first cancel navigation/Auto Mapping, stop velocity, select Manual, and
disarm. The new topology stays motion-interlocked until it is the sole
`map -> odom` publisher and fresh map, scan, odometry, TF, controller/drive,
Nav2 lifecycle, and AMCL state (for Localization) pass the readiness checks.
Unexpected child exit latches a fault; recovery requires an explicit Mapping
restart. PR #6 SHA `5b3ff90` passed Jazzy CI. Owner-run simulation
verification remains pending.

### Current implementation update — Stop-Wait and managed Return Home

Mission goals now remain owned by the gateway mission manager through obstacle
wait, clearance verification, and same-goal resume. The Navigation and
Exploration behavior trees do not execute recovery motion or active route
replanning around a blocked obstacle. Explicit Pause retains a goal only for
operator Resume; STOP, Cancel, Disarm, session loss, mode change, and faults
invalidate the mission.

Natural Auto Mapping completion validates a known-free, footprint-clear route
to Home, then sends Home through the same mission manager on robot and
simulation paths. Robot Auto Mapping records Home through the supervisor before
the session starts; simulation stores the accepted start pose. Obstacle wait
and cancellation are covered by gateway and supervisor regressions, including
cancel races while Home is being recorded or managed Return Home is being
prepared. Home execution and resume use a no-replan behavior tree with the
known-space planner (`allow_unknown: false`). A failed cancel-send retries
until the original goal settles, then clears its pending state. The local
Python suite passes 669 tests with 120 environment skips, 2 ROS-message
deselections, and 15 subtests. Candidate CI passed; owner-run end-to-end
simulation remains a gate.

Status vocabulary: NOT STARTED, IN PROGRESS, IMPLEMENTED, CLOUD TESTED,
READY FOR LOCAL SIMULATION, LOCAL SIMULATION VERIFIED, HARDWARE VERIFIED,
BLOCKED. Multiple evidence states may be recorded as prose, but do not promote
a workstream to local or hardware verification without evidence from that
environment.

The builder-readiness review found that concurrent-client handoff behavior
needed an owner decision. The owner approved one exclusive owner lease,
read-only access for the non-owner, and an explicit handoff that stops motion,
cancels the active mission, disarms, and requires the new owner to claim,
arm, and issue a new command. Session loss or replacement also invalidates a
mission; it must never auto-resume.

### Implementation update — 2026-11-29

- `1ffe85e` adds simulation odometry from the two rear encoder joints plus
  fresh gyro Z, publishes separate `/imu/data`, and keeps four-wheel
  controller odometry diagnostic-only. Built-in unit and sensor-contract
  checks pass 7/7; values marked provisional have not been measured.
- `474b708` adds the exclusive ROS operator lease/command/state API. `7f527ea`
  adds the RViz panel and makes Dashboard ownership visible and actionable.
  Dashboard ownership state now updates even when the map is invalid, and the
  browser's local command gate expires stale ownership state.
- Dashboard verification at `7f527ea`: lint, typecheck, 213 tests, and
  production build passed. The build retains the existing large-chunk warning.
  Four RViz profile tests and seven Digital Twin unit/sensor tests passed
  under Python `unittest`; four lease assertions and the no-map WebSocket
  state update passed direct Python harnesses.
- Dashboard/firmware CI run `46278343961` passed at `7f527ea`, including
  Dashboard checks, ESP32 native tests/board builds, and OpenBot checks.
  Jazzy CI run `46278343887` failed at the plugin build because the focused
  widget pointer was const when passed to `qobject_cast`. Commit `2ee2bc7`
  fixed the compile error. Rerun `46278912442` built and tested the workspace,
  but its report step found two outdated test-double errors and three new
  simulation-package copyright/style failures. Commit `6397898` fixes those
  findings; Jazzy rerun `46279683278` passed: 12 packages built, 790 test
  results, 0 errors, 0 failures, and 4 skipped. This Cloud checkout has no
  `/opt/ros/jazzy`, `colcon`, or `pytest`, so the plugin build and package
  pytest suite require CI. Full Gazebo/RViz execution remains owner-run
  locally.
- Commit `fe9a6bd` writes a versioned metadata sidecar only after SLAM saves
  the occupancy map and pose graph successfully. It binds a UUID to SHA-256
  hashes for YAML, image, `.posegraph`, and `.data`; malformed YAML, missing
  files, out-of-directory images, or changed content fail validation. Legacy
  occupancy maps remain loadable for Localization. Commit `6c6c7b6` updates
  the save-path test double for the background metadata worker. Jazzy CI run
  `46282365569` passed at `6c6c7b6`: 12 packages, 797 tests, 0 errors,
  0 failures, and 4 skipped. The focused metadata suite passes 7/7 locally.
  This validates file identity/integrity, not runtime SLAM pose-graph
  compatibility or a mode transition.

### Implementation milestones

1. **Shared operator API and authority.** Map current gateway command/service
   boundaries; add a small ROS owner/command/state API and make Dashboard's
   WebSocket and the new RViz panel adapters call the same gateway policy.
   Preserve ESP32 final authority, existing drive leases, STOP/Arm/Disarm,
   PS4 takeover, Collision Monitor, and guarded Nav2 proxy. A simultaneous
   non-owner is read-only; explicit handoff stops, cancels, and disarms before
   the new owner can explicitly arm and issue a fresh command. Add regression
   coverage for Dashboard-only, RViz-only, handoff, replaced/lost owner,
   reconnect, and manual-input focus loss. Commit once both adapters use the
   shared authority and focused ROS checks pass.
2. **RViz operator panel and profiles.** Implement the requested status,
   diagnostics, Arm/Disarm/STOP, Manual/Auto, LiDAR, mapping/navigation/map,
   mission, Home, and hold-to-drive controls using milestone 1's API. Keep
   Mapping and Navigation configs map-fixed and top-down; correct the current
   `navigation.rviz` package lookup. Add panel/API and launch tests. Commit a
   runnable RViz-only operator slice and document its exact local launch.
3. **Runtime mode and map manager.** Add serialized Create New/Extend Existing
   map artifact validation, in-process Mapping <-> Localization/Navigation
   transition, stop/cancel/disarm/rollback/readiness checks, Initial Pose,
   AMCL gating, and exactly one map-to-odom publisher. Add failure/rollback,
   stale goal/Home invalidation, pose-graph compatibility, and ownership tests.
   Commit after supported builds and focused tests pass.
4. **Mission-manager Stop-Wait-Auto-Resume.** Add observable wait/clearance/
   resume states. Stop and settle the active Nav2 action before recovery can
   move; retain the logical mission ID and original goal; prohibit Spin,
   Backup, alternate frontiers, and detours while blocked. Resume only after
   validated fresh clearance and all owner, drive, LiDAR, odometry, localization,
   TF, Nav2, pause/STOP/fault checks pass. Preserve genuine progress failure
   behavior outside the intentional wait. Add unit/integration regressions for
   both successful same-goal resume and every non-resume cause. No threshold
   is weakened to make a test pass. Pause preserves a settled mission for
   explicit Resume only; STOP, Cancel, Disarm, owner/session loss, Wi-Fi loss,
   stale sensing, localization loss, or hardware fault invalidates it and
   requires a fresh mission after the safety state is cleared.
5. **Unknown-start exploration and natural completion.** Start without manual
   seed; validate stationary observations, pose, and TF; record Home; choose
   safe reachable frontiers; keep blocked/canceled/paused/fault outcomes
   distinct. On natural completion only, validate and save occupancy plus pose
   graph/metadata, validate Home and a known-free route, then Return Home under
   the same wait policy. Add tests proving other terminal states never
   auto-save-and-return. Commit after the Cloud-supported ROS/integration
   checks pass.
6. **Production-equivalent Digital Twin sensors.** Preserve four Mecanum
   wheels. Add simulated outputs for the two production encoder channels and
   IMU interface; have autonomy consume only those sensors and keep ground
   truth evaluation-only. Reconcile LiDAR frame/scan/occlusion and collision
   geometry using available evidence; mark unmeasured dimensions, mass,
   extrinsics, bias, and noise provisional. Do not invent calibration. Add
   unit/static checks and acceptance instrumentation for forward/reverse,
   strafe, rotation, diagonal, odometry error, scan alignment, and occlusion.
7. **Simulation scenarios and runbook.** Reuse existing worlds/scripts; add
   the dynamic-obstacle Stop-Wait, unknown-space exploration, saved-map
   localization, Extend Existing, mode-switch, and auto-save/Return Home
   scenarios. Keep the existing GitHub Actions gates. Run supported headless
   checks in Cloud only when dependencies are available; full GUI/interactive
   execution is owner-local. Verify every pull/build/launch/test/recording
   command against implemented files before publishing the runbook.
8. **Review and release preparation.** Run focused checks after each change,
   then the supported subsystem regressions at each candidate. Review the
   combined diff for ownership/safety bypasses and stale status text. Deliver
   exact branch/SHA, commit, file/dependency list, commands, scenario steps,
   expected behavior, thresholds, bag/log collection, Cloud results, local
   pending checks, and blockers. Do not declare simulation acceptance until
   local evidence arrives; hardware remains a separate supervised gate.

### Acceptance evidence at the refreshed baseline

- ROS CI run `45973997659` at `df3d8da`: PASS, 10 packages, 747 tests,
  0 errors/failures, 4 cppcheck skips.
- Focused Gazebo run `45973997742` at `df3d8da`: FAIL. Corner goal 1 passed;
  goal 2 was rejected with no reason captured. Frontier timed out before an
  action/goal/motion was recorded and logged Nav2 lifecycle service timeouts.
  Root causes remain undetermined.
- Dashboard/Firmware run `45959308268` at older SHA `678a493`: PASS; not a
  candidate-SHA gate. Current same-revision full Gazebo and end-to-end
  simulation acceptance are not established.
- Candidate `3e28af2d8707ee9da781f8f30ec71fafe807bee5` on
  `codex/phase1-rviz-autonomy-plan` fixes the real Navigation RViz config
  lookup and adds Mapping/Navigation profile regression coverage. GitHub ROS 2
  Jazzy run `46272678646`: PASS, 10 packages, 749 tests, 0 errors/failures,
  4 cppcheck skips. The code is also pycompiled and the resolved profile path
  exists in the source tree. The Cloud workspace itself lacks Jazzy and
  pytest, so the package test ran in GitHub CI rather than locally. No Gazebo
  scenario was run on this candidate; local GUI validation remains pending.
- Owner reports Manual Control, Wi-Fi, LiDAR, and SLAM map generation working,
  with previous straight-line drift no longer observed. Auto Navigation,
  Auto Mapping, calibration, and complete physical safety acceptance remain
  unverified. No physical action was taken in this audit.

### Local simulation handoff checklist

For each milestone marked READY FOR LOCAL SIMULATION, attach the exact branch
and SHA; changed files/dependencies; verified `git pull` and build commands;
implemented Gazebo GUI/RViz commands and parameters; ordered test steps;
expected state/pose/map behavior and acceptance criteria; `ros2 bag` and log
collection commands; tests actually run in Cloud; local-only tests; and known
limitations. The owner should return the tested SHA plus logs, screenshots,
bags, and observed behavior. Do not invent launch names or claim a scenario
passed until its evidence is reviewed.

---

## Current execution checklist — 2026-11-27

### Local observations — 2026-11-27

- Fetch and `git ls-remote` show local and remote branch at `e4ae6a9190dab76c40160d19915a73ba63d120cf`; pre-existing Dashboard edits remain uncommitted. No other active local Codex chat was visible in the recent thread listing; this does not prove no external session exists.
- Frontier scan diagnostics passed a TF `TransformStamped` to a helper expecting `Transform`. A real ROS message regression reproduced the reported `AttributeError`; after correcting the helper, `python3 -m pytest -q scripts/test/test_frontier_acceptance.py` passed 38 tests in sourced Jazzy. This is a harness fix only; Frontier acceptance has not passed.
- Local Dashboard with the pre-existing edits: lint, typecheck, 203 tests and production build passed; the build reported a large-chunk warning. PlatformIO native: 351 tests passed; `s3_serial` build passed, no flash performed. These results are not a clean candidate-SHA gate.
- Local `s3_diagnostic` and `s3_wheel_test` builds also passed; OpenBot native tests passed 7/7 and its `yolo_uno_openbot` board build passed. An isolated WSL colcon build finished all 10 packages; isolated `colcon test` reported 744 tests, 0 errors/failures and 4 skipped cppcheck source-file cases in `vehicle_mppi_critics`. `python3 -m pytest -q scripts/test` passed 93 tests. All firmware operations were builds/tests only.
- WSL2 Ubuntu 24.04 has Jazzy, Gazebo Sim 8.11.0 and PyYAML 6.0.1; Windows PlatformIO virtualenv has Core 6.2.0 and PyYAML 6.0.3. WSL reported 6.5 GiB available memory and 36 GiB free on D: at inspection.
- Read-only HTTP `/status` at `172.28.182.35` identified firmware `orc-lds02rr-8`, source revision `e4ae6a9`, `s3_serial`. Twenty requests had zero HTTP errors, 21.1–202.1 ms elapsed (mean 46.9 ms); these are HTTP timings, not drive RTT or a packet-loss test. Battery samples were 8.2–8.3 V; encoder counts stayed 1694 and -358; raw gyro mean was -0.01054 rad/s (range -0.01306 to -0.00693). The observed zero commands and encoder counts do not establish a calibrated stationary bias or hardware safety acceptance.
- Passive ROS bag `_work/diagnostics/20261127-local/rosbag` recorded 16.34 s: 125 odometry, 915 TF, 17 map and 122 hardware-status messages, but zero raw or filtered scans. `/scan_raw` publisher existed and was configured for `127.0.0.1:8769`; no corresponding listener or radar process was observed during inspection. The 97×109, 0.05 m map can be stale. Scan coverage, self-occlusion and filtering cannot be evaluated from this recording. Status samples and `bag-info.txt` are in the same ignored directory. No motion command, motor arming or flashing was performed.
- The prior scan-node log shows roughly 5 Hz and 265–271 valid samples of 360 before a TCP bridge disconnect at 07:02:22 UTC, after stale frames and an 11-sequence gap. This historical node log is not synchronized raw/filtered evidence and does not identify the disconnect cause or the physical source of missing returns. Focused Frontier, map/TF and acceptance-shutdown tests passed 55/55 on the current working tree.
- At UTC epoch 1795764228 the published map retained stamp 1795762920 (~21 min 48 s old), while odometry had a current timestamp. Map publication frequency alone therefore does not establish fresh mapping.
- The observed `robot_mapping` launch parent, radar bridge and dashboard gateway were no longer running, while the scan, odometry, filter, SLAM and RViz child processes remained. Do not treat this orphaned graph as a healthy full bringup. Radar startup can send LiDAR stop/control messages and the robot reported PS4 as its active control source; no bridge restart was attempted during this observation.
- GitHub Actions at `e4ae6a9`: ROS [45937546356](https://github.com/duytruongdong1808-maker/mecanum-autonomous-robot/actions/runs/45937546356) and Dashboard/Firmware [45937546339](https://github.com/duytruongdong1808-maker/mecanum-autonomous-robot/actions/runs/45937546339) succeeded. Focused Gazebo [45937546314](https://github.com/duytruongdong1808-maker/mecanum-autonomous-robot/actions/runs/45937546314) passed Corner (goal errors 0.032 and 0.017 m, zero recorded collision samples) and failed Frontier with the `TransformStamped` exception. This focused run does not establish all five groups at one SHA. Artifact `15171561632` is saved as `_work/diagnostics/20261127-local/gazebo-45937546314.zip` and its SHA-256 matches GitHub. Its final diagnostic shows exploration still idle with zero attempts at the exception, not a completed exploration trial. The mistakenly requested nonexistent `scripts/test/test_challenge_acceptance.py` ran no tests.
- That simulation artifact has one aggregate paired scan: 344/360 raw finite returns versus 240/360 filtered, with 104 finite-to-NaN; both rear diagonals contain zero valid filtered returns in this sample. Its endpoint CSV contains only the header because the exception interrupted writing. One simulated sample and no contemporaneous real scan cannot establish whether bars, filtering or environment caused the losses; do not clear unseen space or change the filter on this evidence.
- Calibration calculator unit tests passed 6/6, and its blank worksheet was rejected for missing measured motor direction. These checks do not supply calibration measurements or validate wheel pulses, direction, feedforward or yaw control.
- At `67d032c`, focused Gazebo [45957728001](https://github.com/duytruongdong1808-maker/mecanum-autonomous-robot/actions/runs/45957728001) passed Corner (0.040/0.015 m goal errors; zero recorded collision samples) but failed Frontier before Start while trying to align latest ground truth with TF, which lagged the requested timestamp by 0.481 s. Artifact `_work/diagnostics/20261127-local/gazebo-45957728001.zip` matches GitHub SHA-256. The TF-type exception no longer occurred; exploration remained idle, so this is not an exploration PASS. Dashboard/Firmware CI [45957728012](https://github.com/duytruongdong1808-maker/mecanum-autonomous-robot/actions/runs/45957728012) passed.
- The harness now tries recent buffered truth samples for an exact-stamp TF pair instead of repeatedly chasing the newest unavailable timestamp; the pre-motion anchor must be no more than one simulated second old. Tests reproduced delayed TF and rejection of a stale anchor before the correction; `python3 -m pytest -q scripts/test` passed 95 tests. Focused Gazebo and full acceptance must be rerun at the next source SHA; this change does not change navigation, clearance or collision thresholds.
- Offline selector replay of the final idle map and last gateway pose in artifact `15180185414`, using profile-derived 0.46694 m clearance and 0.293/0.181 m start filter half-dimensions, returned `blocked` with zero eligible frontiers. The map and pose were not proven exactly synchronized, and the run had not started exploration; this is a diagnostic snapshot, not a new live run or proof of the next result.
- The same replay contained 1,050 free cells and 482 frontier cells but **zero cells** satisfying the existing 0.46694 m conservative clearance. The maximum conservative distance from a blocked/unknown cell was approximately 0.365 m. This explains the selector result for that snapshot independently of reachability search; it does not justify relaxing clearance or filling unknown cells.
- The same artifact recorded 35 paired-scan snapshots: each had 344/360 valid raw versus 240/360 filtered, including 45/45 raw and 0/45 filtered rays in both rear diagonal sectors. At sim stamp 97 s, all 104 finite-to-NaN endpoints lie inside the configured padded filter rectangle; their raw distances span 0.0975–0.3117 m. This confirms filter behavior for this stationary simulated view, not whether every return is a physical support bar or whether the real vehicle has the same occlusion.
- Focused Gazebo [45959308270](https://github.com/duytruongdong1808-maker/mecanum-autonomous-robot/actions/runs/45959308270) at `678a493` passed Corner (0.033/0.015 m errors, zero recorded collision samples) but rejected Frontier Start as `drive controller is not active`. The anchor succeeded at matching stamp 6.88 s. Artifact `15180483070` is stored at `_work/diagnostics/20261127-local/gazebo-45959308270.zip` with its SHA-256 verified. Gateway trace showed readiness alternating between true and stale controller; during one interval simulation advanced 0.786 s over 2.07 wall seconds. The 0.25 s health timer used simulated time, but the controller freshness deadline is 0.45 wall seconds, so slow simulation can exceed that deadline. Dashboard/Firmware CI [45959308268](https://github.com/duytruongdong1808-maker/mecanum-autonomous-robot/actions/runs/45959308268) passed.
- A real ROS test reproduced suspended health polling with paused simulated clock. The health timer now uses a steady clock while preserving the 0.45 s freshness threshold; 35 focused timer/exploration/safety tests and the gateway package's 215 tests passed. This addresses the identified clock mismatch but CI must establish whether it resolves the live readiness failure and whether exploration progresses.

> **Authoritative current snapshot; older status tables and progress logs below are historical evidence.** Design: [AGV Phase 1 final completion](../specs/2026-11-27-agv-final-completion-design.md). Remote was fast-forwarded to `2251981`; acceptance changes are in `b30f9da`. No hardware motion or calibration data. Focused Gazebo and candidate-SHA CI are still pending.

### Current verification (GitHub logs reviewed)

- ROS CI [45891125356](https://github.com/duytruongdong1808-maker/mecanum-autonomous-robot/actions/runs/45891125356) at ce7f53c: 10 packages, 742 tests, 738 passed, 0 failures/errors, 4 cppcheck skips only. Dashboard/firmware CI [45889676798](https://github.com/duytruongdong1808-maker/mecanum-autonomous-robot/actions/runs/45889676798) at 184a707: 209 Dashboard tests/lint/typecheck/build, 351 firmware native, board builds and OpenBot PASS.
- Both full Gazebo runs [45889676750](https://github.com/duytruongdong1808-maker/mecanum-autonomous-robot/actions/runs/45889676750) (184a707) and [45891125226](https://github.com/duytruongdong1808-maker/mecanum-autonomous-robot/actions/runs/45891125226) (ce7f53c) have **completed with failure**, not pending. Setup/build/ROS regression succeeded; both passed 3/5 groups: headless, dynamic obstacle and warehouse. Mecanum challenges and Frontier failed. Earlier 4/5 at c6577c4 is historical only.
- Latest run headless errors 0.145/0.016 m, dynamic obstacle error 0.107 m (closest approach 0.698 m), Warehouse goal errors 0.170/0.180/0.178 m (minimum cart clearances 0.121/0.098/0.153 m). Corner first goal 0.039 m error, then map height gate 85 vs 117 failed. Slalom 0.138 m and docking 0.025 m succeeded; these do not make the challenge group PASS.
- Frontier 184a707 blocked before two distinct goals; ce7f53c accepted Start but timed out after 1200 s without Stop acceptance. The newer log alone does not establish whether any goal/motion occurred. Retrieve artifacts; do not claim 0 collisions or map growth for Frontier.
- Full artifacts are preserved and examined at `/workspace/agv-evidence/`; both Frontier archives lack raw scans, map cells and goal/result traces, so exact replay is unavailable. Current Cloud overlay has about 896 MiB free; local Gazebo was not installed. No new simulation or physical test has run on `b30f9da`.

| Workstream | Current status | Remaining gate |
| --- | --- | --- |
| WIFI-01 Motor control | Calculator/worksheet and controller code exist; compensation disabled | Supervised measurements, calibration, bench/floor verification |
| WIFI-02 Safety | Firmware/gateway guards implemented; earlier CI passed | Regression review and hardware STOP/watchdog/proximity verification |
| WIFI-03 Wireless ROS & SLAM | Wi-Fi, SLAM, AMCL, map manager implemented | Perception diagnosis, map quality and real link/localization |
| WIFI-04 Navigation/Auto Mapping | Nav2 readiness and exploration lifecycle implemented | Corner and Frontier acceptance failures |
| WIFI-05 Testing/release | ROS/firmware/UI CI passed on prior code; handoff/checklist exist | Same-SHA full CI + Gazebo 5/5, physical acceptance, stable baseline |

### Task F0 — Evidence capture and reproducibility (P0, prerequisite to F1–F3)

- [ ] Read AGENTS.md, final spec, existing Auto Mapping docs and current git status; fetch remote without overwriting local work. Check latest workflow runs and artifact permissions.
- [ ] Preserve both failing run logs/maps/trajectories in an untracked evidence directory, with source SHAs and manifest. If downloads denied, document exact error and available log evidence.
- [ ] Inspect `scripts/test/acceptance_frontier_exploration.py`, `scripts/test/acceptance_challenge_worlds.sh`, `scripts/test/validate_map_tf.py`, relevant launch configs and gateway. Reproduce failure from captured map and event inputs; do not assume the two Frontier failures have one cause.
- [ ] Record baseline metrics, safety invariants, current environment storage and CI resource limits before changes. Use narrow tests, TDD and artifact-driven review.

### Task F1 — LiDAR/SLAM root cause (P0, WIFI-03)

**Files to inspect:** `ros2_ws/src/vehicle_lidar/vehicle_lidar/footprint_filter.py`, package test/test_footprint_filter.py, `config/robot/robot_params*.yaml`, `ros2_ws/src/vehicle_localization/config/slam.yaml`, simulation/real bringup launch and robot description.

- [ ] Capture synchronized /scan_raw, /scan, TF, mask/geometry and occupancy snapshots. Quantify per-sector finite/NaN/inf before/after, masked endpoints and timestamps. Confirm which points correspond to the rear parallel bars and whether external returns are incorrectly masked.
- [ ] Verify physical collision footprint separately from scan-plane self-return mask; compare sim geometry and real measurements (missing real data remains hardware-blocked).
- [ ] Replay scan/map samples and add failing regression for each identified defect. Compare 0.03/0.05 m resolution, scan angular spacing, actual range vs SLAM max range, map update/time/TF behavior under identical inputs.
- [ ] Implement only justified corrections; preserve NaN for occluded rays, do not interpolate unseen free space or shrink safety thresholds. If a safe observation maneuver is proven, test its bounded policy and cancellation; otherwise keep supervised manual seed fallback.
- [ ] Run focused LiDAR/SLAM/launch tests and inspect maps; attach evidence comparing before/after. Record exact remaining uncertainty.

### Task F2 — Frontier selector, lifecycle and harness (P0, WIFI-04)

**Files to inspect:** `ros2_ws/src/vehicle_dashboard_gateway/vehicle_dashboard_gateway/{frontier,exploration,gateway,command_session}.py`, gateway tests/test_frontier.py, test_exploration.py, test_gateway_exploration.py; `scripts/test/acceptance_frontier_exploration.py`, `scripts/test/test_frontier_acceptance.py`, exploration BT, readiness/proxy and Dashboard AutoMappingPanel.

- [ ] Replay the failing occupancy grid and selector inputs; verify origin/yaw, bounds, reachable known-free cells, clearance, LOS, attempt blacklist and temporary start-seed scope. Preserve 0.467 m observed configured simulation viewpoint clearance unless an independently justified geometry correction is reviewed; never reduce it just to pass.
- [ ] Trace Start/Resume/retry/post-goal map reception, source stamps and sim/wall clocks. Trace accepted/pending action IDs, readiness, feedback, result/cancel and deadlines to explain latest timeout. Check acceptance WebSocket predicates and ground-truth capture; separate product defect from harness defect.
- [ ] Add regression tests reproducing actual failure; verify bounded waits, fresh-but-identical map, map stale/invalid, failed/canceled goal, late acceptance, STOP/Manual/disarm/reconnect/Return Home preemption, paused and blocked states.
- [ ] Correct only proven defects through existing goal proxy, mux and collision monitor. No new command lane, no unknown-space route, no synthetic occupancy clearing.
- [ ] Run focused gateway/bringup/UI and acceptance-helper tests. Run targeted frontier_exploration on the Gazebo runner (or sourced local compatible Gazebo). Confirm distinct goals >=2, measured successful goal, actual movement, existing map-growth/clearance/collision checks, Pause/Resume/Stop, zero settled controller reference/no new attempts after Stop, map save.
- [ ] Repeat previously failing case to assess reproducibility. If safely blocked, record actual reason; do not mark success. Update spec only for verified design changes.

### Task F3 — Corner map readiness (P0, WIFI-04/05; parallel with F1/F2 when files do not overlap)

- [ ] Inspect original challenge map requirements and world geometry; compare validator width >=60 and expanded height >=117 cells with current 0.05 m map and old 0.03 m resolution. Confirm intended physical bounds and actual known-free north aisle coverage.
- [ ] Add regression tests for equivalent metre-based coverage across resolutions, insufficient coverage and invalid resolution. Correct only verified resolution-dependent thresholds; preserve physical intent, goal tolerances and collision criteria.
- [ ] Run `bash scripts/test/acceptance_challenge_worlds.sh corner` in a compatible sourced simulation environment. On current Actions workflow use mecanum_challenges dispatch (no corner-only input); add a focused dispatch only if needed and independently review. Verify both Corner goals and map/TF readiness. Run remaining Slalom/Docking regressions.

### Task F4 — Independent software/safety review (P1, WIFI-01/02/03/04)

- [ ] Audit existing calibration calculator and blank worksheet; ensure invalid/missing measurements reject, ARM/PULSE/STOP confirmation preserved, feedforward/yaw PID disabled until user data. Do not implement four-encoder PID or fabricate gains.
- [ ] Verify command authority, PS4 freshness, Dashboard STOP, stale scan, watchdog, low battery, reconnect, Manual takeover and RTH. Test failure paths, not just normal motion.
- [ ] Verify real Mapping vs Localization launch, map load/initial pose guards, one TF authority, Home invalidation and revalidation. Verify Navigation readiness cancels on loss of prerequisites.
- [ ] Verify existing Dashboard controls and diagnostics explain readiness, waiting map, unsafe frontier, stop reasons and unavailable measurements. Keep current UI design and avoid duplicate feature work.
- [ ] Independent review of diffs and safety regressions; record review findings and fix confirmed defects.

### Task F5 — Full software/simulation release gate (P0, after F1–F4)

- [ ] Source /opt/ros/jazzy/setup.bash; in ros2_ws run colcon build --symlink-install --parallel-workers 2; source install/setup.bash; colcon test --parallel-workers 2 --event-handlers console_direct+; colcon test-result --verbose. Record counts and every skip/deselection; four historical cppcheck skips are not permission to skip functional tests.
- [ ] In firmware/esp32_mecanum_controller run pio test -e native and existing CI board build matrix; run existing OpenBot tests/build. In dashboard run npm ci, lint, typecheck, test and production build per package scripts/CI. Check git diff --check.
- [ ] At one candidate source SHA run full Gazebo suite: acceptance_headless.sh, acceptance_dynamic_obstacle.sh, acceptance_warehouse.sh, acceptance_challenge_worlds.sh, acceptance_frontier_exploration.sh. All 5 groups PASS; keep exact safety and meaningful physical thresholds. Repeat prior flaky scenarios and report metrics (goal errors, minimum clearance, collisions, map growth, goals, stop settling). Upload real artifacts and record run IDs/source SHA.
- [ ] Check cloud resources before install; reuse dedicated runner; don't repeatedly trigger full runs for speculative changes or prune active data. Use focused suites first; if blocked by quota/storage/permissions, provide exact commands and retain open status.
- [ ] Reconcile README, architecture, launch/config docs and hardware/Android guides; preserve earlier progress history. Commit focused changes and publish normally without force/merge. Mark Software Release Candidate — Hardware Validation Required only when Gates A–D in the spec pass.

### Task F6 — Physical acceptance and stable baseline (owner-operated; HARDWARE VALIDATION REQUIRED)

- [ ] Owner measures wheel/encoder geometry, LiDAR mount and scan-plane occlusion, gyro bias, wheel sweep curves, direction and battery behavior using existing `tools/calibration/wheel_sweep_template.csv` and `calculate_motor_feedforward.py`. No guessed calibration.
- [ ] Confirm firmware identity; secure lifted wheels and supervised power cutoff. Verify motor directions, STOP/disarm, command loss, stale scan and PS4 freshness. No independent physical E-stop; do not claim unattended safety.
- [ ] Only after bench safety passes, run supervised low-speed floor tests, three 2 m trials before/after calibration, all Mecanum directions, proximity escape, scan quality/Wi-Fi timing/odometry, real RViz/SLAM and saved-map localization. Record measured errors and review controller gains before enabling.
- [ ] After prior checks and simulation pass, supervise Auto Navigation, Auto Mapping, STOP/cancel/RTH and continuous-run tests. Record actual logs, failures and limitations.
- [ ] With owner approval, mark hardware gate PASS and select stable commit only after all gates. Complete Android handoff without merging or implementing android-integration here.

**Execution rule:** Use installed Superpowers systematic-debugging, TDD, executing-plans, code review and verification-before-completion if available. Work through open tasks; no checkbox may be ticked without evidence. Update this section and progress log after each verified step. Keep five workstreams, no competing master plan.

---

## Historical audit snapshot and progress history (preserved)

> Audit baseline: `feat/dashboard-glass-redesign` at `3e1b179fedf9f3ec58ac0b9e24a0cdee270cf04b`.
> Latest full acceptance run: `45871020879` at `c6577c4`. Headless mapping and saved-map localization passed at 0.021 m and 0.010 m final error; dynamic obstacle passed at 0.144 m with 1.286 m nearest approach; Warehouse phases passed at 0.196/0.199/0.168 m goal error and 0.129/0.146/0.099 m cart clearance; Mecanum Slalom/Corner/Docking passed at 0.134/0.032/0.017/0.031 m. All recorded collision counts were zero. Frontier reached Gateway exploration but selected no goal: `blocked: no reachable safe frontier viewpoint remains`; its map start window remained unknown beneath the robot.
> Branch `feat/dashboard-glass-redesign` is published through `ce7f53c` (0 ahead / 0 behind). Start, retryable failed/canceled results and Resume wait for a new valid map reception before selecting; the Dashboard exposes that wait. The full Gazebo run `45889676750` at `184a707` is still running. Earlier targeted run `45886851803` at `3fb4fbc` passed Gazebo install, the 10-package ROS build and 739-test regression (0 failures/errors, 4 skips), then Frontier blocked before its first goal. After fixing the diagnostic subscription QoS and changing SLAM resolution to 0.05 m, the run received 2 scans; the 2.05 m square map window around the Gateway pose contained 785 free / 896 unknown / 0 occupied cells. The selector still found no viewpoint at its configured 0.467 m clearance. It recorded 0.065 m conservative start-cell clearance. No safety threshold or unknown-space policy was lowered.
> Latest ROS regression `45886851803` passed: 739 tests, 735 passed, 0 failures/errors, 4 cppcheck checks skipped for the known cppcheck 2.13.0 performance issue (the four file targets are listed below). No functional ROS test was skipped. No hardware motion.

## Audit and status

| Task | Implementation | Automated verification | Hardware verification | Status |
| --- | --- | --- | --- | --- |
| ESP32-S3 control, Mecanum kinematics, authenticated UDP, TCP LiDAR | Implemented; existing authority and wire protocols retained | Remote CI `45854959622` passed firmware native 351/351, production/diagnostic/wheel-test board builds, and existing OpenBot tests/build | Link timing, command age and scan quality unverified | Hardware validation required |
| Motor feedforward and body yaw-rate correction | Implemented but disabled; gains remain identity/zero | Existing controller tests plus calibration calculator tests | No motor curves, gyro bias or trajectory measurements | Hardware validation required |
| Wheel sweep calibration workflow | Implemented; blank CSV template and strict calculator committed in `5afbd20` | 6 Python tests passed; native firmware suite passed | No measured values supplied; feedforward stays disabled | Hardware validation required |
| Proximity guard, LiDAR stale protection, PS4 freshness and Manual recovery | Implemented in firmware; dashboard freshness gate now also requires a fresh scan | Firmware native suite passed; Dashboard ROS tests cover stale scan fallback and zeroing | Footprint, mount, clearance and stopping distance unverified | Hardware validation required |
| Wi-Fi ROS, odometry, SLAM and map saving | Implemented; transport and source drivers exist | ROS workspace tests passed; odometry timing regression fixed in `1b8a9ca` | UART/scan rate, Wi-Fi latency, odometry drift and map quality unmeasured | Hardware validation required |
| Real saved-map localization | Implemented in `robot_mapping.launch.py`; AMCL waits for an operator pose, no default pose is injected | Launch and readiness policy tests passed | Localization and relocalization not exercised on the vehicle | Hardware validation required |
| Real Nav2 readiness and goal admission | Implemented; one action proxy checks link/Auto lock, hardware, stamped sensors, map, localizer/TF, lifecycle servers and safety; cancels on loss | Regression and full ROS suite passed | No real goal admitted on the robot | Hardware validation required |
| Auto Navigation, Collision Monitor and Return Home | Implemented in software; existing command lane and thresholds preserved | Existing ROS, gateway and simulation unit coverage passed | Vehicle acceptance not performed | Hardware validation required |
| Frontier exploration and Auto Mapping | Gateway-owned lifecycle, known-space planner, Dashboard controls, map save and optional safe Return Home are implemented. The bounded self-filter seed may start from a free or unknown cell; escape remains through known-free cells with physical-footprint clearance, candidate/LOS checks use the original map and NavFn `allow_unknown: false` is unchanged. Start, retryable failed/canceled goal results and Resume wait for a fresh map reception before selecting. | Run `45886851803` passed the 10-package ROS build and 739-test regression (735 passed, 0 failures/errors, 4 cppcheck skips), but Frontier remained `blocked: no reachable safe frontier viewpoint remains` before its first goal. Its 0.05 m map had 785 free / 896 unknown / 0 occupied cells in the 2.05 m square window around the Gateway pose; conservative start clearance was 0.065 m. Scan diagnostics received 2 messages. No goal, goal accuracy, map expansion, collision, Pause or Stop evidence was produced. Local verification after the latest lifecycle changes: Gateway package tests 210 passed, 2 environment-dependent timestamp/API tests deselected; Dashboard 29 files / 209 tests, lint, typecheck and production build passed. Commit `ce7f53c` is published; its ROS and full Gazebo checks are pending. No safety threshold or unknown-space policy changed. | Hardware acceptance not run | In progress |
| Dashboard mapping/localization manager and Auto Mapping progress | Map Manager, guarded map switching, initial pose, and mapping controls/progress are implemented; Start now displays its fresh-map wait state. | Dashboard/firmware CI `45889676798` at `184a707` passed: Dashboard lint/typecheck, 29 files / 209 tests / production build; firmware native 351/351 and production/diagnostic/wheel-test board builds; OpenBot tests/build. Production Dashboard build retains the existing large RobotModel chunk warning. | Saved-map localization and Home revalidation not exercised on vehicle | Hardware validation required |
| ROS 2 Jazzy CI | Path-filtered workflow remains bounded at 2 workers / 30 minutes and retains test artifacts. | Remote run `45891125356` at `ce7f53c` passed the 10-package build and full suite: 742 cases, 738 passed, 0 failures/errors, 4 skipped. The four skips are only `vehicle_mppi_critics.cppcheck` static checks for `visibility_cost.hpp`, `visibility_critic.hpp`, `visibility_critic.cpp` and `test_visibility_cost.cpp`; each records cppcheck 2.13.0 performance issues. No functional ROS test was skipped. | N/A | Automated tests passed |
| Gazebo Harmonic and acceptance workflow | Separate Ubuntu 24.04 / ROS Jazzy runner installs Gazebo Harmonic and retains logs/maps/results. | Full run `45871020879` passed 4/5 groups: online mapping (0.021 m), saved-map localization (0.010 m), dynamic obstacle (0.144 m error; 1.286 m nearest approach), Warehouse (goal errors 0.196/0.199/0.168 m; cart clearances 0.129/0.146/0.099 m), and Mecanum Slalom/Corner/Docking (0.134/0.032/0.017/0.031 m). All recorded collisions were zero. Target run `45886851803` reached Frontier and still failed before its first goal at the unchanged 0.467 m clearance. Required all-suite rerun is pending the current Start/map-wait lifecycle change. | N/A | In progress |
| Stable release and Android handoff | Added supervised hardware checklist, Android handoff document, and Map Manager / mode-transition documentation. Stable release sign-off remains pending. | ROS CI passed at both `184a707` and `ce7f53c`; Dashboard/Firmware CI passed at `184a707`; full Gazebo acceptance and all hardware acceptance remain pending. | Hardware sign-off pending | Hardware validation required |
| Cloud development environment | Active `agv-jazzy-dev` container remains mounted to the checkout; generic host shell has no ROS installation. | Latest overlay measurement: 919 MiB free; Docker image 509.4 MB, active container writable layer 3.65 GB, no volumes/build cache and 0 reclaimable space. Gazebo stays on the separate Actions runner; no prune or cleanup performed. | No physical robot access | Implemented |

## Current implementation order

1. **Extend Existing Map:** implementation and regression coverage are in PR #6. Jazzy interface verification passed at `5b3ff90`; the owner-run success, invalid-pose, failed-alignment/retry and TF-authority scenarios remain pending.
2. **Mission manager and Return Home:** Stop-Wait-Auto-Resume, same-goal retention, conservative invalidation, known-space Home routing and cancel-retry handling are implemented and reviewed. Candidate CI passed; owner-run obstacle, STOP, Pause/Resume, save and Return Home scenarios remain gates.
3. **Frontier and Corner acceptance:** the map-resolution-dependent Corner coverage threshold is expressed in physical metres and regression-tested. Earlier Frontier simulation failures remain open; run the local scenarios in `docs/simulation/rviz-control-center-local-handoff.md` and capture goal, map-growth, clearance, collision and stop-settling evidence without relaxing unknown-space or safety policies.
4. **Physical data and acceptance:** owner measurements and supervised checks for wheel geometry, LiDAR mount, gyro, Wi-Fi, STOP, watchdog and navigation remain required. Keep feedforward and yaw correction disabled until the measured calibration data exists.
5. **Stable baseline:** select a release commit only after candidate ROS/Dashboard/firmware CI, owner-run local simulation, and supervised vehicle validation pass. `android-integration` remains untouched.

Motor feedforward, yaw PID and Heading Hold remain disabled until the owner supplies repeatable wheel, battery and gyro measurements. Do not invent encoder resolution, geometry or calibration values. No independent physical E-stop exists; Dashboard STOP and PS4 Cross are software paths and require an operator at the power cutoff during vehicle tests.

### Frontier start-seed ruling

A transient reachability seed may include free or unknown map-cell centers inside the active LiDAR self-return filter box, provided the current start cell is free or unknown. The launch reuses the filter's existing profile-derived box and padding with the current map-frame pose yaw; it does not mutate `/map`. Occupied cells near the seeded area reject the start. A temporary grid clears those seeded unknown cells only for flood-fill clearance. A bounded start escape may then traverse known-free cells that remain clear by the profile's circumscribed radius from occupied cells; unknown cells outside the seed stay blocked. Candidate viewpoints and line-of-sight checks use the original map and clearance, and Nav2 still plans with `allow_unknown: false` through the existing proxy and Collision Monitor. This addresses the observed self-return blind area without creating a map edit or an unknown-space route. Residual risk comes from map-cell quantization, incorrect profile/TF yaw, and the filter's existing padding hiding a small nearby object; those limitations require supervised hardware validation.

## Hardware data still required

- Wheel sweep rows per wheel: duty, encoder ticks/revolutions, direction and deadband; battery voltage where available.
- Measured wheel radius, wheelbase/track geometry, encoder resolution and LiDAR xyz/rpy mount.
- Gyro stationary bias and yaw sign, battery-dependent behavior, stopping distances and straight/strafe/rotation error.
- Three supervised 2 m straight trials with cross-track/yaw measurements before and after any calibration.
- On-vehicle LiDAR scan completeness/rate, Wi-Fi packet loss/RTT, saved-map relocalization, Nav2, Auto Mapping and continuous-run evidence.

## Cloud verification and constraints

- ROS 2 Jazzy: latest remote run `45854959636` at `690c754` passed `colcon build --symlink-install --parallel-workers 2` for 10 packages and 725 test cases: 721 passed, 0 failures/errors, 4 skipped. xUnit confirms the skips are only `vehicle_mppi_critics.cppcheck` static-analysis checks for `include/vehicle_mppi_critics/visibility_cost.hpp`, `include/vehicle_mppi_critics/visibility_critic.hpp`, `src/visibility_critic.cpp`, and `test/test_visibility_cost.cpp`; each records cppcheck 2.13.0 performance issues. No functional ROS test was skipped.
- Firmware: remote CI `45854959622` passed native tests (351/351), ESP32 production/diagnostic/wheel-test board builds, and the existing OpenBot tests/build. The 7.9 GB local container had previously run out of disk while downloading the board toolchain; the dedicated runner completed the builds. This confirms compilation, not flashed-vehicle behavior.
- Dashboard: remote CI `45854959622` passed lint, typecheck, 29 test files / 207 tests, and `npm run build`. Vite reports the existing ~892 kB RobotModel chunk warning; build succeeds. Host Node is v24 while CI pins Node 22.
- Calibration calculator: 6 Python tests passed; template has 84 blank rows and contains no assumed measurements.
- Storage audit: `/` and `/workspace` expose the same 7.9 GB overlay with about 1.0 GB available. `docker system df -v` reports the active `ros:jazzy-ros-core` image at 509.4 MB and active `agv-jazzy-dev` writable layer at 3.65 GB; no volumes or Docker build cache are present, and reclaimable space is 0. The active container was left running and no prune, cleanup, dependency removal or user-data deletion was performed. There is no separately mounted host filesystem visible to this workspace; host-available storage can only be reported through this shared overlay.
- Gazebo audit: `ros-jazzy-ros-gz-sim` is installed, but `gz`/`gazebo`, `gz-harmonic`, `ros-jazzy-ros-gz`, and the bridge meta-package are absent; configured apt sources do not expose `gz-harmonic`. The local filesystem cannot safely accommodate an unmeasured Gazebo dependency install. The dedicated Actions workflow is the separate simulation environment. GitHub Actions quota could not be read: the repository billing endpoint returned 404 and workflow permission endpoint returned 403 for the connected integration. The workflow is bounded, uses one job with 2 CPUs/6 GB and a 240-minute hard timeout, avoids caching, and allows one apt metadata refresh retry only for dependency downloads; failed tests are not retried automatically.
- First remote workflow attempt at `19cd163`: Dashboard/firmware CI passed. ROS CI failed in dependency resolution because the preceding step deleted apt lists and three ament Python packages declared the nonexistent `ament_pytest` rosdep key; its always-run report step also exposed the container's default `sh` shell (`source: not found`). The Gazebo workflow failed before dependency resolution when two Ubuntu security package downloads returned 404 after a 290 MB package download. Corrections retain apt lists through `rosdep`, keep only the valid `python3-pytest` test dependency, use Bash for run steps, and refresh apt metadata once before one install retry. No scenario was run in that attempt.
- Second remote workflow attempt at `127ced9`: Dashboard/firmware CI passed; ROS Jazzy CI passed its 10-package build and full test suite (723 cases, 4 skips). Gazebo Harmonic installed successfully, but `rosdep install` hit a transient Ubuntu security mirror 404 for `libasound2-dev` after downloading the dependency set; no simulation scenario started. The Gazebo workflow now refreshes apt metadata once and retries the dependency resolution step once.
- Hardware motion tests were not run. Gazebo run `45813658320` produced real headless, dynamic-obstacle and partial warehouse results, but the warehouse run failed and prevented Mecanum challenge and Frontier suites from starting. The failure and current detector correction are recorded below. CI is not evidence of real vehicle stability.
- Preserve generated `log/`, ROS build outputs, ignored secrets and `.pio/` as local artifacts; do not commit them.

## Progress log

- 2026-11-27: Published-source work is committed locally as `b30f9da` (`fix(acceptance): harden frontier and corner gates`), based on fetched remote `2251981`. Added a corner-only workflow input and made push/manual default run focused Corner + Frontier before an explicit full suite. Corner uses physical map extent and a quality gate. Frontier diagnostics now capture synchronized raw/filtered scans, TF, map/pose state, goal-time snapshots and `/plan`; acceptance checks hidden-room map growth, known-free planner paths, terminal failures and Stop sampling. Rejected Nav2 goals wait for a fresh map receipt. Hardware checklist and handoff docs were reconciled. Verification on this source: 46 Frontier/Corner helper tests PASS, Python lint/compile and shell/YAML checks PASS; ROS full suite 744 tests / 0 failures / 0 errors / 4 cppcheck skips and Dashboard 209 tests plus lint/typecheck/build PASS from the current work session. Remote Gazebo, firmware/ROS candidate CI, hardware acceptance and independent final review are not yet complete. Local untracked `log/` remains excluded.

- 2026-11-26: Investigation of `45886851803` showed scan diagnostics working (2 accepted 5 Hz scan messages, sensor-data QoS) and a 0.05 m map grid, but Start immediately selected from the current map receipt and terminated with no safe viewpoint at the existing 0.467 m clearance. Added TDD coverage: both new lifecycle tests failed before the change. The Gateway waits up to the existing 3-second map freshness timeout for one new `/map` reception after Start before selecting, exposes `waitingForMap`, and reports the wait in the Dashboard. The reception counter accepts a new valid map even when its contents do not change. Full local Gateway tests pass (210 passed, 2 environment-dependent timestamp/API tests deselected); Dashboard lint, typecheck, 209 tests and production build pass (existing large RobotModel bundle warning remains). Commit `184a707` is published; its ROS CI passed 10 packages / 742 tests (738 passed, 0 failures/errors, 4 cppcheck skips), and Dashboard/firmware CI passed (351 firmware tests, three S3 builds, OpenBot test/build, Dashboard 209 tests). Full Gazebo run `45889676750` is running.
- 2026-11-26: Review of the lifecycle requirement found retries after failed/canceled goals and Resume could select from the same map receipt. New regressions failed before the fixes; Gateway now also waits for one fresh map reception after each retryable failed/canceled goal and after Resume, while exhausted attempts and explicit Pause/Stop remain terminal. The 11 lifecycle tests and full Gateway package suite pass (210 passed, 2 environment-dependent timestamp/API tests deselected). Commit `ce7f53c` published this follow-up; its ROS CI `45891125356` passed 10 packages / 742 tests (738 passed, 0 failures/errors, 4 cppcheck skips). Full Gazebo run `45889676750` remains active at `184a707`, with the `ce7f53c` simulation workflow waiting behind it.
- 2026-11-26: Targeted Gazebo workflow `45883459690` at `a0c6809` passed Gazebo and ROS setup, the 10-package build, and the full ROS regression (739 tests, 735 passed, 0 failures/errors, 4 cppcheck performance skips), then failed Frontier before its first goal: `blocked: no reachable safe frontier viewpoint remains`. At the last fresh gateway pose, the 1 m occupancy window had 984 free / 3,777 unknown / 0 occupied cells and the base cell had 0.039 m clearance. The new scan diagnostic received no samples; the runner warned that its RELIABLE `/scan` subscription was incompatible with the Gazebo BEST_EFFORT publisher. Added a regression that failed before and passed after switching the diagnostic subscription to `qos_profile_sensor_data`. Local frontier acceptance tests pass 11/11; the next targeted simulation must provide scan evidence before changing selector behavior. No goal accuracy, map expansion, collision, or Stop result was produced. No hardware motion.

- 2026-11-26: Run `45881644946` at `a62cb8f` passed Gazebo setup, the 10-package ROS build and 738-case regression (734 passed, 0 failures/errors, 4 cppcheck performance skips), but still failed Frontier before goal dispatch. The exact 1 m map window contained 988 known-free, 3,773 unknown and 0 occupied cells; the base is free but only 0.039 m from unknown. Replaying the cropped grid through the unchanged selector returns `blocked` at the configured 0.467 m clearance and at the 0.317 m circumscribed footprint radius; it produces a candidate only at 0.2 m, below the footprint radius, so the threshold must remain. Added local diagnostic coverage for per-sector scan finite/NaN/inf counts and scan metadata to the acceptance failure report. Its pure helper checks and the frontier-world geometry checks pass locally; the end-to-end runner has not yet validated this diagnostics-only change. No physical motion.

- 2026-11-26: Targeted run `45880696168` at `a597a10` passed setup, Gazebo dependency installation, the 10-package ROS build and regression (738 tests, 734 passed, 0 failures/errors, 4 cppcheck performance skips), then failed before the first exploration goal. After adding starter-room walls within the simulated LiDAR 6 m range, the current pose cell was known-free (`0`) but conservatively only 0.039 m from unknown/blocked space, so the selector correctly returned `unsafe_start` under its then-unknown-only seed. A TDD case reproduced that exact boundary condition; the local fix permits the self-filter seed for either a known-free or unknown pose cell, while rejecting occupied overlap and keeping all escape cells known-free with physical clearance. Focused local gateway tests pass 40, with 2 ROS timestamp/API tests deselected due absent dependencies; the exact Gazebo map still needs remote verification. No physical motion.

- 2026-11-26: Run `45878792792` at `a37b07e` passed the 10-package ROS build and regression (738 tests, 734 passed, 0 failures/errors, 4 cppcheck performance skips), then failed Frontier before its first goal. The new 1 m occupancy diagnostic recorded 349 known-free cells, 4,412 unknown cells and no occupied cells around start. The SDF models a 6 m LDS02RR scan range while the outer walls are 8 m away and the doorway opens toward walls beyond range; Gazebo/SLAM therefore leave most initial rays unknown. The selector still requires known-space clearance and correctly did not move through it. Added a 10 x 6 m starter enclosure with walls inside the existing 6 m scan range and a regression that reads the configured URDF scan range and checks those walls are visible from the spawn pose. The geometry regression passes locally and does not relax the selector or collision criteria. Full acceptance rerun is pending; no physical motion.

- 2026-11-26: Targeted run `45877512753` at `e759649` passed runner setup, Gazebo installation, dependency resolution, the 10-package build and ROS regression (738 tests, 734 passed, 0 failures/errors, 4 cppcheck 2.13.0 performance skips). Frontier again accepted Auto Mapping but selected no viewpoint: `blocked: no reachable safe frontier viewpoint remains`; the pose was in unknown cell `[176,82]` and its 5×5 neighborhood was all unknown. No goal accuracy, map expansion, collision or Stop metric was produced. The bounded escape implementation did not fix the observed case. The current diagnostic patch records the surrounding 1 m occupancy window, with a unit expectation added; local pytest cannot import the acceptance test because the container lacks `rclpy`, while Python compilation and `git diff --check` pass. No physical motion.

- 2026-11-26: Targeted workflow `45876672359` checked out published `b432073`, passed Gazebo setup/dependency installation and the 10-package ROS build, then stopped before simulation because `test_gateway_exploration_parameters_use_selected_profile_and_installed_tree` expected 0.494398 m clearance but production returned 0.466938 m. The test had used the LiDAR mask dimensions (physical footprint plus its 0.02 m filter padding) to derive Nav2 clearance, while production clearance correctly uses the unpadded footprint plus Nav2 padding and goal tolerance. Corrected the test to calculate clearance from physical robot profile dimensions and separately assert padded filter dimensions. ROS summary was 738 tests, 0 errors, 1 failure, 4 cppcheck performance skips; no Gazebo scenario ran. Rerun pending; no physical motion.

- 2026-11-26: Full Gazebo Harmonic run `45871020879` at `c6577c4` passed ROS regression (737 tests, 733 passed, 0 failures/errors, 4 cppcheck skips) and four acceptance groups. Online mapping/localization goal errors were 0.021/0.010 m; dynamic obstacle error 0.144 m and nearest approach 1.286 m; Warehouse phases goal errors 0.196/0.199/0.168 m, cart clearances 0.129/0.146/0.099 m and 2,918/2,579/1,789 paired samples; Mecanum Slalom/Corner/Docking errors 0.134/0.032/0.017/0.031 m. Each accepted group recorded zero collisions. Frontier selected no goal and ended `blocked: no reachable safe frontier viewpoint remains`; its 5×5 start window was unknown from LiDAR self-return filtering, and no Frontier goal accuracy, expansion, collision or Stop metric was produced. The new local selector iteration keeps the profile-derived self-filter seed, then permits a limited escape only through known-free cells with occupied clearance at least the circumscribed robot radius. The occupancy grid, candidate checks, NavFn unknown policy and command authority are unchanged. Local focused pytest now passes 39 tests (2 timestamp/API-dependent tests deselected because ROS message packages are missing in this container), and compile/diff checks pass. Remote validation is pending; no physical motion.

- 2026-11-26: Remote run `45866821520` passed the ROS build and regression (731 cases, 727 passed, 4 cppcheck 2.13.0 performance skips) but Frontier acceptance was blocked before goal dispatch. The recorded Gateway pose was `(-0, 0)` in the SLAM map frame and Gazebo ground truth was `(-0, -1)` in world coordinates, as expected from SLAM's initial map origin. At each pose, the full 5×5 map neighborhood was unknown and conservative clearance was `-0.021 m`; this points to the LiDAR self-return mask under the chassis, not an origin/frame mismatch. Implemented a bounded current-footprint start seed, profile-derived dimensions, map/robot-yaw transforms, occupied-neighbor rejection, a temporary reachability-only grid, and regressions for outside-footprint unknown blocking and map-edge wrap. The live occupancy message is not changed; candidate tests use the original map. Focused local pytest reports 38 passed; two map timestamp tests and two launch parameter tests cannot import `nav_msgs`/`launch` in this container. `py_compile` and `git diff --check` pass. The docs record the limited exception and remaining risk; Frontier simulation rerun is pending. No physical motion.

- 2026-11-26: Published commits `1643757`, `9ff0410`, and `690c754` after `e344d81`; local branch and origin were synchronized at `690c754` (0 ahead / 0 behind). ROS CI `45854959636` passed all 10 package builds and 725 tests (721 passed, 0 failed/errors, 4 skipped cppcheck checks only). Dashboard/firmware CI `45854959622` passed 207 Dashboard tests/build, firmware native 351/351, all three ESP32 target builds and existing OpenBot tests/build. Gazebo run `45854959634` passed 4/5 acceptance groups; Frontier stayed blocked by stale LiDAR as detailed below. No hardware motion.

- 2026-11-26: The diagnostic-only commit `7592a95` was pushed and a workflow-dispatch run `45860712895` executed the full ROS regression before Frontier. ROS build/regression passed (725 tests, 0 failures/errors, 4 cppcheck skips); Frontier again stopped before a goal, now reporting the exact rejection `invalid scan_time 0.0`. Gazebo Harmonic bridge output leaves this field zero. Implemented a simulation-only correction in `vehicle_lidar` footprint filter: derive `scan_time` from consecutive LaserScan header stamps, withholding the first sample, and enabled it only from `vehicle_simulation`; the real LiDAR launch default stays disabled. Local `vehicle_lidar` tests passed 205/205 and `vehicle_simulation` lint checks passed 5/5. Targeted Frontier simulation rerun is pending. No hardware motion.
- 2026-11-26: Gazebo Harmonic run `45854959634` at `690c754` passed all runner setup, dependencies, 10-package ROS build and 725-test ROS regression (721 passed, 4 cppcheck performance skips). Acceptance passed online mapping (0.013 m, 0 collisions), saved-map localization (0.007 m, 0 collisions), dynamic obstacle (0.144 m error, 1.053 m closest approach, 0 collisions), Warehouse phases 0/120/240 (0.195/0.192/0.183 m error; 0.202/0.125/0.113 m cart clearance; 0 collisions), and Mecanum Slalom/Corner/Docking (0.149/0.032/0.019/0.036 m error; 0 collisions). Frontier failed before a goal: Nav2 lifecycle servers all activated, but gateway readiness reported `LiDAR scan is stale`. Artifact `/tmp/agv-gazebo-45854959634.zip` is retained outside the repository; launch and acceptance logs show no goal or map-growth test occurred. Dashboard/firmware CI `45854959622` passed; no hardware motion.
- 2026-11-26: Full Gazebo Harmonic run `45847685509` at code commit `e344d81` completed in 31m44s. Four suite groups passed: mapping goal error 0.085 m, saved-map localization 0.006 m, both 0 collision samples; dynamic-obstacle error 0.148 m, closest approach 0.769 m, 0 collision samples; Warehouse all three phases passed at errors 0.196/0.152/0.183 m and minimum cart clearances 0.110/0.115/0.072 m; Slalom/Corner/Docking passed at 0.146/0.039/0.026/0.039 m final errors with 0 collision samples. Frontier failed before any goal: after configuring `docking_server`, `lifecycle_manager_navigation` timed out after its 2 s `get_state` wait (`async_send_request failed`) and aborted all Nav2 bringup. The gateway reported that Nav2 servers were not all active. No Frontier goal, map expansion, Stop/Pause or map save was tested. The acceptance artifact confirms no collision-count or clearance failure in the four passing suite groups. Follow-up adds named inactive-server diagnostics and sets `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` for the single-container simulation graph; acceptance thresholds are unchanged. TDD observed the new lifecycle diagnostic regression fail before implementation and pass after. In this workspace, the focused diagnostic test passed and 22 exploration ownership tests passed; broader local package testing is limited by missing ROS Python `launch`, `nav_msgs`, and `rclpy` imports (179 passed, 4 failed, 16 skipped in the attempted package run). Remote ROS/Gazebo regression will verify the commit; no hardware motion.
- 2026-11-26: Dashboard/firmware CI `45847685631` at `e344d81` passed: Dashboard lint/typecheck, 29 files / 207 tests / production build; firmware native 351/351 and production, diagnostic and wheel-test target builds; existing OpenBot tests/build. The previous local ESP32 build limitation was storage only; the remote board builds succeeded. Physical firmware behavior remains unvalidated.
- 2026-11-26: Remote ROS 2 Jazzy CI `45847685632` at `e344d81` passed the 10-package build and 724 test cases (720 passed, 0 failed/errors, 4 skipped). Downloaded xUnit results verify the skips are four cppcheck checks for `visibility_cost.hpp`, `visibility_critic.hpp`, `visibility_critic.cpp`, and `test_visibility_cost.cpp`; their recorded reason is cppcheck 2.13.0 performance issues. No functional ROS test was skipped. Branch and origin were synchronized at `e344d81`; no hardware motion.
- 2026-11-26: Gazebo run `45837477037` at `1eb866d` passed runner setup, the 10-package ROS build, and 723 ROS tests (719 passed, 0 failed/errors, 4 cppcheck 2.13.0 performance skips). The runner aggregation executed all suites: headless mapping/localization passed with 0.120/0.024 m goal error and 0 collision samples; dynamic obstacle passed with 0.071 m error, 1.209 m closest approach, and 0 collisions; Slalom/Corner/Docking passed at 0.142/0.018/0.032 m final error with 0 collision samples. Warehouse gate confirmed and cleared cart passage in all phases (33.76/20.98/12.88 simulated seconds), then delivery timed out in all phases. Exact offline axis-aligned scoring using the acceptance constants (vehicle half-length 0.273 m, half-width 0.161 m, 0.02 m safety margin, cart half-size 0.24 m) found minimum clearances -0.183/-0.280/-0.307 m and 922/2738/2499 envelope-overlap samples. These are conservative envelope overlaps, not confirmed Gazebo contacts; warehouse does not pass. Frontier timed out waiting for readiness before any exploration goal. The acceptance command and ROS/Gazebo launch shared `frontier-exploration.log`, which truncated/corrupted the launch diagnostics. Dashboard/firmware CI `45837476783` passed. No hardware motion.
- 2026-11-26: Follow-up adds distinct Frontier launch/acceptance log files and publishes `readinessReason` through the gateway and Dashboard; acceptance timeout includes that reason. TDD observed expected RED failures before implementation. Gateway package build and tests passed (198/198); Frontier metric/harness tests passed (6/6); Dashboard lint, typecheck, 207 tests, and production build passed. Local production build retains the existing large RobotModel chunk warning. Focused Gazebo Frontier rerun is pending; no hardware motion.
- 2026-11-26: Warehouse review found the acceptance launch overrode the Mecanum Nav2 Omni model with `DiffDrive` (the launch command selects motion model, despite MPPI configuration supporting lateral movement). Added a regression that fails when the acceptance script is not Omni; it was observed RED before changing the script and GREEN after. Warehouse gate helper tests passed 13/13 and the Nav2 motion-model profile tests passed 2/2. Collision, clearance and goal-error criteria were not changed. Gazebo rerun is pending.
- 2026-11-26: Gazebo run `45835168365` at `c622341` completed with failure before the requested warehouse changes were exercised. Gazebo/dependency setup and the full ROS regression passed (723 cases: 719 passed, 0 failures/errors, 4 cppcheck performance skips); drivetrain and mux acceptance passed. Online mapping formed a 106x104 live map and complete TF chain, then Nav2 returned status 6. The launch log reports `Timed out while waiting for action server to acknowledge goal request for follow_path` after about 1.15 s, then aborted the goal. Saved-map localization still passed with 0.030 m error and 0 collision samples. The workflow stopped before dynamic obstacle, warehouse, Corner/Slalom/Docking or Frontier; the latest gate/route fix remains unvalidated. Dashboard/firmware CI `45835168370` passed: lint/typecheck, 205 Dashboard tests/build, ESP32 native tests plus the production/diagnostic/wheel-test board builds, and OpenBot tests/build. The runner now records this partial result. Added a bounded per-suite runner wrapper so all independent acceptance suites will run even after one fails, while the overall job remains failed if any suite fails. Workflow YAML and extracted Bash syntax parse; a controlled failure-then-pass check confirmed later suites still execute and the failure is retained. A new remote run is pending; no physical robot operation.

- 2026-11-26: Gazebo run `45829058899` at `01796dd` passed the 10-package build and ROS suite (723 cases: 719 passed, 0 failed/errors, 4 skipped cppcheck static checks; each skip says cppcheck 2.13.0 has performance issues). Six drivetrain/mux checks passed. Mapping reached its goal with 0.084 m error and 0 collision samples; saved-map localization reached its goal with 0.006 m error and 0 collisions; dynamic-obstacle navigation reached its goal with 0.035 m error, 1.211 m closest approach, and 0 collisions. Warehouse phase 0 timed out without a confirmed passage (max 32 correlated returns). Phases 120 and 240 cleared the gate after 53.98 and 73.50 simulated seconds, then timed out on delivery. Offline conservative envelope scoring of saved trajectories found +0.025 m minimum clearance for phase 120 and -0.103 m for phase 240 (140 overlapping samples), so neither is accepted. Corner, Slalom, Docking, and Frontier did not run. Commit `c622341` addresses two observed test-harness issues: unknown scans no longer erase a confirmed cart entry, but still cannot count as clear; the delivery route now reaches a northern waypoint before the final goal to avoid the cart's swept orbit. Robot motion resets the gate. The 12 local helper tests, Python compilation, warehouse shell syntax, and `git diff --check` pass. Dashboard/firmware CI `45835168370` passed Dashboard lint/typecheck, 205 dashboard tests and build, ESP32 native tests and three firmware targets, and OpenBot native tests/build. Gazebo rerun `45835168365` has passed setup, dependencies and ROS regression; its acceptance scenarios are still running. No hardware motion.

- 2026-11-26: Gazebo run `45824207287` at code `c344fbc` passed the 10-package build, 723-case ROS suite (719 passed, no failures/errors, 4 cppcheck skips), six Mecanum movement checks, mapping (0.138 m final error, 0 collisions), saved-map localization (0.015 m, 0 collisions), and dynamic obstacle (0.141 m goal error, 0.821 m closest approach, 0 collisions). Map-frame cart correlation worked: warehouse phases 120/240 passed with 0.043/0.053 m errors and 0.246/0.232 m clearances. Phase 0 timed out at delivery; logs show one PolygonStop and two Nav2 progress-checker failures, and the shared trajectory scorer computes -0.200 m conservative envelope clearance over 317 samples. The gate was releasing after cart entry, before it had cleared the lane. Updated it to require a fresh clear baseline, two cart-present scans, then two cart-clear scans; cart-occluded/weak-echo scans while the cart center is inside the gate are unknown and reset the latch. Regression was red before the implementation, then warehouse helper tests passed 10/10, Python compile and `git diff --check` passed. Mecanum challenge and Frontier were not reached. Corrected simulation rerun pending; no hardware motion.

- 2026-11-26: Gazebo run `45819111087` passed runner setup, 10-package ROS build and all 723 ROS test cases (719 passed, 0 failed/errors, 4 cppcheck skips), plus drivetrain/mux checks, six Mecanum motion checks, online mapping (goal error 0.138 m, 0 collision samples), saved-map localization (goal error 0.015 m, 0 collision samples), and dynamic-obstacle navigation (goal error 0.036 m, 0 collision samples, 0.721 m closest approach). Warehouse phases 0/120/240 all failed after waiting because the cart/LiDAR correlation reported zero hits. The trajectory artifact shows cart samples inside the configured gate bounds (355, 472, and 474 samples respectively); review traced the false negative to comparing a scan transformed into the robot-local `odom` frame with cart ground truth in map/world coordinates. Mecanum challenge worlds and Frontier did not run because this failure stopped the workflow. The validator now transforms scans into the shared map frame; the regression pins this frame and covers the one-metre local-odom offset. Local warehouse helper tests passed 9/9, Python compilation and `git diff --check` passed. The corrected remote simulation rerun is pending; hardware remains untouched.

- 2026-11-26: Audited the requested branch and baseline; cloned cleanly at the specified commit. Read repository guidance, README/architecture, firmware/hardware docs, existing plans and the autonomous mapping design.
- 2026-11-26: Set up `agv-jazzy-dev` with ROS 2 Jazzy dependencies and mounted checkout. Added the calibration worksheet/calculator (`5afbd20`) and stabilized a flaky ROS telemetry sampling test (`1b8a9ca`).
- 2026-11-26: Added real saved-map AMCL launch path, operator initial-pose wait and TF/localizer startup gate. Added dynamic real-robot Nav2 action readiness checks and cancellation/zero behavior in the existing proxy. Added Dashboard LiDAR freshness gates for Manual and Auto.
- 2026-11-26: Latest verification: full ROS build 10/10 packages; full ROS suite 639 passed, 0 failed, 4 skipped. No hardware operation or Gazebo acceptance was performed.
- 2026-11-26: Gateway exploration lifecycle added with action ownership, stamped map reception counting, ten-server Nav2 lifecycle monitoring, stale-input invalidation and cancellation retry. Gateway package suite: 163 passed; exploration/protocol subset: 45 passed. Gazebo and hardware acceptance remain unrun.
- 2026-11-26: Added Dashboard Start/Pause/Resume/Stop mapping controls, state parsing, map goal suppression, simulation Save Map availability and reachable frontier cluster count. Full ROS workspace rebuilt (10/10 packages) and tested (689 passed, 0 failed, 4 skipped); Dashboard lint, typecheck, 197 tests and production build passed. Gazebo executables are absent from the cloud container, so simulation acceptance is blocked and no physical motion was attempted.
- 2026-11-26: Added `.github/workflows/ros2-jazzy.yml` with change-path filters, two-worker/30-minute limits and seven-day logs/results. GitHub Actions billing endpoint returned 404, so quota totals were unavailable; the workflow avoids persistent cache usage and does not include Gazebo acceptance. Workflow YAML parses locally; no remote workflow run has occurred.
- 2026-11-26: Added `explore_auto_save_on_complete` (default off) to the gateway and robot mapping launch. Natural completion saves the occupancy map and pose graph, reports saved/failed status, and explicit Stop/cancel never auto-saves. Added launch, gateway and Dashboard tests; gateway 172 and bringup launch suite passed, with cumulative full workspace results now 693 passed, 0 failed, 4 skipped. Dashboard lint/typecheck and 199 tests passed; production build is pending after this addition.
- 2026-11-26: Added opt-in real-robot Return Home after natural Auto Mapping completion. Gateway rechecks live readiness, armed/Auto-locked drive, fresh Home, Home footprint clearance, a successful Nav2 ComputePathToPose result, and every path segment against the latest known-free occupancy map before asking the existing supervisor. During path computation it cancels on timeout, stale readiness, changed map/Home, Stop or Manual; accepted path goals are canceled even when their submission response arrives late. Regression caught and fixed telemetry arriving while the gateway's own Return Home service request is pending. Gateway suite passed 181 tests; full ROS build/test passed 10 packages and 703 tests (0 failures, 4 skipped). Dashboard lint/typecheck, 201 tests and production build passed. Gazebo and real-robot acceptance remain unrun.
- 2026-11-26: Added guarded saved-map listing/loading, operator initial-pose/covariance entry, post-load Home invalidation/revalidation, and Dashboard Map Manager. A successful MapServer response must be followed by a matching fresh `/map` receipt before the map is treated as loaded; the old Home remains invalid even if confirmation times out. Initial pose must lie in known free space with configured footprint clearance, and Home requires a fresh post-pose localization transform. Saved-map operations require Manual, a fresh linked disarmed drive, and settled navigation. Mapping/Localization mode switching remains stop/relaunch only. Added user hardware validation and Android handoff guides; removed prefilled 10-second durations from the wheel sweep worksheet. Dashboard lint/typecheck, 205 tests and production build passed; full ROS suite passed 719 tests (0 failures, 4 skipped). Gazebo, remote CI and hardware acceptance remain unrun.
- 2026-11-26: Added the dedicated Gazebo Harmonic runner workflow, a bounded multi-room Frontier world, integrated simulation/gateway launch, and end-to-end gateway-based Auto Mapping acceptance. The harness records real goals, map expansion, final pose error, collision samples, Stop settling/reference and saved map files; tests Pause/Resume/Stop without a manual goal. Local verification passed: ROS build 10/10, ROS test report 723 total (719 passed, 4 skipped), Frontier acceptance unit tests 4/4 and Flake8. The current ROS container lacks Gazebo and has about 1.0 GB free, so no local Gazebo result is claimed. GitHub Actions quota is not exposed to the connected integration; one bounded workflow run is needed for actual simulation evidence. No robot motion was attempted.
- 2026-11-26: Git verification confirmed the three recent pre-existing commits `9a13145`, `399b3d2`, and `3c885cf`; remote `feat/dashboard-glass-redesign` had been at audit baseline `3e1b179`. The branch was 14 commits ahead and 0 behind before a normal push, which published `19cd163` without force. At that commit Dashboard/firmware CI passed; ROS CI and Gazebo setup failed before tests for the reasons above. `26a5aa0` contains the CI fixes and was published in `127ced9` by a normal push; ROS CI is now green. Gazebo dependency setup needs one more bounded apt metadata refresh before the scenarios can start. The branch is not merged.
- 2026-11-26: Validated the CI bootstrap corrections locally: `rosdep check --skip-keys=ament_python` passed; full ROS workspace rebuild passed (10/10 packages) and full regression reported 723 tests, 719 passed, 0 failures/errors and 4 cppcheck skips. GitHub ROS CI independently passed its 10-package build/test at `127ced9`. Gazebo installed on the runner but one ROS apt package fetch returned 404; the workflow now retries that dependency step once after apt metadata refresh. No simulation acceptance result is recorded yet.
- 2026-11-26: Remote run `45812119645` at `1ef9239` passed Gazebo installation, ROS dependency resolution, and the full ROS build/test step, but exited before launching any simulator scenario because the acceptance step enabled Bash `nounset` before sourcing ROS setup. Corrected the ordering to source the ROS environments first, then restore `nounset`. The workflow YAML parses, the extracted acceptance shell passes `bash -n`, and a focused shell regression reproduces the old unset-variable failure and passes with the corrected ordering. The run artifact download returned HTTP 403; no scenario output exists because the runner never reached an acceptance script. The next remote run is still the source of truth for simulation results.
- 2026-11-26: Gazebo run `45813658320` at `86a9a1c` passed Gazebo install, ROS dependency resolution, the 10-package build and 723-case ROS suite (719 passed, 0 failed/errors, 4 cppcheck skips). Headless navigation passed at 0.061 m and 0.022 m final error with zero ground-truth collision samples; Mecanum forward/strafe/yaw/combined motion checks passed. Dynamic-obstacle navigation passed at 0.145 m error with 0.832 m closest approach and zero collision samples. Warehouse phase 0 reported 0.056 m delivery error, 0.363 m cart clearance, and 1,778 paired samples, but its “cart detected” gate was a false positive: at scan time 26.60 s the cart pose was (3.884, -1.398) m, outside the gate region, while the detector counted 3 scan returns. Phase 120 failed to detect a passage even though the recorded trajectory placed the cart in the gate region; phase 240 staging timed out after 65 s at (2.465, -0.811) m, 0.435 m from the goal, while still moving. These warehouse results are not accepted; the shell stopped before Mecanum challenge and Frontier. Current changes correlate LiDAR endpoints with fresh cart odometry, add unit coverage (7/7 passed locally), record correlated-return diagnostics, and extend only finite wall-time bounds using the measured 31.4 s simulated orbit (~127 s wall) and still-progressing staging trajectory. Collision, clearance, goal-error and two-clear/two-occupied criteria are unchanged. The local environment has no pytest or flake8 module; Python compile and unittest passed, and the next remote workflow will run the added warehouse regression before attempting scenarios again. Hardware tests remain pending and no physical robot motion was attempted.

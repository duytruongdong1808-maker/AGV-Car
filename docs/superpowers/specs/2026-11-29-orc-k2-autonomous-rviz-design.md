# ORC K2 Autonomous AGV, Digital Twin & RViz Control Center — Design

**Date:** 2026-11-29
**Status:** Approved requirements; implementation in progress
**Repository:** duytruongdong1808-maker/mecanum-autonomous-robot
**Audited baseline:** feat/dashboard-glass-redesign at df3d8da2ba1a15c229c1572c56d9919dcca9d44c

This specification consolidates the owner’s Phase 1 master plan with the
current branch implementation and evidence. It supersedes earlier Phase 1
scope where those documents require Dashboard-only operation, manual map
seeding, optional-only natural-completion saving, or a software-complete claim
before physical acceptance. The 2026-11-29 execution strategy update moves full
Gazebo GUI/RViz simulation execution to the owner’s local Ubuntu 24.04 / ROS 2
Jazzy environment; it does not change functional requirements. Existing
firmware, ROS, Dashboard, simulation, hardware-checklist, and Android work
remains in place unless a verified defect requires a focused change.

## Execution strategy

- Codex Cloud owns architecture, implementation, debugging, available builds,
  unit/static/integration checks, code review, and deployment preparation.
- Full Gazebo GUI and RViz scenario execution is owner-run locally. Cloud
  development must continue when a GUI/GPU/EGL limitation or unrelated package
  installation restriction prevents those runs. Report each blocked test and
  the environment reason; never label an unexecuted test as passed.
- Run every build, unit test, static check, and integration check supported by
  the Cloud environment at the current candidate revision. Run headless
  simulation only when its required dependencies are already available and the
  check is useful; do not spend implementation time repairing Cloud graphics
  infrastructure.
- Deliver focused, reviewable commits on the Phase 1 branch. Do not force-push
  or merge into `main` or `android-integration`. At each local-validation
  milestone, give the exact commit SHA, changed files, dependencies, verified
  pull/build/launch commands, scenario steps, expected results, acceptance
  criteria, log/rosbag commands, Cloud results, local-only checks, and known
  blockers.
- The owner returns the tested commit and logs, screenshots, bags, and observed
  behavior. Diagnose from that evidence, add a failing regression where
  practical, make the smallest correction, review it, and provide a new
  candidate for local retest.
- Keep these progress labels separate: NOT STARTED, IN PROGRESS, IMPLEMENTED,
  CLOUD TESTED, READY FOR LOCAL SIMULATION, LOCAL SIMULATION VERIFIED,
  HARDWARE VERIFIED, and BLOCKED. Code presence, Cloud evidence, local
  simulation, and physical acceptance are distinct states.

## 1. Intent

Deliver a high-fidelity Gazebo Harmonic Digital Twin and a primary RViz2
operator control center for the ORC K2 Mecanum AGV. The same ROS command,
operator-ownership, map, and mission backend must serve RViz and the existing
Dashboard. The owner should be able to map, explore, localize, navigate, switch
modes, save maps, and return home without opening the Dashboard.

The software and simulation stage is complete only when the end-to-end
workflows pass on one candidate revision. Physical acceptance remains a
separate owner-supervised gate because the robot has no independent hardware
emergency stop.

## 2. Audited baseline

### Repository and branch activity

- GitHub reports feat/dashboard-glass-redesign at df3d8da, matching the
  supplied last-reviewed commit.
- The task checkout initially had only main at d8ab4eb checked out. The
  feature and Android refs were fetched and inspected without changing that
  branch. This design is based on an isolated checkout of df3d8da.
- android-integration is at 5a70812. PR #4 merged Android/OpenBot work into
  that branch. PR #3 is closed without merge. There are no open PRs at audit
  time. Do not merge Phase 1 into main or android-integration.
- Existing project guidance is in AGENTS.md. Existing Superpowers material is
  in docs/superpowers/plans/ and docs/superpowers/specs/. The current software
  completion plan is
  docs/superpowers/plans/2026-11-26-agv-software-completion.md; its status
  snapshot predates df3d8da and needs a refreshed progress section.

### Latest CI evidence

| Check | Source revision | Result | Meaning |
| --- | --- | --- | --- |
| ROS 2 Jazzy CI, run 45973997659 | df3d8da | PASS; 10 packages, 747 tests, 0 errors/failures, 4 documented cppcheck skips | Build and ROS regression evidence only |
| Gazebo Harmonic, run 45973997742 | df3d8da | FAIL; focused Corner and Frontier groups both fail | Current simulation blockers; artifact 15187519080 retained |
| Dashboard and firmware CI, run 45959308268 | 678a493 | PASS | Latest available result is older than df3d8da; not a same-revision gate |

The df3d8da Corner run passed its first goal at 0.031 m error with zero
recorded collision samples. Its metric map-extent check passed at 108 by 86
cells with 0.05 m resolution. The second goal was rejected by Nav2; the
acceptance log records no rejection reason. The old 117-cell height check is
not the current symptom: the validator now checks metres.

The df3d8da Frontier run passed the readiness gate and launched Nav2, but
timed out after 180 seconds waiting for /navigate_to_pose. The captured launch
log shows lifecycle service response timeouts while configuring Nav2. No
frontier goal, result, or robot motion was recorded. The lifecycle symptoms
are confirmed; their underlying cause is unknown.

The default branch-push Gazebo workflow ran only focused Corner and Frontier
groups at df3d8da. Full headless, dynamic-obstacle, warehouse, Mecanum Slalom,
Mecanum Docking, Frontier, firmware, and Dashboard checks have not all passed
at the same current source revision. Prior green results remain historical.
No tests, builds, simulation, or physical motion were run during this
read-only audit; the CI logs and artifact were inspected.

### Progress after the audited baseline

- The isolated development branch is `codex/phase1-rviz-autonomy-plan`, based
  on df3d8da and pushed for review. Documentation/execution update is commit
  `e2a54cc`.
- Commit `3e28af2d8707ee9da781f8f30ec71fafe807bee5` fixes the real
  `robot_mapping.launch.py` lookup for `navigation.rviz` and adds a regression
  for both installed RViz profiles. ROS 2 Jazzy CI run `46272678646` passed:
  10 packages, 749 tests, 0 errors/failures, 4 cppcheck skips. This is build
  and ROS regression evidence; no Gazebo scenario ran on this candidate.
- Commit `1ffe85e` adds two-encoder-plus-gyro-Z simulated odometry and a
  separate `/imu/data` output. Four-wheel controller odometry is diagnostic
  only. Built-in sensor tests pass 7/7; no measured calibration values were
  added.
- Commit `474b708` adds the shared ROS lease/command/state API. Commit
  `7f527ea` adds the RViz panel, both profile integrations, and Dashboard
  claim/release/read-only controls. Dashboard CI run `46278343961` passed,
  including Dashboard, ESP32, and OpenBot jobs. ROS Jazzy run `46278343887`
  found a const-qualified Qt focus pointer at the plugin build. Commit
  `2ee2bc7` fixed that compile error. Rerun `46278912442` built the workspace
  and ran tests but reported two outdated test-double errors and three new
  simulation-package copyright/style failures; `6397898` fixes those findings
  and Jazzy rerun `46279683278` passed: 12 packages built, 790 test results,
  0 errors, 0 failures, and 4 skipped. Dashboard checks pass locally: lint,
  typecheck, 213 tests, and production build. Four RViz profile tests pass
  under `unittest`; a direct aiohttp
  harness verified Dashboard state delivery while the map is invalid.
- This Cloud workspace has no `/opt/ros/jazzy`, `colcon`, or pytest. The
  plugin build and package pytest suite therefore depend on GitHub ROS CI;
  full Gazebo GUI/RViz scenarios remain owner-run on Ubuntu 24.04 / Jazzy.
- `fe9a6bd` adds a versioned UUID and SHA-256 sidecar for successfully saved
  map YAML, image, `.posegraph`, and `.data`; validation rejects malformed
  YAML, missing/outside files, and changed contents. Legacy occupancy maps
  remain loadable for Localization. Commit `6c6c7b6` fixes the save test
  fixture for the background metadata worker. Jazzy CI run `46282365569`
  passed: 12 packages, 797 tests, 0 errors, 0 failures, and 4 skipped; the
  focused metadata suite passes 7/7 locally. Runtime mode transition and
  actual SLAM graph deserialization remain unimplemented.

### Owner-confirmed physical and simulation status

- Physical Manual Control, Wi-Fi communication, LiDAR, and map generation by
  SLAM have been reported working. The previously reported straight-line drift
  is no longer observed.
- A destination has been reached in simulation. This does not make the latest
  Corner or Frontier acceptance pass.
- Physical Auto Navigation, physical Auto Mapping, measured calibration, and
  complete hardware safety acceptance remain unverified.

## 3. Goals, non-goals, and failure conditions

### Goals

- Make RViz the primary operator interface while retaining the existing
  Dashboard as a functional alternative.
- Keep ESP32 motor authority, authenticated UDP drive, command lease/watchdog,
  STOP, Arm/Disarm, PS4 takeover, proximity protection, and the guarded real
  robot Nav2 action proxy.
- Give RViz and Dashboard one logical operator owner and one mission/map
  authority.
- Keep simulation and physical profiles separate where measured parameters
  differ.
- Implement supervised manual mapping, autonomous exploration, saved-map
  localization, navigation, obstacle waiting and same-mission resume, map
  persistence, natural-completion auto-save, and Return Home.
- Validate the Digital Twin against only the signals that the physical robot
  can observe: two encoder channels and the IMU, without feeding ground truth
  into SLAM, localization, or autonomous control.
- Keep physical operation supervised. Do not claim docking or charging.

### Non-goals

- Android implementation or merging Phase 1 into android-integration.
- Dashboard redesign.
- A direct RViz-to-motor command path, second Nav2 stack, second motion owner,
  new localization stack, or speculative firmware retuning.
- Physical robot tests from the Cloud environment.

### Failure conditions

The work fails acceptance if it resumes after STOP, pause, disarm, reconnect,
operator/session loss, stale sensor data, localization loss, or a hardware
fault; if it routes around a newly detected blocking obstacle; if it treats
unknown or occluded space as free; if it uses unavailable four-encoder
measurements as production odometry; or if it calls simulation evidence
hardware acceptance.

## 4. Approved architectural decisions

### RViz and Dashboard use a shared ROS API

The owner selected a small shared ROS owner/command/state API. The existing
vehicle_dashboard_gateway remains the single policy and mission authority.
RViz communicates through the shared ROS API; the existing Dashboard
WebSocket remains an adapter to that same backend. The operator session and
presence model must no longer depend on DashboardWebServer.has_clients.
Use one exclusive owner lease across both clients. The non-owner may observe
state but cannot issue control or mission commands. An explicit handoff stops
motion, cancels the active mission, disarms, releases the old lease, and gives
the new client read-only status until it claims ownership, explicitly arms,
and sends a new command. Loss or replacement of the owner session stops and
invalidates the mission; it never resumes automatically. Exact ROS
service/action/topic types are implementation details to settle after the
current gateway boundaries are mapped.

The alternative was to make RViz another client of the existing gateway
WebSocket. That would reuse more of the existing path, but keeps UI ownership
and operator presence coupled to the Dashboard WebSocket. A direct RViz
publisher or direct motor bridge is excluded because it would create a second
authority.

### Mission manager owns obstacle waiting

The owner selected mission-manager Stop-Wait-Auto-Resume. On a verified
blocking obstacle, the existing immediate collision safeguards stop motion;
the mission manager settles/cancels the active Nav2 action, retains the
logical mission ID and original goal, and waits without issuing detours or
Nav2 recovery motion. After fresh, validated clearance and all readiness
conditions pass, it resubmits the same logical goal. Nav2 may compute a new
path after clearance. The Nav2 action UUID may change on resubmission; the
mission ID and destination remain stable.

The owner also approved conservative interrupted-mission recovery semantics.
Pause cancels/settles the current Nav2 action but preserves the logical mission
and goal; only an explicit Resume may continue it, after all readiness and
clearance checks pass. STOP, Cancel, Disarm, session loss/replacement, Wi-Fi
loss, stale/invalid sensors, localization loss, or a hardware fault invalidates
the mission. After the safety state is cleared, the operator must start a new
mission; Arm or reconnect alone can never reissue an old goal.

The alternative was a custom Nav2 behavior tree that keeps the action active
while waiting. It couples wait-state behavior to Nav2’s tree and lifecycle.
It is not selected. The manager must detect and cancel the active route before
Nav2 recovery or replanning can bypass a newly detected obstacle. The exact
route-block and clearance measurements must be validated, not guessed or
weakened.

## 5. Architecture and authority boundaries

The existing gateway will remain the sole mission, map, operator-session, and
command-admission authority. A persistent mode manager will supervise
mutually exclusive Mapping and Localization/Navigation topologies. A mode
transition stops motion, cancels and settles goals, disarms, releases the
previous owner, activates the target topology, verifies readiness, and stays
stationary until the operator explicitly arms and commands. Only SLAM or AMCL
may own map-to-odom at a time.

Logical operator clients:

- RViz panel — native ROS API client for control, maps, modes, and missions.
- Dashboard — existing UI and WebSocket adapter to the same ROS backend.
- PS4 — existing firmware takeover path; takeover invalidates the current
  auto mission as defined by the safety policy.
- Autonomous mission — may command only while the shared backend owns the
  mission and all admission checks remain valid.

Motion and sensing paths:

- Operator clients -> shared ROS owner/command/state API -> existing gateway
  safety and mission policy -> guarded Nav2 action proxy -> Nav2 -> Collision
  Monitor and existing command mux -> authenticated drive bridge -> ESP32
  final motor authority.
- Physical LiDAR transport -> /scan_raw -> existing footprint/self-return
  filter -> /scan -> SLAM or AMCL and Nav2 costmaps.
- Production-equivalent odometry uses the two available encoders and IMU.
  Simulation ground truth is isolated to acceptance measurements.
- SLAM and AMCL are distinct map-to-odom authorities. The mode manager must
  never leave both active.

No component may bypass readiness, collision protection, session ownership,
drive leases, or the ESP32 safety gates.

## 6. Operator behavior

### RViz Control Center

Provide two configurations: Mapping, and Localization/Navigation. Both default
to map fixed frame and a top-down view. Show the robot model, raw and filtered
scan, map, TF, odometry, footprint, costmaps, global plan, actual local
trajectory when published, goal/home/frontier markers, and AMCL particles
where applicable. Use actual topic names and compatible QoS. Fix the current
real launch lookup for navigation.rviz, which looks in vehicle_bringup even
though the file is installed by vehicle_navigation.

The custom panel shows connection, drive link, Armed/Disarmed, Manual/Auto,
mode, Wi-Fi diagnostics, LiDAR freshness, odometry and IMU health, TF/Nav2
readiness, mission state, and actionable reasons for blocked controls.

Manual keyboard controls are W/S forward/reverse, A/D strafe, Q/E rotate, and
Space STOP. Support diagonal combinations and hold-to-drive semantics. Keep
`map` fixed while the robot model rotates around its own pose. Key
release, panel focus loss, operator lease loss, or stale input stops manual
motion. Ignore movement keys while a text input has focus. Arm is never
automatic after reconnect, mode changes, or faults.

The panel includes Arm, Disarm, STOP, Manual/Auto selection, mission
cancel/pause/resume, LiDAR start/stop/status, map save/load, create/extend
map, initial pose, goal selection, exploration, Set Home, and Return Home.
LiDAR operations reuse the existing backend; stopping LiDAR stops or rejects
navigation under the current safety policy.

### Runtime modes and map persistence

Mapping supports Create New Map, Extend Existing, Manual Mapping, Auto
Mapping, and Save Map. Localization/Navigation supports Load Saved Map, Set
Initial Pose, AMCL localization, Nav2 Goal, and Return Home.

Create New Map starts a clean SLAM session. Extend Existing restores the
serialized SLAM pose graph; an occupancy YAML/image alone is not a pose graph.
Validate map identity, YAML/image metadata, pose graph compatibility, and all
required files before switching. Map changes invalidate stale goals and Home.
Keep occupancy YAML/image, serialized pose graph, metadata, and map identity
together.

Extend Existing takes the starting position and yaw from the RViz
`Set Initial Pose` tool in the selected saved map frame. Both the Mapping
profile and the Nav2-enabled Mapping profile expose the saved map on
`/operator/saved_map` and publish the alignment pose to
`/operator/map_alignment_pose`. The preview map server must not publish TF.
Before restoration, require a stopped, disarmed robot, the selected map UUID,
matching bundle hashes, a free-space pose with footprint clearance, a
compatible saved graph, and the Jazzy
`DeserializePoseGraph.START_AT_GIVEN_POSE` request. Never substitute
`START_AT_FIRST_NODE` after a failure.

Jazzy's `DeserializePoseGraph` request contains `geometry_msgs/Pose2D` and its
response is empty. Service completion therefore does not count as restoration
success. Require fresh graph visualization that matches saved node identity
anchors and node count, a fresh accepted scan, `/slam_toolbox/pose` for that
exact scan stamp and within the configured matcher window of the selected
position/yaw, a fresh `map -> base_footprint` transform, and odometry. New
version-three bundles record up to five spatial graph-node anchors from fresh
graph visualization data. Version-one and version-two bundles remain
previewable, but require a fresh save before extension. A scan-alignment failure
can be retried with a corrected pose after graph identity is confirmed; failure
to confirm the graph or an ambiguous service timeout keeps motion locked until
Mapping is restarted while stopped. On verified restore, record Home at the
aligned pose before Auto Mapping is admitted. Keep previous map files intact
and save the extended map as a new artifact.

The saved-map preview and SLAM Toolbox are the only relevant Mapping topology
nodes here. The preview is a Nav2 map server with no transform broadcaster;
SLAM Toolbox remains the sole `map -> odom` authority.

On transition failure, remain stopped and disarmed, do not leave a partial
topology running, and report the cause. The operator must explicitly re-arm
and command after a successful transition.

### Navigation and obstacle wait

Accept RViz destination position and orientation and route the goal through the
existing Nav2 architecture and real-robot action proxy. Preserve Mecanum
support, current planner/controller, costmaps, Collision Monitor, and firmware
proximity protection.

When a newly observed obstacle blocks the active route:

1. Existing Collision Monitor and ESP32 protection remain the immediate stop
   authority.
2. The mission manager enters WAITING_FOR_OBSTACLE, settles/cancels the
   matching Nav2 goal, preserves mission ID and original destination, and
   issues no alternate frontier, detour, Spin, Backup, or costmap-clear
   recovery.
3. Stay stopped while the obstacle persists or any observation is missing,
   stale, or invalid. An invalid observation never means clear.
4. Enter VERIFYING_CLEARANCE only with fresh sensors and the validated
   clearance measurement plus hysteresis.
5. Recheck armed drive, supervision/owner, LiDAR, odometry, TF/localization,
   Nav2 lifecycle, goal identity, STOP/pause/fault state, then RESUMING and
   resubmit the original logical goal.
6. STOP, pause, cancellation, disarm, Wi-Fi/session loss, stale sensors,
   localization loss, or hardware fault invalidates auto-resume and requires
   the appropriate explicit operator recovery action.

Use distinct observable mission states: IDLE, PLANNING, NAVIGATING,
WAITING_FOR_OBSTACLE, VERIFYING_CLEARANCE, RESUMING, GOAL_REACHED, BLOCKED,
PAUSED, CANCELED, and FAULT. Reuse existing states where their meanings
match. Never globally disable progress checks; suppress only the checks and
recovery actions that would misinterpret this intentional, supervised wait.

### Autonomous Mapping and Return Home

Auto Mapping begins in an initially unknown environment without required
Manual map seeding. Initialize SLAM and sensors, stay stationary for fresh
observations, establish valid pose/TF, record mission Home, then choose a
reachable safe frontier. If no safe initial motion exists, report BLOCKED.
Preserve conservative known-free, reachability, line-of-sight, footprint, and
distinct-goal checks. Do not relax clearance or synthesize free space.

Support Start, Pause, Resume, Stop, Cancel, blocked/failure reasons, map
growth, and Stop-Wait-Auto-Resume during an exploration route. Preserve
mission ownership and goal identity while waiting on an obstacle; do not
switch to another frontier to bypass it.

On natural exploration completion only: stop, validate final map and pose
graph, save all map artifacts, validate Home within the current map identity,
plan a known-free route, execute Return Home through the same obstacle-wait
policy, stop at Home, and report completion. Canceled, paused, blocked, or
failed exploration must not trigger automatic save-and-return. Any failed
save, Home validation, or route plan remains stationary with a clear reason.

## 7. Digital Twin fidelity report

| Area | Current implementation | Gap before fidelity acceptance |
| --- | --- | --- |
| Visual model | Xacro references 15 Fusion STL visuals; mesh README records origins and structural tests check scale/paths/origins | Reconcile visuals with physical overhangs and mounting; visual meshes do not define collision or inertia |
| Wheels/drive | Four Mecanum wheels and passive roller/friction model; nominal wheel radius 0.030 m and centers (+/-0.085, +/-0.120) m. Sim odometry now integrates rear-left/rear-right joint positions with fresh gyro Z | Verify encoder mapping/polarity against firmware and compare simulated odometry to isolated ground truth |
| Chassis/conveyor | Basic chassis and conveyor collision boxes; some support/electronics visuals | Collision geometry omits some support structures and physical overhangs; sim/real conveyor Z differs 0.130/0.154 m |
| Mass/inertia | Simulation-specific inertial properties exist | Values are estimates and not measured; do not copy real sentinel masses into Gazebo |
| LiDAR mounts | Simulation X offset 0.190 m, yaw 0; real profile X offset 0.200 m and estimated yaw -0.14 rad | Reconcile against measured extrinsics; retain estimates until measured |
| LiDAR model | Gazebo scan is 360 rays at 5 Hz, 0.05-6.0 m, 0.01 m noise; raw-to-filtered pipeline emits NaN for masked self-returns | Real driver uses 90 packets per scan and may miss points from UART throughput; sim does not model packet loss. Validate occlusion and scan alignment during motion/rotation |
| IMU/odometry | Firmware odometry uses rear encoders plus gyro Z; simulation publishes `/imu/data` and sensor-derived odometry; ground truth remains separate for acceptance | ROS/Gazebo integration and motion-error acceptance remain pending; bias/noise values are provisional |
| TF/SLAM separation | Ground truth odometry has no TF and is consumed by acceptance validation | Verify one map-to-odom owner across transitions and compare sensor-derived odometry to ground truth without feeding truth to autonomy |

Simulation fidelity acceptance covers forward/reverse, strafe, rotation,
diagonal motion, sensor-derived odometry error, scan alignment, self-return
filtering, physical occlusion, footprint and TF consistency. Current visual
and unit-test coverage does not verify these end-to-end properties.

## 8. Current implementation status

| Workstream | Status at audited baseline | Evidence boundary |
| --- | --- | --- |
| Firmware Manual/safety | Existing authenticated drive, lease/watchdog, STOP/Arm/Disarm, PS4 takeover, proximity guard and calibration tools are implemented; host CI passes at earlier SHA | Physical Manual Control is owner-confirmed; full physical safety, geometry, and calibration acceptance are not |
| LiDAR/SLAM | Raw/filter path, SLAM, localization, map save/load, and scan freshness checks exist | Physical scan and map generation are owner-confirmed; current paired raw/filtered motion fidelity is not accepted |
| Nav2/proxy | Mecanum Nav2, action proxy, readiness and costmap safeguards exist | Simple simulated goal previously succeeded; latest Corner goal 2 is rejected; hardware navigation untested |
| Frontier | Gateway-owned selector/session, known-free planning, cancellation, and Pause/Resume code/tests exist | Latest simulation failed before action availability; distinct motion/map-growth acceptance is not verified |
| RViz | Mapping and navigation configurations contain partial displays and stock goal tools; the real launch config-path defect was fixed at `3e28af2` and covered by ROS CI | No custom Control Center or RViz owner/session integration |
| Mode/map manager | Existing map manager and separate Mapping/Localization topologies exist | Runtime mode transition still requires stop/relaunch; no RViz transition flow or Extend Existing acceptance |
| Stop-Wait | No obstacle-wait mission state or same-goal auto-resume policy in current mission code | Not implemented or tested |
| Auto Save/Home | Save and guarded Return Home software paths exist as options | Natural-completion auto-save and Return Home are not the current default; no simulation end-to-end acceptance |
| Hardware/release | Supervised hardware validation checklist and Android handoff exist | Checklist has no entered measurement or acceptance record; no stable release or hardware acceptance |

### Implementation status after code candidate `6c6c7b6`

| Workstream | Status | Evidence boundary |
| --- | --- | --- |
| Digital Twin sensor path | IN PROGRESS | Two-encoder/gyro odometry and `/imu/data` are implemented; 7 built-in tests and full Jazzy CI at `6c6c7b6` pass. No Gazebo motion comparison is established yet. |
| Shared operator API | IN PROGRESS | ROS lease services, Dashboard WebSocket adapter, and RViz client share gateway authority. Dashboard checks and direct lease/WebSocket harnesses pass; local concurrent-client behavior remains a gate. |
| RViz Control Center | IN PROGRESS | Custom panel and both profiles are implemented; Python profile tests and Jazzy CI pass. Live plugin loading, mode switching, and local scenarios remain open. |
| Mode/map manager | IN PROGRESS | Current candidate implements RViz-selected-pose restoration with verified bundle identity, graph-node compatibility evidence, disarmed gating, scan/pose/TF checks, and a TF-free map preview. Runtime Mapping/Localization switching and same-SHA CI/local simulation remain open. |
| Stop-Wait and natural completion | NOT STARTED | The selected interrupted-mission policy is documented; route clearance, same-goal resume, and completion save/Home flow are not implemented. |

Use the execution update’s status vocabulary: NOT STARTED, IN PROGRESS,
IMPLEMENTED, CLOUD TESTED, READY FOR LOCAL SIMULATION, LOCAL SIMULATION
VERIFIED, HARDWARE VERIFIED, and BLOCKED. Report unit, integration, and static
check results separately as evidence; they do not imply local simulation or
hardware verification.

## 9. Blocker register

| ID / severity | Blocker and evidence | Root-cause status | Verification that closes it |
| --- | --- | --- | --- |
| B1 / P0 | Mecanum Corner second Nav2 goal rejected at df3d8da; first goal and metric map gate passed; see run 45973997742 and scripts/test/validate_nav_goal.py | Failure is confirmed; rejection cause is not captured | Record action acceptance/rejection result, requested pose, TF/map/costmap state and Nav2 logs for the second goal; reproduce without changing thresholds |
| B2 / P0 | Frontier timed out waiting for /navigate_to_pose after Nav2 startup; lifecycle service responses timed out; same run 45973997742 | Symptoms confirmed; cause not established | Isolated reproducible launch with lifecycle states, service responses, action discovery, clock, executor/resource data |
| B3 / P0 | Required Stop-Wait-Auto-Resume, WAITING_FOR_OBSTACLE, clearance verification, and same-mission resume are absent; route-block/clearance predicate still needs evidence-backed implementation | Confirmed feature gap; predicate must use current collision/costmap/scan contracts and fail closed | Unit/integration and Gazebo blocked-route tests that prove cancellation precedes recovery/replanning, clearance requires fresh valid observations, and all non-resume causes invalidate the mission |
| B4 / P0 | The shared lease API and custom RViz/Dashboard adapters are implemented; the first ROS build found a Qt constness error, fixed in `2ee2bc7`; complete ROS CI passed in `46282365569` at `6c6c7b6` | Cloud build and package tests pass; local operator scenarios remain open | RViz-only, Dashboard-only, explicit handoff, PS4 takeover, focus loss, and owner-session-loss checks |
| B5 / P0 | Natural exploration completion does not automatically save and Return Home by default; current options are guarded and off by default | Confirmed behavior gap | Natural completion end-to-end test; prove Pause/Stop/blocked/fault do not auto-save-and-return |
| B6 / P0 | Runtime Mapping/Localization switching remains missing. Current candidate adds `START_AT_GIVEN_POSE` restore with verified bundle UUID/hashes, graph node anchors/count, scan-to-selected-pose alignment and TF; Jazzy's service response is empty, so independent graph evidence is required. | Mode transition and installed-package contract wait for ROS CI; local runtime is pending | Same-SHA Jazzy build/test plus local Extend Existing success, wrong-pose failure/retry, graph mismatch lockout, map-to-odom authority, and mode-switch checks |
| B7 / P0 | Two-encoder/gyro odometry and `/imu/data` are implemented; Jazzy CI passed at `6c6c7b6`; no motion acceptance has run | Sensor-path code present; simulation fidelity unverified | Launch on Jazzy; compare forward, reverse, strafe, rotation, and diagonal odometry against isolated ground truth |
| B8 / P1 | Gazebo/real geometry and LiDAR characteristics differ or remain estimates; collision structures are simplified | Confirmed unknowns and estimates, not grounds for adjustment | Record provenance; measure owner-supplied physical values before changing real profile; document residual sim limitations |
| B9 / P1 | robot_mapping.launch.py previously looked for navigation.rviz in vehicle_bringup though it is installed by vehicle_navigation | Launch path fix passed ROS CI at `3e28af2`; plugin profiles and full workspace pass CI at `6c6c7b6` | Local operator loads both RViz profiles on Ubuntu 24.04 / Jazzy without requiring a Dashboard session |
| B10 / P1 | Current progress plan, Android handoff, and simulation notes contain status snapshots older than df3d8da or earlier workflow assumptions | Confirmed documentation drift | Reconcile after verified implementation; preserve dated historical evidence |
| B11 / P0 hardware gate | No independent hardware E-stop; physical Auto Navigation/Auto Mapping, measured calibration, and full safety acceptance remain pending | Explicit physical limitation | Owner-supervised bench/floor checklist with actual measurements and logs; never claim from Cloud simulation |
| B12 / P0 | Concurrent ownership policy was unspecified | Decision resolved: exclusive lease, read-only non-owner, and handoff stop/cancel/disarm are implemented in the shared API | ROS CI and local concurrent-client, explicit-handoff, lost-session, and no-auto-resume acceptance remain pending |

## 10. Safety and acceptance contract

Global safety invariants:

- ESP32 remains final motor authority. No direct UI-to-motor path.
- Preserve authenticated UDP drive, TCP LiDAR, lease/watchdog, STOP,
  Arm/Disarm, PS4 takeover, proximity protection, collision monitor, and
  guarded action proxy.
- One logical motion owner at a time; failed/replaced sessions cannot resume.
- Loss of focus, session, operator lease, or fresh input stops manual motion.
- Never automatically arm after reconnect, fault, or mode switch.
- No auto-resume after STOP, pause, disarm, stale sensor, localization loss,
  Wi-Fi loss, session replacement, or hardware fault.
- Unknown, invalid, stale, missing, or occluded observations are never evidence
  that a route is clear.
- Clearance and stop thresholds are measured or validated; do not relax them
  to pass a test.
- Physical work remains supervised with an operator at the cutoff.

Required simulation groups all pass at the same candidate source revision:

1. Digital Twin motion and sensor-derived odometry against isolated ground
   truth.
2. Manual RViz mapping, fixed map frame, scan/TF behavior, and map save.
3. Sequential RViz navigation goals, orientation, planning, and safe stop.
4. Active-route obstacle wait: no detour, Spin, or Backup; maintain obstacle
   beyond the old progress timeout; clear it; resume the original goal.
5. During wait, test STOP, disarm, pause, LiDAR loss, operator/session loss,
   communication loss and reconnect; prove no unintended resume.
6. Autonomous exploration from unknown space without manual map seeding,
   safe initial observations, distinct reachable frontiers, actual motion, map
   growth, Pause/Resume/Stop, natural completion, save, and Return Home.
7. RViz runtime switch to saved-map Localization, Initial Pose, AMCL
   convergence, new goal, and one map-to-odom publisher.
8. Extend a map by restoring a serialized pose graph; preserve continuity and
   reject missing/incompatible data.
9. RViz-only, Dashboard-only, and handoff ownership, including focus/session
   loss.
10. Required firmware, ROS workspace, Dashboard, headless, dynamic-obstacle,
    warehouse, Corner, Slalom, Docking, and Frontier regression checks.

On natural exploration completion, save YAML, occupancy image, pose graph and
metadata, then return to validated Home via the same Stop-Wait policy. Do not
do so after operator cancel, pause, blocked, or fault. Never claim docking or
charging.

Interactive deliverables must document reproducible commands for Gazebo GUI
plus RViz Mapping, Gazebo GUI plus RViz Navigation, full Digital Twin with
RViz panel, headless acceptance, mode switching, saved-map localization,
Extend Existing, dynamic-obstacle wait/resume, exploration, natural-completion
save/Return Home, and physical Wi-Fi readiness. Cloud runs supported builds,
unit/static/integration checks and available headless checks; the owner runs
full GUI/RViz scenarios locally and supplies the actual evidence. The owner
must be able to complete the workflow without Dashboard interaction.

## 11. Physical readiness and release labels

Keep physical profiles distinct from simulation profiles. The existing
docs/hardware/2026-11-26-agv-validation-checklist.md is a procedure, not a
record of passed checks. Require measured evidence before changing wheel
calibration, encoder scale, IMU bias, LiDAR extrinsics, footprint, motor
limits, or stop distances. Identify owner-run Codex Local and robot-operator
steps.

Use only these progress labels: **NOT STARTED**, **IN PROGRESS**,
**IMPLEMENTED**, **CLOUD TESTED**, **READY FOR LOCAL SIMULATION**,
**LOCAL SIMULATION VERIFIED**, **HARDWARE VERIFIED**, and **BLOCKED**. Include
unit, integration, static, simulation, or physical test names and results as
evidence rather than treating them as interchangeable status labels.

Software delivery is complete when the code, available Cloud checks,
documentation, and reproducible local simulation entry points are ready for
owner validation. Simulation acceptance is complete only after local scenario
evidence passes on one candidate revision. Do not call Phase 1 stable until
automated, simulation, physical safety, physical navigation, and physical Auto
Mapping gates pass and the owner approves the baseline. Hardware validation
remains owner-supervised and separate from Cloud delivery.

## 12. Implementation decisions and evidence boundaries

The owner has approved the shared ROS API and mission-manager wait
architectures. Resolve the following implementation details from current
source patterns and record the choices in the implementation plan and code:

- Exact ROS interface names, request/result types, QoS, owner lease identity,
  and stale-state behavior; keep the API small and make both UI adapters call
  one policy implementation.
- The route-obstruction observation and clearance/hysteresis algorithm,
  validated against the existing collision footprint, costmaps, fresh scan,
  and source clock. No guessed safety distance.
- How the mode manager supervises mutually exclusive launch/lifecycle groups
  while preserving rollback and one map-to-odom authority.
- How the RViz keyboard panel handles focus, simultaneous keys, stale input,
  and safe shutdown without publishing when it does not own the session.
- Exact simulation IMU bias/noise and two-encoder channel mapping once
  firmware/model evidence is reviewed; mark unavailable physical measurements
  as provisional rather than fabricated.
- Map identity and artifact compatibility checks for Create New and Extend
  Existing.
- Operator handoff between simultaneous RViz and Dashboard clients: the owner
  approved one exclusive lease, read-only access for the non-owner, and an
  explicit handoff that stops motion, cancels the mission, disarms, and
  requires the new owner to claim, arm, and issue a new command. Implement and
  test this behavior through the shared API.
- Interrupted mission recovery: the owner approved Pause + explicit Resume for
  a preserved mission; STOP, Cancel, Disarm, session loss/replacement, Wi-Fi
  loss, stale/invalid sensing, localization loss, and hardware faults
  invalidate it and require a fresh mission after recovery. Arm or reconnect
  alone never resumes an old goal.

If an implementation detail reveals a new owner-level safety or behavior
choice that changes what the robot does, pause only that dependent behavior
and ask the owner; continue independent work. Other details are builder
decisions grounded in the existing packages, names, and test frameworks.

## 13. Local simulation handoff

The consolidated runbook must contain only commands verified against the final
repository layout and implemented launch arguments. It will provide a single
entry point where practical, plus explicit Gazebo GUI + RViz Mapping, Gazebo
GUI + RViz Navigation, full Digital Twin + Control Center, headless acceptance,
runtime mode-switch, saved-map localization, Extend Existing, dynamic
obstacle, exploration, and natural-completion save/Return Home procedures.
Each procedure must state prerequisites, exact commands, expected behavior,
acceptance criteria, and log/rosbag collection commands. Keep the existing
GitHub Actions simulation workflows as regression gates; local runs supply
the GUI/interactive evidence that Cloud cannot provide.

Until the owner provides local results, required GUI scenario status is
READY FOR LOCAL SIMULATION or BLOCKED with a specific cause, never LOCAL
SIMULATION VERIFIED. Hardware validation remains owner-supervised and separate.

## 14. Repository references

- Current progress ledger: docs/superpowers/plans/2026-11-26-agv-software-completion.md
- Earlier Auto Mapping design and plan: docs/superpowers/specs/2026-11-25-autonomous-mapping-design.md and docs/superpowers/plans/2026-11-25-autonomous-mapping.md
- Existing validation record template: docs/hardware/2026-11-26-agv-validation-checklist.md
- Android Phase 2 handoff: docs/android-handoff.md
- Existing Gazebo acceptance overview: docs/simulation/mvp-acceptance.md

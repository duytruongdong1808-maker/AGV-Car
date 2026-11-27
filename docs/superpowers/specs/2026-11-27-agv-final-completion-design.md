# AGV Phase 1 final completion design

Date: 2026-11-27. Requirements and verification design; proposed technical fixes are not yet validated.

**Scope:** ORC K2 ROS 2 over Wi-Fi on `feat/dashboard-glass-redesign`. Reviewed source: `596d43b5b380316d222a44728d5215cbe153c177`. The [Software Completion Plan](../plans/2026-11-26-agv-software-completion.md) is the single progress ledger. This spec governs final acceptance and supersedes conflicting scope statements in the earlier [Auto Mapping design](2026-11-25-autonomous-mapping-design.md), not its validated interfaces or safety constraints. Read AGENTS.md and refresh remote evidence before execution.

## Goals and non-goals

Deliver Manual (PS4/Dashboard), click-to-go Auto Navigation, supervised Auto Mapping, SLAM, saved-map AMCL localization, guarded map manager, obstacle protection, optional Return Home, diagnostics, reproducible builds/tests and a hardware-validation-ready release candidate. Stable baseline requires physical validation. Phase 2 Android/Termux is a separate handoff; preserve its branch and USB CDC fix.

Keep ORC K2, ESP32-S3, four Mecanum motors, two encoders, IMU, LDS02RR, mount, rear parallel support bars, conveyor, drivers, power and PS4 unchanged. No new sensors, boards or mechanical changes. Do not add waypoint missions, EKF, RF2O or Heading Hold as release prerequisites unless measured evidence and owner approval establish a need. Keep uncalibrated feedforward/yaw-rate PID disabled. No unsupervised physical operation; there is no independent hardware E-stop.

## Architecture and invariants

- ESP32 is the final motor authority; preserve authenticated UDP drive, TCP LiDAR, existing firmware proximity guard/watchdog, PS4 takeover and command freshness. ROS uses the existing mux and real-robot navigation proxy. No alternate motor lane.
- LiDAR: /scan_raw -> footprint filter -> /scan -> SLAM/costmaps. Respect source stamps, TF, QoS and measured scan timing. Unknown/occluded space is not free. Use NaN for blocked self-returns, never substitute infinity or synthetic returns to clear unseen obstacles.
- Mapping and saved-map localization are separate launch topologies: one map->odom authority and one odom->base authority. Map load and initial pose must be guarded; map changes invalidate Home. Preserve stop/relaunch mode switching.
- Gateway owns a single exploration session and uses the existing NavigateToPose client. ExploreGridBased NavFn forbids unknown path cells; existing MPPI, collision monitor and readiness gate govern motion. No independent planner/controller rewrite. Endpoint and connectivity checks alone do not certify swept-footprint safety; operator supervision remains required.
- Keep current footprint/clearance, known-space, collision, STOP, disarm and ownership constraints. Any proposed geometric correction must be supported by measured or validated geometry and safety regression tests; never lower safety thresholds to pass acceptance.

## Evidence and unresolved failures

| Evidence | Confirmed result |
| --- | --- |
| [ROS CI 45891125356](https://github.com/duytruongdong1808-maker/mecanum-autonomous-robot/actions/runs/45891125356) at ce7f53c | 10 packages; 742 tests, 738 passed, zero errors/failures, four documented cppcheck 2.13.0 performance skips |
| [Dashboard/firmware CI 45889676798](https://github.com/duytruongdong1808-maker/mecanum-autonomous-robot/actions/runs/45889676798) at 184a707 | 209 Dashboard tests, lint/typecheck/build; 351 firmware native tests, board builds and OpenBot pass |
| [Earlier full Gazebo 45871020879](https://github.com/duytruongdong1808-maker/mecanum-autonomous-robot/actions/runs/45871020879) | Historical 4/5 suites; Frontier failed before goal |
| [Gazebo 45889676750](https://github.com/duytruongdong1808-maker/mecanum-autonomous-robot/actions/runs/45889676750) at 184a707 | 3/5: headless, dynamic, warehouse pass; Corner map height 85 vs 117; Frontier blocked before two distinct goals |
| [Gazebo 45891125226](https://github.com/duytruongdong1808-maker/mecanum-autonomous-robot/actions/runs/45891125226) at ce7f53c | 3/5: same Corner failure; Frontier Start accepted, 1200 s wall-time Stop acceptance timeout. Goal dispatch/motion cause not established |

No physical tests performed. The current branch includes docs-only commits after the tested code; no claim that all suites passed at HEAD.

### D1 — LiDAR perception and initial map

The existing footprint_filter.py explicitly documents rear support-bar self-returns. It replaces finite endpoints inside a profile-derived rectangle (with padding) with NaN, intentionally preserving occlusion. The bars can physically hide real obstacles; simply removing the mask cannot recover observations behind them.

Run 45889676750 reports 360 samples, 240 valid, 104 NaN, 16 infinite; rear-left/right each zero valid; valid minimum range ~2.797 m; scan period 0.2 s. At the last fresh Gateway pose, the 0.05 m occupancy grid had conservative start clearance 0.065 m; configured viewpoint clearance 0.467 m. Earlier targeted run 45886851803 reports 785 free, 896 unknown, zero occupied in a 2.05 m square around the pose. The approximate circumscribed physical radius is 0.317 m. These are simulation observations, not real geometry measurements.

**Hypotheses, not confirmed root causes:** support-bar occlusion, overbroad rectangle/padding, sparse angular sampling, scan ingestion or map update behavior, initial footprint representation, and lifecycle/acceptance harness issues. The latest timeout may have a different cause from the earlier blocked selector.

**Design decision:** retain safe refusal if no valid observation route exists. Capture synchronized raw/filtered scans, mask indices and base-frame endpoints, actual scan-plane SDF/URDF geometry, source stamps, TF, map origin/resolution, pose and map snapshots. Quantify raw NaN vs filter-introduced NaN and external valid returns lost. Test exact bar geometry only if geometry is verified, separating self-return mask from collision footprint. Compare 0.03/0.05 m grids and consistent range/scan settings under identical input; distinguish simulator and hardware profiles. Do not fill unobserved cells, clear costs or invent returns. Optional active perception is admissible only with independently verified safe full swept footprint, bounded time/attempts, existing authority and cancellation; otherwise request supervised Manual map seeding. A blocked run is not successful exploration.

### D2 — Frontier lifecycle and acceptance observability

Keep existing gateway selector, world-coordinate attempted goals, original map candidate/LOS checks, temporary bounded start seed and known-free escape; do not publish that temporary grid or extend the exception outside validated footprint. Verify grid rotation, resize, clearance, unreachable islands, duplicate goals and path ownership.

Use fresh valid map reception counter (not content revision) for Start/Resume/retry and post-goal observation; check timestamps, clock domains and bounded waits. Trace one goal ID through pending/accepted/active/result/cancel, map counter, readiness, mode, attempt count, state and deadlines. No late acceptance may produce motion after STOP; Pause settles cancellation, Resume is explicit, reconnect never restarts. Separate completed, blocked, partial, paused, stopped and failed with clear reasons. Preserve existing opt-in auto-save and guarded optional Return Home only on natural completion, never on operator Stop. No Home reuse across maps.

For 45891125226 inspect acceptance harness as well as gateway. A Stop acceptance timeout does not alone prove that robot never moved. Verify dashboard WebSocket and ROS/ground-truth observations, active-goal and successful-goal predicates, and terminal state handling. Preserve evidence for both failed and successful paths. A test correction must reproduce a genuine harness defect, not bypass behavior.

### D3 — Mecanum Corner resolution regression

The current scripts/test/acceptance_challenge_worlds.sh validates map width >=60 cells and Corner expanded height >=117 after the first goal. Both latest logs report height 85 at 0.05 m resolution. The old 117 cells at 0.03 m represent 3.51 m; 85 at 0.05 m represent 4.25 m. A stale cell-count threshold is plausible but not yet verified. Inspect original test intent, world geometry, observed known-free area, map origin/extent and north-aisle visibility. If confirmed, express equivalent original physical coverage in metres (including other affected width/height gates) with tests for both resolutions and negative cases. A larger bounding box alone is insufficient. Preserve goal, collision, clearance and route criteria.

## Acceptance and evidence contract

Use existing scripts and thresholds; check the current harness before modifying. For Frontier require two distinct goals, at least one measured successful goal (existing max error 0.35 m), actual movement and map growth, zero recorded collision samples and existing clearance criteria, Pause/Resume, Stop with zero settled controller reference and no new attempts, saved map files. Retain existing map-growth threshold and any stricter tests. Test blocked/invalid input and cancellation separately. No simulated physical docking/charging claim.

Required gates:

| Gate | Criterion |
| --- | --- |
| A: Software | All core features implemented; no unresolved critical safety/functional defect |
| B: Automated | Firmware, ROS, Dashboard required checks pass at candidate source; explain all skipped/deselected tests |
| C: Simulation | Headless, dynamic obstacle, Warehouse, Mecanum Corner/Slalom/Docking and Frontier all pass at same candidate source; repeat prior flaky scenarios with evidence |
| D: Hardware readiness | Calibration tools, geometry measurements, flash/build identity, supervised safety checklist and handoff ready |
| E: Hardware validation | User-supervised ORC K2 evidence, calibration and all required safety/drive/SLAM/Nav2/Auto Mapping/RTH checks pass |
| F: Stable baseline | A–E satisfied; owner-approved candidate commit and Android handoff |

Before E, use only **Software Release Candidate — Hardware Validation Required** after A–D. Otherwise remain in progress. Hardware validation must not be inferred from simulation.

Record source SHA, runner/clock/config/world/seed, command, run ID, status, metrics and artifacts. Prefer captured-map offline regressions and focused Frontier/Corner runs before one full five-group run; the current workflow supports frontier_exploration and mecanum_challenges dispatch, not a standalone corner input (the shell script accepts corner). Do not claim unsupported runner actions. If quota/storage unavailable, report blocker and exact local commands. Keep logs outside source commits and preserve the active Cloud container. Do not force push or merge main/android-integration.

## Review

Use Superpowers systematic debugging, TDD, executing plans, independent review and verification-before-completion if installed; otherwise follow equivalent evidence-driven workflow. Confirm design changes with tests and update this spec only when warranted. Execute the linked Master Plan, not another competing plan.

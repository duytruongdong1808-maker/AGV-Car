# Phase 1 stabilization status — 2026-12-01

**Status: INCOMPLETE.** The runtime candidate is commit
`6b33c3efcc807fdac6cca2cb6c176ad55401ffb1` on
`codex/phase1-acceptance`, pushed as a fast-forward. No merge was made.

The gateway patch separates scan TF waits from other callbacks, waits up to
1.0 s for the exact scan-stamp transform, polls `bt_navigator` before the
remaining Nav2 lifecycle services, and uses a steady clock for transform
freshness polling. It does not change clearance, footprint, stopping-distance,
self-filter, or unknown-space rules. A new steady-clock contract test and
related regressions are committed. The new ROS tests were not run on this
commit in the current runtime.

## Verification matrix

| Gate | Result | Evidence |
| --- | --- | --- |
| Dashboard | **PASS** — lint, typecheck, 216 tests, production build | `logs/phase1-evidence/continuation-20261201/final-candidate-6b33c3e/` |
| Firmware and protocol | **PASS on unchanged firmware source at `b70c8e0`** — 365 native tests; `s3_serial`, `s3_diagnostic`, `s3_wheel_test`; OpenBot 7 tests and build | `firmware-native.log`, `firmware-s3-builds.log`, `openbot-native.log`, `openbot-build.log` under `logs/phase1-evidence/continuation-20261201/` |
| ROS 2 | Prior full local run on `b70c8e0`: 12 packages, 950 tests, 0 failures, 4 skips. The updated gateway suite passed 333 tests before the steady-clock timer change. **Current commit unverified.** | `final-candidate/ros-build-test.log`; current Actions run `46534073913` failed with no executed steps |
| Static checks on `6b33c3e` | **PASS** — Python compilation, steady-clock timer AST contract, acceptance-script shell syntax, and `git diff --check` | `final-candidate-6b33c3e/static-checks.log` |
| Gazebo `all` | **FAIL on `b70c8e0`**: Headless PASS, Dynamic Obstacle PASS, Warehouse FAIL, Mecanum Challenges PASS, Frontier FAIL. No `all` run exists for `6b33c3e`. | `gazebo-all-b70c8e0/acceptance-summary.tsv` |
| Corner and Docking repeats | **PASS on `b70c8e0`**. Corner goals passed; Docking error was 0.022 m standalone and 0.054 m in `all`, with zero ground-truth collision samples. **Not repeated on `6b33c3e`.** | `gazebo-repeat-b70c8e0/corner/`, `gazebo-repeat-b70c8e0/docking/`, and `gazebo-all-b70c8e0/docking-goal.log` |
| Frontier | **FAIL/BLOCKED**. The 1.0 s exact-stamp wait allowed Auto Mapping to be accepted, then the run stopped on stale map-to-base TF before dispatching a goal. Earlier selector evidence found no safe reachable viewpoint. | `gazebo-frontier-tf1s-lifecycle/frontier-exploration.acceptance.log` and `frontier-repeat2-final-3e5e0db/frontier-exploration.acceptance.log` |
| Offline Preview | Isolation contract passed in the prior ROS suite. **Visible GUI not verified**: this session exposes a cloud Xfce desktop, not local WSL2/WSLg. | `rviz-offline-preview-contract.log`, `rviz-preview-gui.log` |

The current shell has no ROS installation, `colcon`, Gazebo, pytest, or
PlatformIO. The GitHub ROS 2 run for `6b33c3e`
([run 46534073913](https://github.com/duytruongdong1808-maker/mecanum-autonomous-robot/actions/runs/46534073913))
was retried once; both attempts failed before a step ran, with no runner
assigned. The job log endpoint returned `BlobNotFound`. The same empty-job
signature was seen on the earlier Actions failures at `6898cdf`. This is
infrastructure failure evidence, not a source test result. It does not satisfy
the ROS gate.

## Findings and remaining work

- Docking failed with a controller progress-checker error inside `all` at
  `3e5e0db`, then passed standalone. On `b70c8e0`, both full-suite and
  standalone Docking passed. The `b70c8e0` logs show the `PolygonStop` polygon
  configured and the goal succeeded, but they do not retain Collision Monitor
  state transitions. ROS discovery was localhost-scoped, Gazebo used an
  isolated partition, `CONTROLLER_TIMEOUT=180` handled slow controller
  discovery, and process cleanup completed. A same-commit repeat with state
  event capture is still required to close the intermittent case.
- Frontier map evidence showed 1,046 free cells and about 2.628 m² known area;
  the start cell had 0.015 m conservative clearance, versus about 0.495 m
  required. The latest trace had map-to-base at 10.099 s while simulation time
  was 10.679 s; `odom->base_footprint` was stale. No goal was dispatched.
- Raw scans had 45 valid rays in each rear corner sector; filtered scans had
  zero there. Those rays hit the LiDAR support bars at scan height, so the
  existing self-filter is physically correct. It remains unchanged.
- No bounded, verified known-free bootstrap path has been established. Auto
  Mapping must stay stopped when safe viewpoints are unavailable and retain
  the “Manual mapping required before Auto Mapping” readiness behavior. The
  autonomous Frontier acceptance scenario remains intact. No motion into
  unknown space was added.
- Next gates: rerun the ROS build and full package tests, run Gazebo `all` and
  the individual Corner, Docking, and Frontier suites on one final SHA, repeat
  Docking and Frontier, and verify the Offline Preview on local WSL2/WSLg.
  Frontier needs a manually expanded known-free map for acceptance; any
  autonomous bootstrap requires owner approval of a bounded path and clearance
  criteria first.

Detailed logs are retained locally under
`logs/phase1-evidence/continuation-20261201/`; that directory is ignored by Git
and is not part of the push. No firmware was flashed and no physical robot was
connected, armed, or moved.

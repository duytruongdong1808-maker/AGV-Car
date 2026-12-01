# Autonomous mapping implementation plan

> **2026-11-27 status note:** This is the original subsystem design/plan. The [final completion design](../specs/2026-11-27-agv-final-completion-design.md) and [Master Plan](../plans/2026-11-26-agv-software-completion.md) govern remaining execution and acceptance. Gateway exploration, Pause/Resume/Stop, optional auto-save and guarded optional Return Home are implemented; Start/Resume/retry wait for a fresh map reception. The original checkbox list and MVP exclusions are historical, not a claim of current completion. Latest reviewed full Gazebo runs 45889676750 and 45891125226 failed Frontier and Corner; no hardware acceptance. Do not relax known-space or clearance policies. Update implementation/design details only after evidence-based review.

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans or superpowers:subagent-driven-development to implement this plan task by task. Track steps with the checkboxes.

**Goal** — Add a supervised mapping run that chooses viewpoints, expands the SLAM map and stops with a clear result.

**Architecture** — The dashboard gateway owns the run and shares one action lifecycle with click-to-go. A pure Python selector finds viewpoints on the occupancy grid. An opt-in Nav2 behavior tree uses a global planner that forbids unknown path cells, while the real-robot proxy retains control over navigation velocity and Return Home.

**Tech stack** — ROS 2 Jazzy, Python 3, `slam_toolbox`, Nav2/NavFn, Gazebo, React/TypeScript, pytest, Vitest.

**Spec** — [ORC-K2 autonomous mapping design](../specs/2026-11-25-autonomous-mapping-design.md).

## Global constraints

- Exploration defaults off and never arms the drive, changes drive mode or starts motion by itself.
- One supervised indoor mapping run, with 30 goal attempts or 15 minutes maximum. Save remains an explicit dashboard action.
- Real goals use `/navigate_to_pose` through the existing return-home proxy, velocity gate, Collision Monitor and mux. Preserve firmware interlocks and existing Manual, click-to-go, STOP and Return Home behavior.
- Use one live run and one navigation goal at a time. Restart requires a new start command after cancellation settles.

## Review focus

- A rotated, shifted or resized grid must yield the same world location for the same viewpoint. Task 1.
- NavFn must reject routes through unknown, including shortcuts to an otherwise valid endpoint. Tasks 2 and 5.
- STOP in the same gateway tick as start, or before goal acceptance, must leave no ability to send a new goal. Task 3.
- Fresh but byte-identical grids after arrival must count as a new observation. The UI can keep its existing content revision behavior. Task 3.
- Dashboard loss and Return Home must invalidate exploration without stopping an outage Return Home that already owns the proxy. Task 3.

### Task 1 — Select reachable viewpoints on a map snapshot

**Files** — Add `ros2_ws/src/vehicle_dashboard_gateway/vehicle_dashboard_gateway/frontier.py` and `ros2_ws/src/vehicle_dashboard_gateway/test/test_frontier.py`.

**Interface** — Define immutable `GridSnapshot(width, height, resolution, origin_x, origin_y, origin_yaw, cells)`, `Viewpoint(x, y, yaw)`, and `Selection(viewpoint: Viewpoint | None, outcome: str)`. Export `select_viewpoint(grid: GridSnapshot, robot_xy: tuple[float, float], clearance_m: float, attempted_xy: Sequence[tuple[float, float]]) -> Selection` and `is_valid_viewpoint(grid: GridSnapshot, xy: tuple[float, float], clearance_m: float) -> bool`. Selection outcomes are `candidate`, `no_frontier`, `unsafe_start`, `invalid_map`, `blocked`. Coordinates are metres and yaw is radians in the map frame.

- [ ] Add `test_known_viewpoint_can_observe_doorway`, `test_island_and_narrow_gap_are_unreachable`, `test_rotated_and_shifted_grid_keeps_world_coordinates`, `test_attempted_viewpoints_are_not_repeated_after_resize` and `test_invalid_or_unsafe_start_is_not_completion`. Assert no candidate from invalid dimensions, wrong cell length, nonfinite pose or resolution, a robot pose outside the map, or a one-cell opening smaller than the required clearance. Assert that an unresolved reachable frontier with only filtered viewpoints is `blocked`.
- [ ] Run `PYTHONPATH=ros2_ws/src/vehicle_dashboard_gateway python3 -m pytest -q ros2_ws/src/vehicle_dashboard_gateway/test/test_frontier.py`. Expect failure for the missing selector.
- [ ] Implement cell-center and inverse transforms using `floor` in the inverse. Clearance must reject footprints overlapping occupied, unknown or out-of-bounds cells. Use a linear-time conservative clearance field, four-connected flood fill and bounded grid line-of-sight checks. A sample target is a free frontier cell that has an unknown cardinal neighbor. `yaw` faces that cell. Apply the `1.2 m` observation limit and `0.25 m` exclusion radii in the spec. Never use raw grid indices for attempted-point identity. Keep candidate selection at most once per fresh observation when waiting and outside the gateway snapshot lock.
- [ ] Rerun the selector tests. Expect all named cases to pass. Commit only Task 1 files with `feat(mapping): select reachable exploration viewpoints`.

### Task 2 — Enable a navigation path through known space

**Files** — Add `ros2_ws/src/vehicle_navigation/config/exploration_nav.xml`. Modify `ros2_ws/src/vehicle_navigation/config/nav2_mecanum.yaml`, `ros2_ws/src/vehicle_navigation/launch/navigation.launch.py`, `ros2_ws/src/vehicle_bringup/launch/{robot_mapping,bringup}.launch.py`, `ros2_ws/src/vehicle_dashboard_gateway/launch/dashboard_gateway.launch.py`, and tests in `vehicle_navigation/test/test_use_sim_time.py` and `vehicle_bringup/test/test_robot_mapping_launch.py`.

**Interface** — Add launch argument `explore` default `false` to real mapping, simulation bringup and navigation. Pass gateway parameters `explore_enabled: bool`, `explore_behavior_tree: str`, `explore_clearance_m: float`. Real mapping passes the installed XML path and calculates clearance from the active real footprint. Simulation acceptance passes the installed path and clearance from the sim profile when launching its separate gateway. Derive clearance as `hypot(half_length, half_width) + sqrt(2) * footprint_padding + 0.15`, using the effective costmap padding. Use the `base_footprint` dimensions in the selected robot profile.

- [ ] Add config/launch checks for default-off behavior, `explore:=true` requiring real drive + Nav2 + gateway, simulation mapping + Nav2, NavFn planner IDs and `allow_unknown` values, and the installed BT using `ExploreGridBased` with periodic replanning and `FollowPath`. Verify existing bringup arguments still work without the new flag.
- [ ] Run the two relevant test modules under the sourced Jazzy environment. Expect the new feature checks to fail on missing configuration.
- [ ] Add `ExploreGridBased` with `nav2_navfn_planner::NavfnPlanner`, `allow_unknown: false` and `tolerance: 0.0`. Only add its ID to the typed `planner_plugins` list through the opt-in navigation launch rewrite. Use the array-preserving `substitute_params` pattern already used by `_RealNav2Params` and `_SimNav2Params`. Use the existing known-space tracking. Keep `GridBased` and the default action trees intact. Install the XML via the existing `config` install rule. Wire the same flag into real and sim launch paths. Use explicit parameter types for gateway launch substitutions.
- [ ] Rerun the two modules and build the edited packages. Confirm real enabled, sim enabled and old defaults pass. Commit Task 2 as `feat(navigation): constrain exploration to known space`.

### Task 3 — Run and cancel a mapping session in the gateway

**Files** — Add `ros2_ws/src/vehicle_dashboard_gateway/vehicle_dashboard_gateway/exploration.py` and tests `ros2_ws/src/vehicle_dashboard_gateway/test/{test_exploration,test_exploration_gateway}.py`. Modify the gateway's `vehicle_dashboard_gateway/{gateway,protocol}.py` and `test/test_protocol.py`. Extend `vehicle_robot_link/test/test_return_home_node.py` to prove that the proxy forwards the exploration tree path and cuts its output on cancellation.

**Interface** — New websocket commands `start_exploration` and `cancel_exploration`, using the existing request-ID and ACK contract. Publish `{version: 1, type: 'exploration_state', payload: {state, reason, attempts, canStart}}` when opt-in is enabled. `state` is `idle`, `running`, `stopping`, `completed`, `blocked` or `stopped`. `reason` is a string or `null`, `attempts` is a nonnegative integer, and `canStart` is boolean. A start ACK means the run was admitted. Only internal goals can attach the trusted `explore_behavior_tree` path via `_send_navigation_goal(..., behavior_tree=...)`. Client commands cannot supply a behavior tree.

- [ ] Add pure-policy and fake-action tests. Cover disabled start, incorrect mode or lock, no operator, missing data, superseded start, duplicate run, only one goal in flight, accepted/rejected goal, obstacle failure then alternate viewpoint, unchanged map after arrival, stale latched map, no map after arrival, stale scan/TF, map resizing and unsafe target invalidation, time/attempt limits and a late callback from a previous run. Assert no second goal after all stop/ownership transitions in the spec. Test an unresolved cancellation and a Return Home preempting the exploration goal. Check click-to-go still uses its default tree and stale navigation callbacks cannot bless a stopped run.
- [ ] Run `colcon test --packages-select vehicle_dashboard_gateway vehicle_robot_link --event-handlers console_direct+` from the built workspace, then `colcon test-result --verbose`. Expect the new cases to fail before implementation.
- [ ] Implement `ExplorationRun` in `exploration.py` for session identity, attempts, the current `Viewpoint`, observation wait and transition outcomes. Keep ROS in `gateway.py`. Reuse the existing action lifecycle, tag internal ownership with the session ID, and count valid `/map` receipts even if the content revision is unchanged. Reject exploration samples with a `/map` header stamp more than `3 s` old against the ROS clock. Use monotonic time for deadlines and scan/pose reception freshness. Capture the receipt counter when a goal succeeds and require a strictly newer receipt within `3 s`. On map change recheck active/pending target clearance.
- [ ] Wire gate/stop ordering. Admit start only with the readiness in the spec. Register `start_exploration` with the existing same-tick STOP filter in both modes and suppress dispatch during pending stop. Invalidate the run before cancelling its goal or entering Manual. Hold ownership until pending acceptance is rejected or the accepted goal reaches a terminal result. Use the action cancellation path for operator loss and Return Home. For explicit STOP and disarm, keep the existing real-robot stop path. If a cancellation is rejected, keep ownership and retry cancellation of the matching live goal. Only use the global stop fallback when it cannot cancel an outage Return Home. A late callback can settle its own goal and cannot schedule work for a stopped run. Use the proxy's existing cancel-and-serialize guarantee for deliberate Return Home preemption.
- [ ] Rerun gateway/proxy tests, including their pre-existing drive and shutdown cases. Expect no failing or newly skipped feature checks. Commit Task 3 as `feat(mapping): orchestrate supervised exploration runs`.

### Task 4 — Add controls to the dashboard Map tab

**Files** — Modify `dashboard/src/lib/robotDrive.ts`, `dashboard/src/hooks/useRobotTelemetry.ts`, `dashboard/src/App.tsx`, `dashboard/src/pages/MapPage.tsx`, `dashboard/src/components/DrivePanel.tsx` and their focused telemetry/drive-panel tests. Use the existing controls and status presentation.

**Interface** — Add `ExplorationState` with the fields from Task 3. Decode it defensively, expose it as optional state from `useRobotTelemetry`, and clear it on disconnect. Use `DriveCommand` for Start and Cancel with existing acknowledgements. Labels are **Start exploration**, **Cancel exploration**, **Exploring**, **Stopping exploration**, **No reachable unexplored area**, **Exploration blocked** and **Exploration stopped**.

- [ ] Test opt-in visibility, disabled start when `canStart` is false, pending start/cancel, reconnect without auto-start, error display and click-to-go suppression while a run owns navigation. Assert STOP remains usable and the existing Save map remains available.
- [ ] Run `npm test -- src/components/DrivePanel.interaction.test.tsx src/pages/MapPage.test.tsx` from `dashboard`. Expect the feature assertions to fail before implementation.
- [ ] Implement wire decoding and pass state to the Map drive panel. Use the existing command error feedback. Show terminal state and reason in the drive panel. Do not make optimistic changes to exploration ownership or move the STOP control.
- [ ] Rerun focused tests and the full dashboard `npm test`, `npm run lint`, and `npm run build`. Capture a Map-tab screenshot with the controls and state for review. Commit Task 4 as `feat(dashboard): control autonomous mapping from Map`.

### Task 5 — Verify that exploration expands a real SLAM map in Gazebo

**Files** — Add `scripts/test/acceptance_exploration.sh` and `scripts/test/validate_exploration.py`. Modify `README.md` real robot and simulation sections. Start with `test_world.sdf` or the existing challenge worlds. Use an existing partitioned scene with a reproducibly unseen region and add an SDF fixture only if those scenes cannot support that assertion.

**Interface** — The acceptance wrapper runs `slam:=true nav2:=true explore:=true` with the simulation gateway and drives the existing websocket command protocol. Use the same live ROS `/map` and command topics already used by the existing acceptance scripts. Use the installed BT for the simulation gateway.

- [ ] Assert the test world initially has a region of unknown floor behind a fixed partition. Sample a fixed set of world points using each map's current origin and resolution. Record at least two distinct goal attempts and report the count of initially unknown samples that become known free. Require at least 20 samples on a `0.10 m` grid in that predeclared region. Assert the exploration planner rejects a disconnected goal whose only shortcut crosses unknown. Cancel a live goal in a separate run, observe zero navigation output by the existing stop budget, and observe no new goal over the next 3 seconds.
- [ ] Run the scenario in WSL/Jazzy with the workspace built. Diagnose deterministic failures using the true action result, map, TF and selected goals. Keep fixture seed, region and acceptance deadlines fixed after selecting the scene. Document working commands and a supervised hardware check in the README.
- [ ] Run `bash scripts/test/acceptance_exploration.sh` and `bash scripts/test/acceptance_headless.sh`. Run `colcon test --packages-select vehicle_bringup vehicle_navigation vehicle_dashboard_gateway vehicle_robot_link --event-handlers console_direct+` and `colcon test-result --verbose`. Expect map expansion, cancellation and existing offline behaviors to pass. Commit Task 5 as `test(mapping): verify frontier exploration in Gazebo`.
- [ ] Report the hardware validation separately. Confirm measured footprint clearance, stationary LiDAR and Manual/Auto operation before attempting real exploration. Run on the physical vehicle only when the operator is present and can stop it. Record results for doorway coverage, STOP and saved files when this has been done.

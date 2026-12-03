# AGV RViz mapping and control implementation plan

> **For agentic workers:** Use superpowers:subagent-driven-development for independent work and superpowers:executing-plans for integration. Check off steps after verification.

**Goal:** Simplify the RViz operator panel and implement manual-first source arbitration, saved-map refresh and empty-map autonomous mapping.

**Architecture:** Use the existing authenticated operator API, drive source service, SLAM pose graph and guarded Nav2 interfaces. A gateway-managed transition owns autonomous authority. The firmware retains final wheel authority and PS4 override. Target selection is isolated from mission execution.

**Tech stack:** ROS 2 Jazzy, Qt RViz plugin, Python gateway and SLAM Toolbox, ESP32 PlatformIO.

**Spec:** [AGV RViz mapping and control design](../specs/2026-12-03-agv-rviz-mapping-control-design.md)

## Interfaces and constraints

- On `fix/wifi_controller`, preserve the Dashboard web protocol and its existing command checks. Use the RViz operator command endpoint for the new workflow.
- New RViz command types are `start_mapping` with `mode` equal to `refresh` or `advance` and optional saved map `name`, `resume_mapping`, `stop_autonomy`, `remove_working_map`, `operator_navigate_goal` with the existing goal pose, and `operator_return_home`. Reuse `pause_exploration`, `save_map`, `set_home`, `preview_map`, `set_initial_pose` and `cancel_return_home`.
- Keep existing secrets, ROS topics and firmware wire protocol. Use only guarded paths to move. Perform automated checks in an isolated ROS domain and avoid hardware motion or flashing in this implementation session.

## Review focus

1. PS4 input revokes autonomous wheel output before handoff. Stale or held input cannot restart autonomous motion.
2. An in-flight navigation/arm/source response cannot revive a canceled mission.
3. Auto refresh counts actual scan coverage, recomputes current reachability and reports partial when new obstacles occlude remaining targets.
4. Advance accepts usable unknown-free startup corridors only after fresh stationary sensing. A blocked start emits zero wheel commands.
5. Reset is acknowledged only when a fresh map generation replaces the old one. Saved map bundles remain available.

## Tasks

### 1. RViz operator surface

- [ ] Update `vehicle_rviz_control/src/operator_panel.cpp`, its header, goal tool and panel/preview contracts to show Status, Mapping, Map and Home, and Diagnostics. Remove RViz manual publishing, ownership UI, coordinate entry, and obsolete controls.
- [ ] Verify mission commands can transparently claim the existing operator lease without taking it from an active owner. Preserve map and Home feedback and cancel correctly. Confirm Remove map in the panel before sending its command.
- [ ] Run `test_rviz_operator_panel.py`, preview contract and a full C++ build of the plugin.

### 2. Firmware PS4 priority

- [ ] Test default PS4 selection, PS4 override during Auto, no replay of held or stale commands, and command/link timeout while RViz owns an autonomous run.
- [ ] Implement source priority using the firmware lease and verified neutral handoff. Preserve motion interlocks and use no protocol version bump.
- [ ] Run focused and full PlatformIO native tests and build `s3_serial`.

### 3. Coverage and first target selection

- [ ] Add pure selector tests for an unchanged mapped room, an occluded room and a first safe target from stationary observations. Use `GridSnapshot` and existing clearance semantics.
- [ ] Export bounded coverage refresh selection and observed-state accounting from the gateway package. Keep selection distinct from driving. Use existing Frontier for Advance after initial safe sensing.
- [ ] Verify safe known-free paths, blocked starts and honest completion status through unit tests.

### 4. Gateway mission and map lifecycle

- [ ] Validate the new command schema, serialize source/arm confirmation and mission kickoff, and invalidate pending transitions on Stop, ownership loss or PS4 input. Preserve Dashboard command handling.
- [ ] Integrate valid live maps and saved pose-graph restore, selector-based coverage refresh, and Advance startup without a manual seed drive. Preserve progress across explicit Pause/Resume and enforce fresh pose/map data on resume.
- [ ] Implement map reset through the SLAM Toolbox reset interface. Cancel motion, confirm safe state, invalidate cached map/Home and wait for a new working map. Leave saved files untouched.
- [ ] Verify motion cannot start before confirmation or resume after cancellation and exercise map reset, save, and status propagation.

### 5. Acceptance

- [ ] Run the touched ROS suites and build, then exercise offline preview and available Gazebo scenarios in isolated environments.
- [ ] Record which checks establish software behavior and which still require physical ORC K2 validation.

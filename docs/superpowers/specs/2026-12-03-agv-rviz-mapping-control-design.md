# AGV RViz mapping and control design

Proposed for approval on `fix/wifi_controller` at `f20d885`.

## Operator workflow

The operator uses the PS4 for manual driving and the RViz panel for map and mission actions. The panel has four sections.

| Section | Controls and status |
| --- | --- |
| Status | Battery voltage, LiDAR Started/Stopped, actual control source, and Safety On/Off from confirmed state. Display Unavailable when the relevant state is stale or unknown. Show concise feedback for the latest command or safety stop. |
| Mapping | Auto map, Advance auto map, Pause, Resume, Stop, Save map, and Remove map. |
| Map and Home | Select map, Preview saved map, Set Home, Return Home, and Cancel Home. |
| Diagnostics | Existing diagnostics and their show/hide control. |

Remove the RViz ownership controls, Drive section, RViz manual motion buttons and keyboard bindings, and coordinate-based Navigation Goal section. Use the existing guarded click-and-drag tool in the toolbar under the label Nav2 Goal. Keep the standard RViz initial-pose tool for aligning the robot with a saved map. The operator can start or stop LiDAR manually with PS4 Circle. Safety status is an indicator. Firmware protection remains authoritative.

## Approaches

- Keep each autonomous action in its own independently controlled subsystem. This could reduce each feature's local changes, but would duplicate source handoff, cancellation and command arbitration.
- Reuse the current gateway and the authenticated firmware drive link. A shared mission lifecycle owns handoff, while coverage refresh and Frontier choose their own targets. Existing saved-map restore and guarded goal inputs provide the operator entry points. This is the proposed approach because one lifecycle can enforce mutually exclusive motion across both mapping modes, Nav2 Goal, Return Home and PS4.

The RViz client will handle the existing command lease behind the scenes when an operator action requires it. It must not take over an active Dashboard session by opening RViz. A lease controls who can request a mission. Firmware confirms who can drive the wheels.

## Motion authority and handoff

- PS4 is the default manual source. Opening RViz, saving a map or previewing a saved map does not give RViz continuous wheel authority.
- Auto map, Advance auto map, Nav2 Goal and Return Home can temporarily request autonomous authority. The gateway checks fresh firmware, LiDAR, odometry, TF and the applicable Nav2 state before sending a motion goal. Wait for authoritative source and arm feedback. Only one motion mission can own the autonomous path.
- PS4 input takes priority while an autonomous mission is active. Firmware revokes autonomous output before accepting manual motion. The gateway cancels and invalidates the autonomous goal so a late result or reconnect cannot restart it. A fresh neutral PS4 packet is required at handoff where the existing firmware interlock calls for it.
- Mapping Pause stops motion and gives authority back to PS4 while preserving mapping progress. Resume explicitly reacquires authority and replans from the current pose after any manual relocation. Stop cancels the active autonomous mission, including a toolbar goal. Cancel Home cancels Return Home specifically. Mission completion, cancellation and readiness loss also return control to PS4 after the stop and source transition.
- Preserve access to the existing PS4 stop path. A moving autonomous mission loses authority on the existing transport and sensor watchdog conditions.

## Auto map on an existing map

- Use the active SLAM map and pose graph if the operator has just scanned it manually. To revisit a saved map, select and preview it, then restore its SLAM pose graph through the existing map extension path after pose confirmation in RViz. Keep the stored map bundle as a reference until the operator saves an updated one. A YAML/image-only map may be previewed but needs a compatible pose graph to use this mode.
- Establish a finite coverage set from the known free area of the selected map. Choose reachable viewpoints and routes so the scanner revisits the entire portion it can observe from safe, reachable poses. Prefer unobserved coverage and replan against the live costmaps when fresh obstacles appear. A visited coordinate alone does not count as coverage of cells hidden behind an obstacle.
- Keep SLAM updating the working map during the revisit. Do not clear occupied cells based on a lack of observation. Keep a reason for skipped or newly unreachable regions so the panel only reports full coverage when all reachable targets were observed. Stop and report partial coverage when remaining targets are blocked or no safe progress is possible.
- Save map explicitly to write the resulting occupancy image, YAML and pose graph. The original saved bundle stays available.

## Advance auto map from an empty map

- Use a fresh working map. If a previous mapping session already contains coverage, require the operator to confirm Remove map first. Start sensing while stationary and wait for a fresh scan, validated pose/TF and the first usable occupancy data. This can begin without a saved map or a manual drive to seed it.
- Bootstrap only from space confirmed by current observations. A short first translation or turn must have fresh, sufficient clearance for its swept footprint under the existing collision checks. If stationary sensing yields no verified path or rotation clearance, stay stopped and show the blocking condition. Do not send a goal through unknown cells to force a start.
- Once a safe initial free region and a reachable frontier exist, use the existing Frontier mission loop. The same pause, resume, cancellation and fail-closed rules apply as for Auto map.

## Save and Remove map

- Save map is available when a usable working map exists, including a map scanned manually with the PS4. Use the existing map and pose graph writer.
- Remove map prompts for confirmation because the unsaved working map will be lost. Once confirmed, stop and settle any active mission, return to manual authority, and reset/restart the mapping instance to empty SLAM state. Invalidate its preview, coverage plan, and map-frame Home and pending goals. Keep exactly one map-to-odom authority through the reset. Leave the previously saved map bundles in the selection list.

## Acceptance

- The RViz panel shows the four sections and the toolbar goal tool. Removed keyboard and motion widgets cannot command the vehicle. Diagnostics still show the original details.
- Exercise claims and conflicting clients in an offline preview. Cover PS4 takeover, Pause/Resume after moving the vehicle, each completion/cancel path, missed acknowledgements, stale scan and TF, and disconnect/reconnect. An autonomous goal must never resume by itself after manual takeover.
- In simulation, reopen an existing mapped area, add one fixed obstacle and verify that the newly saved map shows it after Auto map revisits all safely reachable coverage. Confirm an unreachable room is reported as skipped and the saved original can still be opened. Save a map after a manual mapping run and confirm the map and pose graph are written.
- In simulation, start Advance auto map on an empty map and verify the first movement clears the safety checks without a manual seed drive. Separately verify a blocked start stays stationary. Confirm Remove map clears the working session while a previously saved map is still selectable.
- Treat RViz preview, Gazebo and supervised ORC K2 tests as distinct evidence. Verify firmware identity and PS4 takeover on the bench before testing autonomous travel on the floor.

# ORC-K2 autonomous mapping design

Date 2026-11-25. Proposed design for review.

## Operator workflow

Give the existing ORC-K2 a mapping run like a LiDAR robot vacuum. With the dashboard open, start LiDAR, wait for the live map, arm the drive and enter **Auto**. Select **Start exploration**. The robot repeatedly chooses a reachable viewpoint near an unobserved area and drives there while SLAM updates the map. The operator can cancel exploration, use the existing STOP, or switch to Manual. At the end the dashboard reports whether the robot ran out of reachable frontiers, was stopped, or could not continue. The operator can then use the existing **Save map** button to write the occupancy map and pose graph.

The first release covers a supervised, single-floor indoor mapping run. It reuses the LiDAR, wheel odometry, `slam_toolbox` scan matching and loop closure, Nav2, and the Wi-Fi drive link. Room segmentation, cleaning coverage patterns, autonomous docking, automatic save and new firmware behaviors are outside this release. The workflow assumes a traversable floor and a usable starter scan. If the initial scan does not show a usable route, the dashboard asks the operator to seed the map in Manual.

## Approaches considered

| Approach | Trade-off |
| --- | --- |
| Frontier selection in the dashboard gateway with its existing goal client | Shares goal admission and cancellation with click-to-go. Adds a pure grid selector and a run policy that can be tested without ROS. Selected for the first release. |
| Separate ROS frontier node | Can operate independently of the dashboard, but needs new goal ownership, operator presence and stop coordination across nodes. |
| Wall following or fixed sweeps | Simple in a rectangular room. Doorways, recesses and obstacles require additional rules, and the system has a weaker basis for knowing when to finish. |

## Frontier selection

Use `/map` in the `map` frame. Treat `0` as known free, `-1` as unknown, and every other cell value as blocked for the selector. Respect row-major indexing, map origin translation and yaw, bounds, and resolution. A frontier is a known-free cell with a cardinal unknown neighbor. Require a reachable, known-free viewpoint set back from that edge. Use a conservative circular clearance based on the circumscribed navigation footprint, including costmap padding and the existing `0.15 m` goal tolerance. A frontier may border a corridor that is too narrow for this approximation. In that case the MVP may ask the operator to map that corridor manually.

Use four-connected flood fill over clearance-safe cells from the current robot pose. Keep viewpoints with a clear grid line of sight to a frontier cell and an observation distance of at most `1.2 m`. Prefer shorter reachable travel distance and break ties by grid order. Skip a viewpoint within `0.25 m` of the current pose or within `0.25 m` of somewhere already attempted during this run. Keep attempted viewpoints in map coordinates so map expansion does not change their meaning. Recompute on the current grid after each goal. Revalidate the pending viewpoint when a newer grid makes its location unsafe. Use known map snapshots to classify the outcome and bound session length to 30 goal attempts or 15 minutes, whichever comes first.

## Navigation and ownership

The gateway owns one exploration session. Its goals go through the existing `NavigateToPose` client and the real robot's existing `/navigate_to_pose` proxy, velocity gate, Collision Monitor and command mux. When exploration is enabled, add the `ExploreGridBased` NavFn planner beside `GridBased` with `allow_unknown: false` and `tolerance: 0.0`. Exploration goals carry an installed BT that replans with that planner at `1 Hz` and uses the existing `FollowPath` controller. The tree contains no Spin, BackUp or costmap-clearing recovery. Keep unknown tracking enabled. Click-to-go and Return Home keep their current tree and planner. [Nav2 NavFn parameters](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/planners_plugins/configuring_navfn/) · [Nav2 behavior trees](https://docs.nav2.org/jazzy/getting_started/nav2_behavior_trees/)

The unknown-space restriction applies to the global planner's path cells. The clearance selector applies to candidate viewpoints and their search connectivity. The existing local controller and collision checks govern executed motion between viewpoints. The first release therefore requires operator supervision and does not certify that the full swept footprint stays inside the observed floor.

Expose `explore:=true` as an opt-in for mapping with Nav2, disabled by default. On real hardware this requires `drive:=true nav2:=true gateway:=true`. Simulation uses the same gateway policy with the normal simulation Nav2 action and simulated clock. Start requires Auto, a live operator, a usable map, fresh scan and `map` → `base_footprint` pose, ready Nav2, no pending or active navigation goal, and no stop or Return Home in flight. On the real robot require the existing linked and armed state plus confirmed Auto lock. A second start and a click-to-go request during an exploration or its cancellation are rejected. A deliberate Return Home takes priority after exploration cancellation is initiated, with dispatch still serialized by the existing proxy.

Cancel exploration on operator cancel, STOP, Manual, disarm, PS4 takeover, loss of operator or drive link, stale map, scan or TF, or a Return Home request or transition. Mark the run invalid before cancelling its pending or active goal, so a late acceptance is cancelled and a late result cannot schedule a new goal. If the goal does not settle, continue to inhibit new motion requests from the dashboard while reusing the stop path. On operator disconnect or Return Home preemption, cancel only the exploration goal so an outage Return Home can proceed. Gateway process loss is handled by the existing proxy and drive-link fail-safes. A reconnect never restarts exploration. Existing firmware interlocks remain authoritative. No movement on feature enable alone.

After a goal reaches its viewpoint, wait for a subsequently received valid `/map` message before selecting again, including when occupancy data is unchanged. Use a reception counter separate from the content revision and stop if there is no qualifying message in `3 s`. Ignore stale latched maps using the ROS header stamp and the node's ROS clock. With fresh inputs, no remaining reachable frontier or all reachable frontiers resolved ends the run as **No reachable unexplored area**. Unsafe starting clearance, previously attempted viewpoints that still expose unresolved frontiers, exhausted limits, or Nav2 failure without another candidate produce **Exploration blocked** with the relevant reason. Stale or missing input, operator stop and takeover produce **Exploration stopped**. Use a distinct **Stopping exploration** state until a pending or active goal is settled. Successful completion stops in place. Unknown or disconnected space can remain on the map.

## Acceptance

1. On a synthetic grid, choose a free viewpoint near a doorway, reject a disconnected island and a gap narrower than the footprint clearance, and preserve correct coordinates after a shifted or rotated map origin.
2. Under a fake action server, prove one goal at a time, retry at a different eligible viewpoint after failure, wait for the next map after success, and verify cancellation before and after acceptance. Assert no new goal after STOP, Manual, disconnection, stale inputs, disarm, takeover or Return Home.
3. In headless Gazebo, use an indoor scene where a partition hides floor area from the initial pose. Without sending click goals after Start, observe at least two distinct exploration goals and new known-free cells inside that hidden area on a fixed map-frame sampling grid. Cancel a live goal and verify zero navigation command and no follow-up goal. Existing headless acceptance and click-to-go checks continue passing.
4. On supervised hardware, first verify stationary LiDAR, floor dimensions/clearance, Manual and click-to-go in the test area. Then observe a doorway mapping run, an operator STOP and map saving. Hardware acceptance remains pending until run on the actual vehicle.

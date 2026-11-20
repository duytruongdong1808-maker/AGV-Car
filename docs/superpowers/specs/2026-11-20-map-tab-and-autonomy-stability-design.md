# Map tab and autonomy stability

Date: 2026-11-20. Status: draft for approval.

## Intent

The goal is a robot that drives itself reliably: it reaches goals without
stalling, stops before obstacles, and knows where it is. So far the map
orientation is fixed and the robot arms; Auto has not been run on the real
robot yet. This round:

1. Split the dashboard so **Overview only shows system state** and a new
   **Map** tab holds everything used to drive the robot.
2. Close the stability gaps found in the 2026-11-20 review.

### Goals

- Map tab: a large map with every drive control beside it, STOP always visible.
- Overview: system health and drive status at a glance, no controls.
- Onboard and Nav2 safety stops that match the 0.35 m/s envelope and the
  measured LiDAR mount.
- Nav2 goals that do not run on a pose AMCL doubts, without cancelling the
  goal the operator sends right after setting a pose.

### Non-goals

- A Stop button outside the Map tab (the owner decided the Map tab is enough).
- An EKF (robot_localization). The firmware already fuses the two rear
  encoders with the gyro; an EKF on the same gyro would count it twice.
- Changing the tab LiDAR, Details or Settings.

### Anti-goals

- STOP hidden behind scrolling, an overlay or a mode switch.
- Any safety change that makes the robot stop later than it does today.
- Dashboard map changes that alter ROS frames or the goals sent to Nav2.

## Part 1: dashboard Map tab (layout A, chosen)

Mockups: https://claude.ai/artifact/KTNGpRmGFDVQ2Nt9SGMfsC

### Approaches

| | Layout | Trade-off |
|---|---|---|
| **A (chosen)** | Map about 3/4 wide, control column on the right ordered by urgency; on narrow screens the column stacks under the map with STOP pinned at the top | Map ~230 px narrower; closest to today's DrivePanel, least code churn |
| B | Full-bleed map with floating controls | Largest map, but controls cover the map and the robot near edges; drag-to-pan hits buttons |
| C | Map on top, horizontal control strip below | Wide map, but on short laptop screens STOP falls below the fold |

The owner picked A.

### Navigation

- New `PageKey` `"map"`, label "Map", placed second in `NAV_ITEMS`
  (Overview, Map, Details, LiDAR, Settings). Needs a map icon in `Icon.tsx`.
- `App.tsx` `PageContent` routes `"map"` to a new `pages/MapPage.tsx`.

### Map page

- Status chips row: Armed/Disarmed, Manual/Auto, current speed, last stop
  reason (same plain-language text DrivePanel shows today).
- Main area, two columns:
  - Left: `MapLocationCard` with home, goal and goal picking exactly as today
    (Auto: click to pick, Confirm/Discard; Manual: view only).
  - Right column, top to bottom:
    1. STOP and Arm/Disarm (always rendered first; `position: sticky` at the
       top when the column stacks under the map).
    2. Mode switch (Manual/Auto), then the WASD/QE hold pad in Manual or the
       goal actions (Confirm, Discard, Cancel navigation) in Auto.
    3. Map tools: Save map, LiDAR motor control.
- In simulation or any session without robot drive (`source !== "ros2"` or
  `mode !== "robot"`), the page shows the map only, as Overview does today.
- Implementation reuses DrivePanel's logic (hold-to-drive, arm, mode
  mismatch, goal state). Split its markup so the controls render in the right
  column and the map in the left, instead of the map being nested inside the
  panel. The hold-to-drive release on unmount must keep working when the user
  leaves the tab.

### Overview page

- Keeps `RobotTwinPanel` and `MotionStrip`.
- Removes DrivePanel, the map, Save map and LiDAR motor control.
- Adds a read-only drive status line (armed, mode, link, last stop reason,
  returning home) from `DriveState`, linking to the Map tab.
- `styles/pages/overview.css` rules for `.overview-drive` move to a new
  `styles/pages/map.css` as needed.

### Map legend

The amber LiDAR dots and the red-orange occupied cells are easy to confuse.
Rename the legend entry "LiDAR" to "LiDAR scan (live)" and draw its swatch as
a dot, so it differs in shape from the square occupied swatch. Colors stay.

## Part 2: autonomy stability

Order of work: 2.1 and 2.2 (onboard stop) first, then 2.3, 2.4, 2.5, 2.6.

### 2.1 Proximity guard uses the LiDAR yaw (firmware)

`lib/lidar/proximity_guard.h` `build()` converts slot `i` to base-frame
points without the mount yaw. Add `lidar_yaw_rad` to `proximity::Geometry`,
rotate each point by it before the offset, and pass
`orc_robot_config::lidar_offset_yaw` from both geometry instances
(`runtime_controller.h`, `lidar_runtime.cpp`). Native test: a return straight
ahead in lidar_link lands at the rotated base-frame position.

### 2.2 Stop distance grows with speed (firmware)

The fixed 0.25 m was chosen for 0.10 m/s. Replace it with
`d(v) = max(0.25, stop_base_m + v * reaction_s)`, where v is the commanded
translation speed, `stop_base_m = 0.15` and `reaction_s = 0.4` (one scan
period plus the freshness allowance and braking). That keeps today's 0.25 m
up to 0.25 m/s and grows to 0.29 m at 0.35 m/s, so it never stops later than
today. `keep_radius_m` must cover
the largest `d`; update its stale "0.10 m/s" comment. Both constants live in
`Geometry` so a bench measurement can change them. Native tests at 0.10 and
0.35 m/s. Bench check in `docs/hardware/drive-tuning.md`: drive at a box at
0.35 m/s and record the stopping gap.

### 2.3 Collision monitor stop zone (Nav2)

Add a `PolygonStop` (`action_type: stop`, `min_points: 3`) to
`nav2_mecanum.yaml`: a box 0.05 m outside the footprint
(±0.323 m by ±0.211 m for the real profile). It stays before
`FootprintApproach` in `polygons`. The real-robot rewrite derives the box from
`robot_params_real.yaml` like the footprint. The footprint filter already
removes the robot's own returns, so the box only sees outside objects.
Launch test checks the polygon is present and sized from the profile.

### 2.4 Localization guard semantics

- Watch the Nav2 action status topic: a goal that becomes active while
  `lost` is cancelled at once, so new goals are really refused (today they run
  until the next AMCL update).
- After each `/initialpose`, do not trip until AMCL has reported one pose
  inside the limits, or 10 s have passed. This keeps the RViz default
  (xy std about 0.71 m) from cancelling the first goal.
- A new `/initialpose` clears `lost`.
- Docstring matches the behavior. Unit tests in `test_localization_policy.py`.

### 2.5 Drive-bridge odometry stamp and covariance

`drive_bridge._publish_odometry` stamps with `now()` and leaves covariance at
zero. Stamp with `now - rtt_p50/2` from the session's RTT samples (no
correction until samples exist) and fill pose and twist covariance with the
same defaults `odom_node` uses (`planar_covariance`). Unit test for the stamp.

### 2.6 Documentation

Replace the 0.10 m/s / 0.30 rad/s envelope in `docs/hardware/drive-tuning.md`
and the active README text with 0.35 m/s / 1.20 rad/s. Historical plans and
specs under `docs/superpowers/` stay as written.

## Out of scope until measured

- **Motor deadband compensation.** The code exists (`kMotorFeedforward*`,
  off). It needs each wheel's start-up duty from the bench; the owner will
  measure it. Until then MPPI may stall briefly while slowing near a goal.

## Calls made without the owner (check these)

- Map tab is second in the sidebar.
- Legend rename and dot swatch for LiDAR points.
- Stop distance max(0.25 m, 0.15 m + v * 0.4 s).
- Collision-monitor stop box margin 0.05 m, `min_points: 3`.
- Localization-guard grace of one confident pose or 10 s.
- Odometry stamp from median RTT / 2.

## Validation

- Dashboard: `npm run lint`, `npm run build`, `vitest`; screenshots of Map
  and Overview at desktop and phone width.
- Firmware: `pio test -e native`; `pio run -e s3_serial`.
- ROS: `colcon test` for vehicle_navigation, vehicle_localization,
  vehicle_robot_link, vehicle_lidar; headless acceptance for the collision
  monitor change.
- Real robot (owner): STOP from the Map tab, a short Auto goal, the proximity
  stop at 0.35 m/s.

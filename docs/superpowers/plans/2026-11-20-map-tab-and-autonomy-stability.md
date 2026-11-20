# Map Tab and Autonomy Stability Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Move all robot driving into a new dashboard Map tab (layout A), make Overview read-only, and close the safety and localization gaps that block stable autonomous driving.

**Architecture:** Dashboard: a new `map` page reuses DrivePanel, which now owns a two-column workspace (map left, controls right); Overview keeps health and motion plus a read-only drive status line. Firmware: the onboard LiDAR proximity guard rotates points by the measured mount yaw and scales its stop distance with speed. ROS: a collision-monitor stop box sized from the robot profile, a localization guard that refuses goals while lost and tolerates a fresh initial pose, and drive-bridge odometry stamped back by half the link RTT.

**Tech Stack:** React 19 + TypeScript + Vitest (dashboard), C++17 + GoogleTest via PlatformIO `native` (firmware), ROS 2 Jazzy Python + pytest (ROS packages), Nav2 YAML.

**Spec:** `docs/superpowers/specs/2026-11-20-map-tab-and-autonomy-stability-design.md`

## Global Constraints

- STOP must never be hidden behind scrolling, an overlay or a mode switch on the Map tab.
- No safety change may make the robot stop later than today (stop distance never below 0.25 m).
- Dashboard map changes must not alter ROS frames or the goals sent to Nav2.
- Stop button only on the Map tab; no global Stop.
- No EKF; LiDAR, Details and Settings tabs unchanged.
- Motor deadband compensation stays off (`kMotorFeedforwardEnabled = false`).
- Style: TypeScript two spaces, double quotes, `PascalCase` components; Python four spaces, `snake_case`, max line 99; firmware C++17, four spaces.
- Commits: Conventional Commits with a subsystem scope, e.g. `feat(dashboard): ...`.

## Review Focus

1. Leaving the Map tab while a WASD key is held: the robot must stop (hold controls disposed on unmount send a zero heartbeat). Test in Task 2.
2. Phone width: STOP must be visible at the top of the stacked control column without scrolling past the map. Checked by screenshot in Task 3.
3. Rotation-only commands (vx = vy = 0, wz != 0): the speed-scaled stop distance must not change the existing rotation sweep check. Test in Task 6.
4. `/initialpose` arriving while a goal is active and the guard is lost: `lost` clears and the goal is not cancelled by that pose. Test in Task 8.
5. Drive bridge before any RTT sample: odometry stamp must be `now` with no offset, never `None`/NaN. Test in Task 9.

---

## Part 1: Dashboard

### Task 1: Map destination in navigation

**Files:**
- Modify: `dashboard/src/app/navigation.ts`
- Modify: `dashboard/src/components/Icon.tsx`
- Test: `dashboard/src/app/navigation.test.ts`

**Interfaces:**
- Produces: `PageKey = "overview" | "map" | "details" | "lidar" | "settings"`; `IconName` gains `"map"`.

- [ ] **Step 1: Update the failing test**

```ts
it("offers five destinations with Map second", () => {
  expect(NAV_ITEMS.map((item) => item.key)).toEqual([
    "overview", "map", "details", "lidar", "settings",
  ]);
  expect(navItem("map")).toEqual({ key: "map", label: "Map", icon: "map" });
});
```

- [ ] **Step 2: Run** `cd dashboard && npx vitest run src/app/navigation.test.ts` — Expected: FAIL.
- [ ] **Step 3: Implement** — add `"map"` to `PageKey`, insert `{ key: "map", label: "Map", icon: "map" }` second in `NAV_ITEMS`; add `map` to `IconName` and `paths`: a 24×24 stroke map-pin outline, distinct from the existing `odometry` folded-map path.
- [ ] **Step 4: Run** the test and `npx tsc -b` — Expected: PASS except `App.tsx` switch exhaustiveness error, fixed in Task 3. If `tsc` fails only there, add a temporary `case "map": return <OverviewPage {...props} />;` and remove it in Task 3.
- [ ] **Step 5: Commit** `feat(dashboard): add the Map destination`

### Task 2: DrivePanel owns the map workspace

**Files:**
- Modify: `dashboard/src/lib/robotDrive.ts` (move stop messages here)
- Modify: `dashboard/src/components/DrivePanel.tsx`
- Create: `dashboard/src/styles/pages/map.css` (add `@import "./pages/map.css";` after the overview import in `dashboard/src/styles/index.css`)
- Test: `dashboard/src/components/DrivePanel.test.tsx`, `dashboard/src/components/DrivePanel.interaction.test.tsx`, `dashboard/src/lib/robotDrive.test.ts`

**Interfaces:**
- Produces: `export function driveStopMessage(reason: string | undefined): string | undefined` in `lib/robotDrive.ts` (same map and text as today's `STOP_MESSAGES`/`stopMessage` in DrivePanel).
- Produces: `DrivePanel` props `{ driveState, onCommand, mapProps, tools?: ReactNode }`. Renders:
  ```
  <div className="map-workspace">
    <div className="map-workspace-map"><MapLocationCard .../></div>
    <aside className="map-workspace-controls" aria-label="Robot drive"> ... </aside>
  </div>
  ```
  Aside order: (1) `.drive-safety` block with STOP and Arm/Disarm, (2) link/lease status and stop reason, (3) mode switch then WASD pad (manual) or goal actions — goal status text, Confirm goal, Discard goal, Cancel navigation (auto), (4) error/returning notes, (5) `tools`.
- `MapLocationCard` keeps `home`, `goal`, `onPickGoal` exactly as today; `goalControls` is no longer passed.

- [ ] **Step 1: Write failing tests**
  - `robotDrive.test.ts`: `driveStopMessage("battery_low")` returns `"Battery low — Auto and return home are off; charge, then re-arm"`; `driveStopMessage("lease_stop")` and `driveStopMessage(undefined)` return `undefined`.
  - `DrivePanel.test.tsx`: static markup contains `class="map-workspace"`; the index of `drive-stop` is before the index of `aria-label="Drive mode"`; with `tools={<span>TOOLS</span>}` the markup contains `TOOLS` after `Drive mode`.
  - `DrivePanel.interaction.test.tsx` (`unmount releases held keys`): armed manual panel, press `KeyW` on `window`, unmount the renderer; the last `onCommand` call is a teleop heartbeat with no active keys. Remove the special `goalControls` visit in the tree walker; the Confirm-goal tests must still pass by finding the buttons in the aside.
- [ ] **Step 2: Run** `npx vitest run src/components src/lib/robotDrive.test.ts` — Expected: new tests FAIL.
- [ ] **Step 3: Implement** the move of `stopMessage` to `driveStopMessage`, the workspace markup, and `map.css`: `.map-workspace { display: grid; grid-template-columns: minmax(0, 1fr) 280px; gap: var(--space-3, 12px) }`; below 900px one column with the aside after the map and `.drive-safety { position: sticky; top: 0; z-index: 2 }`. Move any `.overview-drive` map sizing rules that the map still needs into `map.css` under `.map-page`.
- [ ] **Step 4: Run** the same tests — Expected: PASS.
- [ ] **Step 5: Commit** `refactor(dashboard): lay DrivePanel out as a map workspace`

### Task 3: Map page and legend

**Files:**
- Create: `dashboard/src/pages/MapPage.tsx`
- Create: `dashboard/src/pages/MapPage.test.tsx`
- Modify: `dashboard/src/app/App.tsx`
- Modify: `dashboard/src/components/RosMapCanvas.tsx` (legend only)

**Interfaces:**
- Consumes: `DrivePanel` (Task 2), `PageKey` `"map"` (Task 1).
- Produces: `export function MapPage(props: PageProps)`; root `<div className="page map-page">`.

- [ ] **Step 1: Write failing tests** (`renderToStaticMarkup`, same fixture style as `OverviewPage.test.tsx`)
  - robot mode (`source: "ros2"`, `mode: "robot"`, `onDriveCommand`, `onSaveMap`, `lidarMotor`, `onLidarMotor` set): markup contains `map-workspace`, `Save map`, and the LiDAR motor control; Save map appears after `drive-stop`.
  - simulation (`mode: "simulation"` or no `onDriveCommand`): markup contains the map card and no `drive-stop`.
  - legend: `RosMapCanvas` markup contains `LiDAR scan (live)` and the swatch element has class `legend-lidar legend-dot`.
- [ ] **Step 2: Run** `npx vitest run src/pages/MapPage.test.tsx` — Expected: FAIL.
- [ ] **Step 3: Implement** `MapPage`: robot mode → `<DrivePanel driveState mapProps tools={<>{LidarMotorControl}{SaveMapButton}</>} />`; otherwise `<MapLocationCard {...mapProps} />` followed by `LidarMotorControl` when `source === "ros2"`. Route `case "map"` in `App.tsx` (remove any temporary case from Task 1). Legend: rename text, add `legend-dot` (`border-radius: 50%`) to the LiDAR swatch.
- [ ] **Step 4: Run** `npm run lint && npm run build && npx vitest run` — Expected: all PASS.
- [ ] **Step 5: Screenshot check** — `npm run dev`, open the Map tab with the mock/ROS source at 1440×900 and 390×844; STOP visible in the first screen at both sizes. Save screenshots for the PR.
- [ ] **Step 6: Commit** `feat(dashboard): add the Map page for driving`

### Task 4: Read-only Overview

**Files:**
- Create: `dashboard/src/components/DriveStatusLine.tsx`
- Modify: `dashboard/src/pages/OverviewPage.tsx`, `dashboard/src/pages/types.ts`, `dashboard/src/app/App.tsx`, `dashboard/src/styles/pages/overview.css`
- Test: `dashboard/src/pages/OverviewPage.test.tsx`

**Interfaces:**
- Consumes: `driveStopMessage` (Task 2).
- Produces: `PageProps.onOpenMap?: () => void` (App passes `() => selectPage("map")`); `DriveStatusLine({ driveState, onOpenMap }: { driveState: DriveState | null; onOpenMap?: () => void })`.

- [ ] **Step 1: Write failing tests** in `OverviewPage.test.tsx`
  - robot mode with `driveState` (`linked: true, armed: true, drive_mode: "auto", stop_reason: "proximity_stop", returning_home: false`): markup contains `Armed`, `Auto`, the proximity stop message, and a button `Open Map`; markup does not contain `drive-stop`, `Save map`, `map-canvas`, or the LiDAR motor control.
  - `driveState: null` in robot mode: contains `Link lost`.
  - non-robot source: no drive status line.
- [ ] **Step 2: Run** `npx vitest run src/pages/OverviewPage.test.tsx` — Expected: FAIL.
- [ ] **Step 3: Implement** — Overview renders `RobotTwinPanel`, `DriveStatusLine` (robot mode only), `MotionStrip`. `DriveStatusLine` shows link/armed, mode, `returning home` when true, and `driveStopMessage(stop_reason) ?? stop_reason` when not `none`. Drop now-unused `.overview-drive` CSS.
- [ ] **Step 4: Run** `npm run lint && npm run build && npx vitest run` — Expected: PASS.
- [ ] **Step 5: Commit** `feat(dashboard): make Overview a read-only system view`

## Part 2: Autonomy stability

### Task 5: Proximity guard uses the LiDAR mount yaw

**Files:**
- Modify: `firmware/esp32_mecanum_controller/lib/lidar/proximity_guard.h`
- Modify: `firmware/esp32_mecanum_controller/lib/control_loop/runtime_controller.h`, `firmware/esp32_mecanum_controller/src/lidar_io/lidar_runtime.cpp`
- Test: `firmware/esp32_mecanum_controller/test/test_proximity_guard.cpp`

**Interfaces:**
- Produces: `proximity::Geometry` gains `float lidar_yaw_rad = 0.0f;` as the **fifth** member (after `half_width_m`), so existing four-value initializers keep meaning the same thing. `build()` uses angle `i° + lidar_yaw_rad`.

- [ ] **Step 1: Write the failing test** `TEST(ProximityGuard, BuildRotatesByMountYaw)`: geometry `{0.200f, 0.0f, 0.273f, 0.161f, -0.14f}`; slot 0 range 600 mm; expect one point at `x = 0.200 + 0.6*cos(-0.14)`, `y = 0.6*sin(-0.14)` (≈ 0.7941, −0.0837) within 1e-3. Update the `scan_with_point` helper to subtract the yaw when computing the slot so existing tests stay valid for any yaw.
- [ ] **Step 2: Run** `cd firmware/esp32_mecanum_controller && pio test -e native -f test_proximity_guard` — Expected: FAIL.
- [ ] **Step 3: Implement** the yaw in `build()`; pass `orc_robot_config::lidar_offset_yaw` as the fifth value in both geometry instances.
- [ ] **Step 4: Run** `pio test -e native` — Expected: all PASS.
- [ ] **Step 5: Commit** `fix(firmware): rotate proximity points by the LiDAR mount yaw`

### Task 6: Stop distance scales with speed

**Files:**
- Modify: `firmware/esp32_mecanum_controller/lib/lidar/proximity_guard.h`
- Test: `firmware/esp32_mecanum_controller/test/test_proximity_guard.cpp`

**Interfaces:**
- Produces: in `Geometry`, replace `stop_distance_m` with `stop_min_m = 0.25f`, `stop_base_m = 0.15f`, `reaction_s = 0.4f`; `keep_radius_m` stays 1.0 (covers the 0.29 m maximum) with its comment updated to 0.35 m/s.
- Produces: `inline float stop_distance(float speed_mps, const Geometry& g)` returning `std::max(g.stop_min_m, g.stop_base_m + speed_mps * g.reaction_s)`; `blocks()` uses it with `speed = hypot(vx, vy)`.

- [ ] **Step 1: Write failing tests**
  - `StopDistanceKeepsTodayUpTo025`: `stop_distance(0.10f, g) == 0.25f`, `stop_distance(0.25f, g) == 0.25f`.
  - `StopDistanceGrowsAt035`: `stop_distance(0.35f, g)` ≈ 0.29 (1e-4).
  - `BlocksAt035ButNotAt010For027Gap`: obstacle 0.27 m ahead of the front edge (base x = 0.273 + 0.27); `vx = 0.35` blocks, `vx = 0.10` does not.
  - `RotationOnlyUnchanged`: point inside the corner sweep circle blocks `wz = 0.5` with `vx = vy = 0`; a point at 0.30 m ahead of the front edge does not block it.
- [ ] **Step 2: Run** `pio test -e native -f test_proximity_guard` — Expected: FAIL.
- [ ] **Step 3: Implement** as in Interfaces.
- [ ] **Step 4: Run** `pio test -e native` and `pio run -e s3_serial` — Expected: PASS and a clean build.
- [ ] **Step 5: Commit** `feat(firmware): scale the proximity stop distance with speed`

### Task 7: Collision monitor stop box

**Files:**
- Modify: `ros2_ws/src/vehicle_navigation/config/nav2_mecanum.yaml`
- Modify: `ros2_ws/src/vehicle_navigation/launch/navigation.launch.py`
- Test: `ros2_ws/src/vehicle_navigation/test/test_use_sim_time.py`

**Interfaces:**
- Produces: `_format_stop_box(params: dict[str, float], margin: float = 0.05) -> str` (same point order as `_format_footprint`, half sizes plus margin, rounded to 3 decimals); `_nav2_param_rewrites` adds `'collision_monitor.ros__parameters.PolygonStop.points': _format_stop_box(params)` (the node is top-level in `nav2_mecanum.yaml`); `_navigation_actions` passes the loaded robot params to it alongside the footprint.
- YAML: `polygons: ["PolygonStop", "FootprintApproach"]`; `PolygonStop: { type: polygon, action_type: stop, points: "<sim profile box>", min_points: 3, visualize: false, enabled: true }`.

- [ ] **Step 1: Write failing tests**
  - `test_stop_box_is_footprint_plus_margin`: `_format_stop_box({'footprint_half_length': 0.273, 'footprint_half_width': 0.161})` parses to `[[0.323, 0.211], [0.323, -0.211], [-0.323, -0.211], [-0.323, 0.211]]`.
  - `test_real_navigation_has_stop_polygon_first`: in the existing real-robot rewrite test, `monitor['polygons'] == ['PolygonStop', 'FootprintApproach']`, `monitor['PolygonStop']['action_type'] == 'stop'`, points equal the list above, `min_points == 3`.
- [ ] **Step 2: Run** `cd ros2_ws && colcon test --packages-select vehicle_navigation --event-handlers console_direct+` — Expected: FAIL.
- [ ] **Step 3: Implement** the YAML block and the rewrite.
- [ ] **Step 4: Run** the same command, then `bash scripts/test/acceptance_headless.sh` — Expected: PASS; the robot still reaches goals in the headless world.
- [ ] **Step 5: Commit** `feat(nav): add a collision-monitor stop box around the footprint`

### Task 8: Localization guard refuses goals and tolerates a fresh pose

**Files:**
- Modify: `ros2_ws/src/vehicle_localization/scripts/localization_policy.py`
- Modify: `ros2_ws/src/vehicle_localization/scripts/localization_guard.py`
- Modify: `ros2_ws/src/vehicle_localization/package.xml` (no new deps expected; `action_msgs` already listed)
- Test: `ros2_ws/src/vehicle_localization/test/test_localization_policy.py`

**Interfaces:**
- Produces in `LocalizationPolicy`:
  - `__init__(..., settle_timeout_s: float = 10.0)`
  - `on_initial_pose(now: float) -> None`: `lost = False`, clear the uncertainty timer, start a settle window until `now + settle_timeout_s`.
  - `update(now, covariance) -> bool`: while the settle window is open and no confident pose has been seen since `on_initial_pose`, never trips and does not start the timer; the first confident pose (inside both limits) closes the window early; after the window, behavior is today's.
  - `refuse_goals` property: `True` when `lost`.
- Node: subscribe `/initialpose` (`PoseWithCovarianceStamped`) → `on_initial_pose`; subscribe `f'{action}/_action/status'` (`action_msgs/msg/GoalStatusArray`); when any status is `STATUS_ACCEPTED` or `STATUS_EXECUTING` and `refuse_goals`, call `_cancel_all()`. Module docstring states: goals are cancelled while lost; a new initial pose clears the state and gets up to 10 s to converge.

- [ ] **Step 1: Write failing tests**
  - `test_initial_pose_grace_blocks_trip`: `on_initial_pose(0)`; `update(0.5, cov(xy_var=0.25))` and `update(5.0, cov(xy_var=0.25))` return False and `lost` stays False.
  - `test_grace_ends_after_timeout`: `on_initial_pose(0)`; `update(10.5, cov(xy_var=0.25))` False, `update(11.6, cov(xy_var=0.25))` True.
  - `test_confident_pose_ends_grace_early`: `on_initial_pose(0)`; `update(1, cov())`; `update(2, cov(xy_var=0.25))` False; `update(3.1, cov(xy_var=0.25))` True.
  - `test_initial_pose_clears_lost`: trip to lost; `on_initial_pose(t)`; `lost` is False and `refuse_goals` is False.
  - Existing five tests unchanged and passing (no `on_initial_pose` call means no grace).
- [ ] **Step 2: Run** `cd ros2_ws/src/vehicle_localization && python3 -m pytest -q test/test_localization_policy.py` — Expected: FAIL.
- [ ] **Step 3: Implement** the policy and node changes.
- [ ] **Step 4: Run** the pytest command, then `colcon test --packages-select vehicle_localization` — Expected: PASS (includes flake8/pep257 lint).
- [ ] **Step 5: Commit** `fix(localization): refuse goals while lost and let a new pose settle`

### Task 9: Drive-bridge odometry stamp and covariance

**Files:**
- Modify: `ros2_ws/src/vehicle_robot_link/vehicle_robot_link/session.py`
- Modify: `ros2_ws/src/vehicle_robot_link/vehicle_robot_link/drive_bridge.py`
- Test: `ros2_ws/src/vehicle_robot_link/test/test_session.py`

**Interfaces:**
- Produces: `DriveSession.state_latency_s() -> float` — median of RTT samples within `METRICS_WINDOW`, divided by 2, in seconds; `0.0` when there are no samples.
- drive_bridge: `stamp = now - Duration(seconds=self._link.state_latency_s())`; pose covariance `planar_covariance([0.05, 0.05, 0.1])`, twist covariance `planar_covariance([0.1, 0.1, 0.2])` — `vehicle_robot_link` does not depend on `vehicle_lidar`, so add `vehicle_robot_link/odometry_covariance.py` with `planar_covariance(variances: list[float]) -> list[float]` (same behavior as `vehicle_lidar.odometry.planar_covariance`: diagonal x, y, yaw of a 6×6 row-major list; raises `ValueError` on non-positive or non-finite input).

- [ ] **Step 1: Write failing tests**
  - `test_state_latency_is_zero_without_rtt_samples`: fresh started session → `0.0`.
  - `test_state_latency_is_half_median_rtt`: drive the existing `robot` fixture so three CMDs are echoed with RTTs 20, 40, 100 ms → `state_latency_s() == pytest.approx(0.020)`.
- [ ] **Step 2: Run** `cd ros2_ws/src/vehicle_robot_link && python3 -m pytest -q test/test_session.py -k latency` — Expected: FAIL.
- [ ] **Step 3: Implement** the method and the bridge changes.
- [ ] **Step 4: Run** `python3 -m pytest -q test/` and `colcon test --packages-select vehicle_robot_link` — Expected: PASS.
- [ ] **Step 5: Commit** `fix(robot-link): stamp odometry back by half the link RTT`

### Task 10: Documentation and full verification

**Files:**
- Modify: `docs/hardware/drive-tuning.md` (0.10 m/s / 0.30 rad/s envelope text → 0.35 m/s / 1.20 rad/s; bench check: drive at a box at 0.35 m/s and record the stopping gap; expected stop distance 0.29 m)
- Modify: any active README under `ros2_ws/src/*/README.md` or `dashboard/README.md` that states the 0.10/0.30 envelope or says driving is on Overview (Map tab now). Leave `docs/superpowers/plans|specs` history unchanged.

- [ ] **Step 1: Find stale text** `rg -n "0\.10 m/s|0\.30 rad/s|Overview" docs/hardware ros2_ws/src/*/README.md dashboard/README.md`
- [ ] **Step 2: Edit** each hit that describes current behavior.
- [ ] **Step 3: Full checks** — `cd dashboard && npm run lint && npm run build && npx vitest run`; `cd firmware/esp32_mecanum_controller && pio test -e native && pio run -e s3_serial`; `cd ros2_ws && colcon build --symlink-install && colcon test && colcon test-result --verbose`; `bash scripts/test/acceptance_headless.sh`. Expected: all PASS.
- [ ] **Step 4: Real-robot checks (owner)** — flash firmware; STOP from the Map tab while driving manually; one short Auto goal; approach a box at 0.35 m/s and confirm a stop at roughly 0.29 m.
- [ ] **Step 5: Commit** `docs: describe the Map tab and the 0.35 m/s envelope`

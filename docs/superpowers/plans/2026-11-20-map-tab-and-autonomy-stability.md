# Map Tab and Autonomy Stability Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Move all robot driving into a new dashboard Map tab (Overview becomes status-only) and close the safety and localization gaps that block reliable autonomous driving.

**Architecture:** Three independent tracks that can be done in any order: firmware (onboard proximity stop, Tasks 1-2), ROS 2 (collision monitor, localization guard, odometry stamp, Tasks 3-5), dashboard (Map tab, Tasks 6-8). Task 9 updates docs. Each task is self-contained and leaves every test suite green.

**Tech Stack:** ESP32-S3 C++17 + GoogleTest via PlatformIO; ROS 2 Jazzy, Nav2, Python 3 + pytest; React + TypeScript + Vite + vitest.

**Spec:** `docs/superpowers/specs/2026-11-20-map-tab-and-autonomy-stability-design.md`

## Global Constraints

- Envelope everywhere: 0.35 m/s translation, 1.20 rad/s yaw (`hardware_map.h` `kRemoteMax*`).
- No safety change may stop the robot later than today: proximity stop distance never below 0.25 m.
- Dashboard map changes must not alter ROS frames or the goals sent to Nav2.
- STOP is never hidden behind scrolling, an overlay or a mode switch on the Map tab.
- Do not hand-edit generated firmware config; robot geometry comes from `config/robot/*.yaml` via `include/robot_config.h`.
- Out of scope: Stop outside the Map tab, an EKF, motor deadband values (not measured yet), the `MIRROR_MAP_X` flag (leave as is).
- Commits: Conventional Commits with subsystem scope (`fix(firmware): ...`, `feat(dashboard): ...`).

## Review Focus

1. **Leaving the Map tab while holding a drive key** — the hold-to-drive must release (send zero) when `MapPage` unmounts. Test in Task 7.
2. **Nav2 goal sent while AMCL is already lost** — must be cancelled immediately, not after the robot moves 5 cm. Test in Task 4.
3. **Goal sent within seconds of an RViz 2D Pose Estimate** (xy std ≈ 0.71 m) — must not be cancelled. Test in Task 4.
4. **No RTT samples yet (just linked)** — odometry stamp must equal `now`, never a NaN or future time. Test in Task 5.
5. **Narrow (phone) screen on the Map tab** — STOP stays at the top of the stacked control column. Covered by markup order test in Task 7 plus the sticky CSS rule.

---

### Task 1: Proximity guard rotates scan points by the LiDAR yaw

**Files:**
- Modify: `firmware/esp32_mecanum_controller/lib/lidar/proximity_guard.h`
- Create: `firmware/esp32_mecanum_controller/lib/lidar/robot_proximity.h`
- Modify: `firmware/esp32_mecanum_controller/lib/control_loop/runtime_controller.h:316-319`
- Modify: `firmware/esp32_mecanum_controller/src/lidar_io/lidar_runtime.cpp:348-352`
- Test: `firmware/esp32_mecanum_controller/test/test_proximity_guard.cpp`

**Interfaces:**
- Produces: `float proximity::Geometry::lidar_yaw_rad = 0.0f;` appended as the **last** member (keeps existing `{x, y, half_length, half_width}` aggregate initializers valid).
- Produces: `inline proximity::Geometry proximity::robot_geometry()` in `robot_proximity.h` — fills x, y, yaw, half_length, half_width from `orc_robot_config::lidar_offset_x/_y/_yaw`, `footprint_half_length/_width`.

- [ ] **Step 1: Write the failing test**

```cpp
TEST(ProximityGuard, BuildRotatesByTheMountYaw) {
    Geometry g = kGeometry;
    g.lidar_yaw_rad = -0.14f;
    uint16_t ranges[360] = {};
    ranges[0] = 500;  // straight ahead in lidar_link
    Scan scan;
    ASSERT_EQ(proximity::build(ranges, 360, 1, 1, g, scan), 1);
    EXPECT_NEAR(scan.x[0], 0.200f + 0.5f * std::cos(-0.14f), 1e-3f);  // 0.695
    EXPECT_NEAR(scan.y[0], 0.5f * std::sin(-0.14f), 1e-3f);           // -0.070
}
```

- [ ] **Step 2: Run it to verify it fails**

Run: `cd firmware/esp32_mecanum_controller && pio test -e native -f test_proximity_guard`
Expected: compile error, `Geometry` has no member `lidar_yaw_rad`.

- [ ] **Step 3: Implement**

In `build()`, the slot angle becomes `i * kDegToRad + g.lidar_yaw_rad` before the offset is added. Create `robot_proximity.h` (includes `robot_config.h` and `lidar/proximity_guard.h`) with `robot_geometry()`. Replace both hand-built geometries with `proximity::robot_geometry()` (in `runtime_controller.h` the member becomes `const proximity::Geometry proximity_geometry_ = proximity::robot_geometry();`, include `lidar/robot_proximity.h`).

- [ ] **Step 4: Run the whole native suite**

Run: `pio test -e native`
Expected: all tests pass (329 before this plan + the new one).

- [ ] **Step 5: Commit**

```bash
git add firmware/esp32_mecanum_controller/lib/lidar firmware/esp32_mecanum_controller/lib/control_loop/runtime_controller.h firmware/esp32_mecanum_controller/src/lidar_io/lidar_runtime.cpp firmware/esp32_mecanum_controller/test/test_proximity_guard.cpp
git commit -m "fix(firmware): rotate proximity points by the measured LiDAR yaw"
```

### Task 2: Proximity stop distance grows with speed

**Files:**
- Modify: `firmware/esp32_mecanum_controller/lib/lidar/proximity_guard.h`
- Test: `firmware/esp32_mecanum_controller/test/test_proximity_guard.cpp`

**Interfaces:**
- Consumes: `Geometry` from Task 1.
- Produces: in `Geometry`, replace `stop_distance_m` with `stop_min_m = 0.25f`, `stop_base_m = 0.15f`, `reaction_s = 0.4f`; new `inline float proximity::stop_distance(const Geometry& g, float speed_mps)` returning `std::max(g.stop_min_m, g.stop_base_m + speed_mps * g.reaction_s)`. `blocks()` uses `stop_distance(g, speed)`.

- [ ] **Step 1: Write the failing tests**

```cpp
TEST(ProximityGuard, StopDistanceNeverBelowTodayAndGrowsWithSpeed) {
    EXPECT_FLOAT_EQ(proximity::stop_distance(kGeometry, 0.0f), 0.25f);
    EXPECT_FLOAT_EQ(proximity::stop_distance(kGeometry, 0.10f), 0.25f);
    EXPECT_NEAR(proximity::stop_distance(kGeometry, 0.35f), 0.29f, 1e-4f);
}

TEST(ProximityGuard, FastMotionStopsEarlier) {
    const Scan gap27 = scan_with_point(0.273f + 0.27f, 0.0f);
    EXPECT_FALSE(proximity::blocks(gap27, {0.10f, 0, 0}, kGeometry));
    EXPECT_TRUE(proximity::blocks(gap27, {0.35f, 0, 0}, kGeometry));
}
```

- [ ] **Step 2: Run to verify they fail**

Run: `pio test -e native -f test_proximity_guard`
Expected: compile error, `stop_distance` not declared.

- [ ] **Step 3: Implement** the members and `stop_distance()` above; update the `keep_radius_m` comment to say it must exceed `stop_distance` at 0.35 m/s (0.29 m).

- [ ] **Step 4: Run the whole native suite**

Run: `pio test -e native` — Expected: all pass (existing `test_runtime_controller` proximity tests unchanged). Then `pio run -e s3_serial` — Expected: SUCCESS.

- [ ] **Step 5: Commit**

```bash
git commit -am "fix(firmware): grow the proximity stop distance with speed"
```

### Task 3: Collision monitor stop zone

**Files:**
- Modify: `ros2_ws/src/vehicle_navigation/config/nav2_mecanum.yaml:374` (collision_monitor)
- Modify: `ros2_ws/src/vehicle_navigation/launch/navigation.launch.py`
- Test: `ros2_ws/src/vehicle_navigation/test/test_use_sim_time.py`

**Interfaces:**
- Produces: `_stop_polygon(params: dict[str, float], margin: float = 0.05) -> str` in `navigation.launch.py`, same string format as `_format_footprint` with each half-extent + margin. `_nav2_param_rewrites` adds key `collision_monitor.ros__parameters.PolygonStop.points`.

- [ ] **Step 1: Write the failing test** (extend `test_real_navigation_rewrites_geometry_and_command_limits`)

```python
    assert monitor['polygons'] == ['PolygonStop', 'FootprintApproach']
    stop = monitor['PolygonStop']
    assert stop['action_type'] == 'stop'
    assert stop['min_points'] == 3
    assert yaml.safe_load(stop['points']) == pytest.approx([
        [0.323, 0.211], [0.323, -0.211], [-0.323, -0.211], [-0.323, 0.211],
    ])
```

- [ ] **Step 2: Run to verify it fails**

Run: `cd ros2_ws && colcon test --packages-select vehicle_navigation --pytest-args -k real_navigation && colcon test-result --verbose`
Expected: FAIL, `polygons` is `['FootprintApproach']`.

- [ ] **Step 3: Implement.** YAML: `polygons: ["PolygonStop", "FootprintApproach"]` and a `PolygonStop` block (`type: polygon`, `action_type: stop`, `min_points: 3`, `visualize: false`, `enabled: true`, placeholder `points` for the sim footprint). Launch: add `_stop_polygon` and the rewrite.

- [ ] **Step 4: Run the package tests**

Run: `colcon test --packages-select vehicle_navigation && colcon test-result --verbose` — Expected: all pass. Then `bash scripts/test/acceptance_headless.sh` — Expected: PASS (robot still reaches goals; stop zone does not trigger on its own body).

- [ ] **Step 5: Commit**

```bash
git commit -am "feat(nav): add a collision monitor stop zone 5 cm outside the footprint"
```

### Task 4: Localization guard refuses new goals and tolerates a fresh initial pose

**Files:**
- Modify: `ros2_ws/src/vehicle_localization/scripts/localization_policy.py`
- Modify: `ros2_ws/src/vehicle_localization/scripts/localization_guard.py`
- Test: `ros2_ws/src/vehicle_localization/test/test_localization_policy.py`

**Interfaces:**
- Produces on `LocalizationPolicy`: constructor gains `grace_s: float = 10.0`; `on_initial_pose(now: float) -> None` (clears `lost`, resets the timer, starts a grace window); `update()` does not trip during the grace window, and the window ends at `now >= start + grace_s` or at the first confident pose; `should_cancel(goal_active: bool) -> bool` returns `goal_active and self.lost`.
- Guard node: subscribes `/initialpose` (`PoseWithCovarianceStamped`) → `on_initial_pose`; subscribes `<action>/_action/status` (`action_msgs/msg/GoalStatusArray`); for each status `STATUS_ACCEPTED` or `STATUS_EXECUTING` whose goal id it has not cancelled yet, if `should_cancel(True)`, send a `CancelGoal` request carrying that `goal_info`. Keep the cancelled-id set bounded (drop ids no longer in the status array).

- [ ] **Step 1: Write the failing tests**

```python
def test_initial_pose_grace_ignores_rviz_default_covariance():
    policy = LocalizationPolicy()
    policy.on_initial_pose(0.0)
    assert not policy.update(0.0, cov(xy_var=0.25))   # RViz default, std 0.71 m
    assert not policy.update(5.0, cov(xy_var=0.25))
    assert not policy.lost


def test_grace_ends_at_first_confident_pose():
    policy = LocalizationPolicy()
    policy.on_initial_pose(0.0)
    policy.update(1.0, cov())                          # converged: grace over
    policy.update(2.0, cov(xy_var=0.25))
    assert policy.update(3.0, cov(xy_var=0.25))


def test_grace_expires_after_grace_s():
    policy = LocalizationPolicy(grace_s=10.0)
    policy.on_initial_pose(0.0)
    policy.update(10.0, cov(xy_var=0.25))
    assert policy.update(11.0, cov(xy_var=0.25))


def test_initial_pose_clears_lost():
    policy = LocalizationPolicy()
    policy.update(0.0, cov(xy_var=0.2)); policy.update(1.0, cov(xy_var=0.2))
    assert policy.lost
    policy.on_initial_pose(2.0)
    assert not policy.lost


def test_new_goal_is_refused_only_while_lost():
    policy = LocalizationPolicy()
    assert not policy.should_cancel(True)
    policy.update(0.0, cov(xy_var=0.2)); policy.update(1.0, cov(xy_var=0.2))
    assert policy.should_cancel(True)
    assert not policy.should_cancel(False)
```

- [ ] **Step 2: Run to verify they fail**

Run: `cd ros2_ws/src/vehicle_localization && python3 -m pytest -q test/test_localization_policy.py`
Expected: FAIL, `on_initial_pose` / `should_cancel` missing.

- [ ] **Step 3: Implement** the policy methods, then the node wiring above. Update the module docstring to describe exactly this behavior. `/localization_guard/state` JSON gains `"grace": bool`.

- [ ] **Step 4: Run tests**

Run: `python3 -m pytest -q test/test_localization_policy.py` — Expected: all pass. Then `cd ros2_ws && colcon test --packages-select vehicle_localization && colcon test-result --verbose` — Expected: pass (lint included).

- [ ] **Step 5: Commit**

```bash
git commit -am "fix(localization): refuse goals while lost and allow a fresh initial pose to converge"
```

### Task 5: Drive-bridge odometry stamp and covariance

**Files:**
- Modify: `ros2_ws/src/vehicle_robot_link/vehicle_robot_link/session.py`
- Modify: `ros2_ws/src/vehicle_robot_link/vehicle_robot_link/drive_bridge.py:101-121`
- Test: `ros2_ws/src/vehicle_robot_link/test/test_session.py`

**Interfaces:**
- Produces: `DriveSession.latency_s() -> float` — median of the RTT samples in the metrics window divided by 2, in seconds; `0.0` when there are none.
- `drive_bridge` stamps odometry with `now - Duration(seconds=self._link.latency_s())` and fills `pose.covariance` / `twist.covariance` with diagonal variances `(0.05, 0.05, 0.1)` / `(0.1, 0.1, 0.2)` on indices 0, 7, 35 (same values as `vehicle_lidar` `odom_node`; define them as module constants `POSE_VARIANCES`, `TWIST_VARIANCES`, do not import `vehicle_lidar`).

- [ ] **Step 1: Write the failing tests**

```python
def test_latency_is_zero_without_rtt_samples(robot):
    robot.start()
    assert robot.link.latency_s() == 0.0


def test_latency_is_half_the_median_rtt(robot):
    robot.start()
    for step in range(1, 4):
        robot.now = step * PERIOD
        robot.link.tick()
        sent = robot.read(Kind.CMD).seq
        robot.now += 0.04                         # echo arrives 40 ms later
        robot.state(flags=3, last_cmd=sent)
        robot.link.tick()
        robot.read(Kind.CMD)                      # drain this tick's CMD
    assert robot.link.latency_s() == pytest.approx(0.02, abs=1e-3)
```

- [ ] **Step 2: Run to verify they fail**

Run: `cd ros2_ws/src/vehicle_robot_link && python3 -m pytest -q test/test_session.py -k latency`
Expected: FAIL, no attribute `latency_s`.

- [ ] **Step 3: Implement** `latency_s()` (prune the window like `status()` does, `statistics.median`), then the bridge stamp and covariance.

- [ ] **Step 4: Run tests**

Run: `python3 -m pytest -q test/test_session.py` then `cd ros2_ws && colcon test --packages-select vehicle_robot_link && colcon test-result --verbose`
Expected: all pass.

- [ ] **Step 5: Commit**

```bash
git commit -am "fix(robot-link): stamp drive odometry by link latency and publish covariance"
```

### Task 6: Map tab navigation

**Files:**
- Modify: `dashboard/src/app/navigation.ts`, `dashboard/src/app/navigation.test.ts`
- Modify: `dashboard/src/components/Icon.tsx`
- Modify: `dashboard/src/app/App.tsx:16-27`
- Create: `dashboard/src/pages/MapPage.tsx` (stub in this task: `export function MapPage(props: PageProps)` rendering `<div className="page map-page"><MapLocationCard {...mapProps} /></div>`; Task 7 fills it)

**Interfaces:**
- Produces: `PageKey` includes `"map"`; `NAV_ITEMS` order `overview, map, details, lidar, settings`; `IconName` includes `"map"` (pin path `M12 21s-6-5.33-6-10a6 6 0 0 1 12 0c0 4.67-6 10-6 10z M12 9a2 2 0 1 0 0 4 2 2 0 0 0 0-4z`); `PageContent` routes `"map"` to `MapPage`.

- [ ] **Step 1: Update the failing test**

```ts
it("offers exactly five destinations", () => {
  expect(NAV_ITEMS.map((item) => item.key)).toEqual([
    "overview", "map", "details", "lidar", "settings",
  ]);
});
```

- [ ] **Step 2: Run** `cd dashboard && npx vitest run src/app/navigation.test.ts` — Expected: FAIL.
- [ ] **Step 3: Implement** the nav item `{ key: "map", label: "Map", icon: "map" }`, the icon, the route and the stub page.
- [ ] **Step 4: Run** `npx vitest run && npm run lint && npx tsc -b` — Expected: all pass.
- [ ] **Step 5: Commit** `git commit -am "feat(dashboard): add a Map tab"`

### Task 7: Map page with the drive controls beside the map (layout A)

**Files:**
- Modify: `dashboard/src/components/DrivePanel.tsx`
- Modify: `dashboard/src/pages/MapPage.tsx`
- Create: `dashboard/src/pages/MapPage.test.tsx`
- Create: `dashboard/src/styles/pages/map.css` (import it where `overview.css` is imported)
- Modify: `dashboard/src/components/DrivePanel.test.tsx`, `DrivePanel.interaction.test.tsx` (only selectors that change)
- Modify: `dashboard/src/components/RosMapCanvas.tsx:603-625` and the `.legend-lidar` style (legend tweak)

**Interfaces:**
- Consumes: `MapPage` from Task 6.
- Produces: `DrivePanel` gains optional `tools?: ReactNode`, rendered at the bottom of the control column. `DrivePanel` returns `<div className="map-layout"><div className="map-layout-map">{MapLocationCard}</div><div className="map-layout-controls">{drive section}{tools}</div></div>`; the drive section keeps its existing content and order (header with **Stop** first). The map is the same `MapLocationCard` as today: in Auto with `home`, `goal`, `onPickGoal`, `goalControls`; in Manual with `home` only.
- Produces: `export function stopMessage(reason: string | undefined): string | undefined` from `DrivePanel.tsx` (used by Task 8).
- `MapPage({ source, mode, telemetry, connection, theme, lidarMotor, onLidarMotor, onSaveMap, driveState, onDriveCommand }: PageProps)`: robot session (`source === "ros2" && mode === "robot" && onDriveCommand`) renders `DrivePanel` with `tools` = `SaveMapButton` (if `onSaveMap`) + `LidarMotorControl` (if `lidarMotor && onLidarMotor`); otherwise renders `MapLocationCard` alone (plus `LidarMotorControl` when available).

- [ ] **Step 1: Write the failing tests** in `MapPage.test.tsx` (render with `renderToStaticMarkup` like `OverviewPage.test.tsx`)

```tsx
it("puts Stop before the mode switch and the map beside the controls", () => {
  const markup = renderRobot();
  expect(markup).toContain("map-layout-map");
  expect(markup).toContain("map-layout-controls");
  expect(markup.indexOf(">Stop<")).toBeLessThan(markup.indexOf('aria-label="Drive mode"'));
  expect(markup).toMatch(/<button[^>]*>Save map<\/button>/);
});

it("shows only the map in simulation", () => {
  const markup = render("ros2", "simulation");
  expect(markup).toContain("map-panel");
  expect(markup).not.toContain("Robot drive");
  expect(markup).not.toContain("Save map");
});
```

Add to `DrivePanel.interaction.test.tsx`: unmounting the panel while a hold is active sends a zero drive command (assert the last `onCommand` call is the stop/zero command the hold uses on release).

- [ ] **Step 2: Run** `npx vitest run src/pages/MapPage.test.tsx src/components` — Expected: FAIL.
- [ ] **Step 3: Implement** the layout and `MapPage`. CSS in `map.css`: `.map-layout` grid `minmax(0, 1fr) 280px`, gap from tokens; under 760 px a single column with `.map-layout-controls` first-child `.drive-panel-header` `position: sticky; top: 0`. Move the `.overview-drive` map sizing rules from `overview.css` to `map.css` under `.map-page`. Legend: label "LiDAR scan (live)", `.legend-lidar` gets `border-radius: 50%`. Add a cleanup in `DrivePanel` (`useEffect(() => () => hold.current?.release(), [])`) if the existing hold attachment does not already release on unmount.
- [ ] **Step 4: Run** `npx vitest run && npm run lint && npm run build` — Expected: all pass. Take desktop and 390 px screenshots of the Map tab (`npm run dev`) for the PR.
- [ ] **Step 5: Commit** `git commit -am "feat(dashboard): drive the robot from the Map tab with controls beside the map"`

### Task 8: Overview becomes status-only

**Files:**
- Modify: `dashboard/src/pages/OverviewPage.tsx`, `dashboard/src/pages/OverviewPage.test.tsx`
- Create: `dashboard/src/components/DriveStatusLine.tsx`

**Interfaces:**
- Consumes: `stopMessage` from Task 7, `DriveState` from `lib/robotDrive.ts`.
- Produces: `DriveStatusLine({ driveState, onOpenMap }: { driveState: DriveState | null; onOpenMap?: () => void })` — one row: "Link lost" or "Armed"/"Disarmed", "Manual"/"Auto", "Returning home" when `returning_home`, and `stopMessage(stop_reason) ?? stop_reason` when the reason is not `none`; an "Open Map" button when `onOpenMap` is given. `PageProps` gains optional `onOpenMap?: () => void`, wired in `App.tsx` to `selectPage("map")`.

- [ ] **Step 1: Update the failing tests** in `OverviewPage.test.tsx`: the first test now expects `not.toContain("map-panel")`; the robot-session test expects `not.toContain("Save map")`, `not.toContain("Robot drive")`, `toContain("Link lost")`, `toContain("Open Map")`; the LiDAR motor tests move to `MapPage.test.tsx` (Overview `not.toContain("Start LiDAR")`). Add:

```tsx
it("explains the last stop in plain words", () => {
  const markup = renderToStaticMarkup(
    <DriveStatusLine driveState={{ ...LINKED_ARMED, stop_reason: "proximity_stop" }} />,
  );
  expect(markup).toContain("Obstacle too close");
});
```

- [ ] **Step 2: Run** `npx vitest run src/pages/OverviewPage.test.tsx` — Expected: FAIL.
- [ ] **Step 3: Implement.** `OverviewPage` renders `RobotTwinPanel`, `DriveStatusLine` (robot sessions only) and `MotionStrip`; no map, DrivePanel, SaveMapButton or LidarMotorControl.
- [ ] **Step 4: Run** `npx vitest run && npm run lint && npm run build` — Expected: all pass.
- [ ] **Step 5: Commit** `git commit -am "feat(dashboard): make Overview a status-only page"`

### Task 9: Documentation

**Files:**
- Modify: `docs/hardware/drive-tuning.md`, `ros2_ws/src/vehicle_bringup/README.md`, `dashboard/README.md` (if it describes Overview driving)

- [ ] **Step 1:** Replace the 0.10 m/s / 0.30 rad/s envelope with 0.35 m/s / 1.20 rad/s in active docs (`grep -rn "0.10 m/s\|0.30 rad" docs/hardware ros2_ws/src --include=*.md`). Leave `docs/superpowers/` history untouched.
- [ ] **Step 2:** In `drive-tuning.md` add the bench check: drive at a box at 0.35 m/s, record the stopping gap, compare to `stop_distance` 0.29 m; and note the proximity stop now uses the mount yaw.
- [ ] **Step 3:** Document the Map tab (drive controls) vs Overview (status) wherever the dashboard usage is described.
- [ ] **Step 4: Commit** `git commit -am "docs: describe the Map tab and the 0.35 m/s envelope"`

## Final validation (owner, on hardware)

- `pio run -e s3_serial` and flash; firmware and `drive_bridge` together.
- STOP from the Map tab while moving in Manual and Auto.
- Short Auto goal on the saved map; goal right after an RViz pose estimate is not cancelled.
- Proximity stop at 0.35 m/s against a box; record the gap.

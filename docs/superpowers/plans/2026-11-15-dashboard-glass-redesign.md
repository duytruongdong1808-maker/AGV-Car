# Dashboard Glass Redesign Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Give the dashboard a glass look and a calmer layout whose Overview answers "is the robot OK, and what is not?" first and "how is it driving?" second.

**Architecture:** The look is a token change: `tokens.css` gains glass and backdrop tokens, the shared `.panel` / sidebar / status bar become glass surfaces, and continuously painted areas (map, 3D, camera, radar iframe) stay near-solid. The layout change rests on one pure view-model, `buildHealthPanel`, which feeds both the Overview health column and the single status pill in the header. Telemetry and Hardware pages merge into one Details page.

**Tech Stack:** React 19, Vite 7, TypeScript 5.9, plain CSS with custom properties, Vitest with `renderToStaticMarkup`.

**Spec:** `docs/superpowers/specs/2026-11-15-dashboard-glass-redesign-design.md` (Vietnamese). Read it before starting; `[đã chốt]` items are user decisions.

## Global Constraints

- Change only files under `dashboard/src`. No edits to the ROS gateway, firmware, `package.json`, Vite or TypeScript config.
- No new dependencies. Glass is plain CSS (`backdrop-filter`).
- Do not change `services/`, `hooks/`, or existing functions in `lib/`. New pure functions in `lib/` are allowed with tests.
- Do not change Manual control logic (interlocks, arm/disarm, drive lease, MediaPipe) or anything inside the LiDAR radar iframe.
- UI text stays English. Keep DM Sans and IBM Plex Mono, the `dark | light | system` theme mechanism, and the 1160 / 920 / 720 px breakpoints.
- Text on glass meets 4.5:1 contrast. Keep `:focus-visible` and `prefers-reduced-motion` behaviour.
- No element with `backdrop-filter` may overlap the ROS map canvas, odometry plot, 3D model, camera stage or radar iframe. No nested blur.
- Style: two spaces, double quotes, `PascalCase` components. Conventional Commits with a `dashboard` scope.
- Every task ends with all four passing, run in `dashboard/`: `npm test`, `npm run lint`, `npm run typecheck`, `npm run build`.

## Review Focus

1. **No telemetry yet / connecting:** the health column and pill show a neutral waiting state, never "All OK". (Task 2 test)
2. **Stale or disconnected link with old telemetry still in memory:** the pill and headline report the link problem, not a healthy verdict. (Task 2 test)
3. **Checks not reported (`null`), e.g. older firmware:** counted as "not reported", sorted above passing rows, never shown as healthy. (Task 2 test)
4. **ROS source:** battery reads "-" and there is no PS4 row; velocity present but `command` always null, so the motion strip is labelled measured. (Task 2 and Task 4 tests)
5. **Browser without `backdrop-filter`, or `prefers-reduced-transparency: reduce`:** panels fall back to an opaque surface with readable text. (Task 1 verification step)

## File Structure

| File | Responsibility | Task |
| --- | --- | --- |
| `src/styles/tokens.css` | Glass, backdrop and solid-surface tokens for both themes | 1 |
| `src/styles/base.css`, `components.css`, `layout.css`, `visuals.css` | Apply glass to shared surfaces; solid surfaces for painted areas | 1 |
| `src/lib/healthPanel.ts` (+ test) | Pure view-model for the health column and status pill | 2 |
| `src/layout/StatusBar.tsx` (+ test) | Header with one status pill | 3 |
| `src/lib/motionStrip.ts` (+ test) | Pure numbers for the motion strip | 4 |
| `src/components/HealthPanel.tsx`, `MotionStrip.tsx` | Overview's two new blocks | 4 |
| `src/pages/OverviewPage.tsx` (+ test), `styles/pages/overview.css` | Layout B | 4 |
| `src/pages/DetailsPage.tsx` (+ test), `app/navigation.ts`, `styles/pages/pages.css` | Merged Details page, 5-item nav, Settings polish | 5 |
| `src/styles/pages/control.css`, `lidar.css` | Glass audit for Manual control and LiDAR | 6 |

**Owners:** Tasks 1–4 and 7 are Claude's. Tasks 5 and 6 go to Codex, in parallel, each in its own worktree branched from the commit that ends Task 4. They touch disjoint files; neither may edit a file listed for the other or for Tasks 1–4, except `src/app/App.tsx` (Task 5 only).

---

### Task 1: Glass foundation (Claude)

**Files:**
- Modify: `dashboard/src/styles/tokens.css`, `base.css`, `components.css`, `layout.css`, `visuals.css`

**Interfaces:**
- Produces, in both themes: `--backdrop` (layered page background), `--glass-bg`, `--glass-border`, `--glass-highlight`, `--glass-shadow`, `--glass-blur`, `--surface-solid`. `--radius` becomes `12px`, `--radius-sm` becomes `8px`.
- Produces utility classes `.glass` (the full glass surface) and `.surface-solid` (near-opaque, no blur).
- Existing token names keep their meaning for consumers: `--surface` resolves to the glass fill, `--surface-2` / `--surface-3` become translucent tints for elements nested inside a glass panel (this is how "no nested blur" is enforced), `--bg` stays an opaque base colour. `--good`, `--warn`, `--bad`, `--info`, `--series-*`, `--map-*` keep their names.

- [ ] **Step 1: Record the baseline.** Run the four checks; all pass. Start the dev server and screenshot Overview in dark and light for comparison.
- [ ] **Step 2: Add the tokens to `tokens.css`** for dark (dark base with soft cyan, violet and green light areas) and light (pastel base, white translucent panels).
- [ ] **Step 3: Paint the backdrop** on `body` in `base.css` with `background-attachment: fixed`, keeping `--bg` as the fallback colour.
- [ ] **Step 4: Define `.glass` and `.surface-solid`** in `components.css`; apply the glass surface to `.panel`, `.sidebar`, `.statusbar`, `.notice`.
- [ ] **Step 5: Apply the solid surface** in `visuals.css` to `.map-canvas-viewport`, `.robot-model-canvas`, and the odometry plot container.
- [ ] **Step 6: Add the fallbacks:** `@supports not (backdrop-filter: blur(1px))` and `@media (prefers-reduced-transparency: reduce)` switch `.glass` surfaces to `--surface-solid`.
- [ ] **Step 7: Verify in the browser.** Every page renders in dark and light at 1440 px and 375 px with no horizontal scroll. Use the browser's computed-style inspection to confirm body text against its panel reaches 4.5:1, and that tone colours (good / warn / bad) remain distinguishable on glass. Emulate reduced transparency and confirm panels turn opaque.
- [ ] **Step 8: Run the four checks; all pass. Commit.**

```bash
git add dashboard/src/styles
git commit -m "feat(dashboard): add glass surface tokens and backdrop"
```

---

### Task 2: Health view-model (Claude)

**Files:**
- Create: `dashboard/src/lib/healthPanel.ts`
- Test: `dashboard/src/lib/healthPanel.test.ts`

**Interfaces:**
- Consumes: `evaluateRobotHealth` from `lib/robotHealth.ts`; `OperatorStatusSnapshot`, `OperatorStatusTone` from `lib/operatorStatus.ts`; `formatValue` from `lib/format.ts`; `pretty`, `yesNo` from `components/cards/format.ts`.
- Produces:

```ts
export interface HealthRow {
  key: string;
  label: string;
  value: string;
  tone: OperatorStatusTone;
  group: "link" | "check" | "info";
}

export interface HealthPanelModel {
  tone: OperatorStatusTone; // good | warn | bad | neutral
  headline: string;
  pillLabel: string;
  rows: HealthRow[];
}

export function buildHealthPanel(input: {
  status: OperatorStatusSnapshot;
  telemetry: RobotTelemetry | null;
  connection: ConnectionState;
  source: DataSource;
}): HealthPanelModel;
```

Rules the tests pin:

- **Rows, in order:** two `link` rows (`Link` from `status.connection`, `Data` from `status.freshness`, value = readout label, tone = readout tone); then `check` rows from `evaluateRobotHealth`, stably sorted `ok === false`, then `null`, then `true`; then `info` rows.
- **Check row values** are the strings `DiagnosticsCard.tsx` shows today for the same label, for both sources (e.g. Heartbeat `Alive` / `Lost`, Motor driver `Ready` / `Missing`, ROS Odometry `Live` / `Stale`); `null` renders as `-`.
- **Check row tone:** `true` → `good`, `null` → `neutral`, `false` → `warn`, except Heartbeat `false` → `bad`.
- **Info rows:** `Battery` (`"12.34 V"` with two digits, or `-`), tone `neutral`. `PS4 controller` only when `source === "esp32"`: `Connected` when `ps4Connected === true`, else `No input` when `ps4ReceiverReady === true`, `Unavailable` when it is `false`, otherwise `-`.
- **Waiting** (`telemetry === null` or `connection === "connecting"`): tone `neutral`, headline `Waiting for data`, pillLabel `Waiting for data`, no `check` rows.
- **Link problem** takes precedence over checks: `disconnected` → tone `bad`, headline and pillLabel `Disconnected`; `stale`, or `status.freshness.tone !== "good"` while connected → tone `warn`, headline and pillLabel `Data stale`.
- **Otherwise** with `F` failing and `U` unreported of `N` checks: `F > 0` → headline `${F} of ${N} need attention`, pillLabel `${F} need attention`, tone `bad` if any row is `bad` else `warn`; `F === 0 && U > 0` → `${U} of ${N} not reported`, pillLabel `${U} not reported`, tone `warn`; all pass → headline `All systems OK`, pillLabel `All OK`, tone `good`.

- [ ] **Step 1: Write the failing tests** in `healthPanel.test.ts`. Build telemetry fixtures as partial objects cast to `RobotTelemetry` (the pattern in `HardwareResourcesCard.test.tsx`) and status via `buildOperatorStatus`.

```ts
it("reports waiting, never healthy, before the first snapshot", () => {
  const model = build({ telemetry: null, connection: "connecting" });
  expect(model.tone).toBe("neutral");
  expect(model.pillLabel).toBe("Waiting for data");
  expect(model.rows.filter((row) => row.group === "check")).toEqual([]);
});

it("puts failing checks first and counts them", () => {
  const model = build({ telemetry: esp32({ imuReady: false, gyroSampleValid: false }) });
  expect(model.headline).toBe("2 of 10 need attention");
  expect(model.pillLabel).toBe("2 need attention");
  expect(model.tone).toBe("warn");
  const checks = model.rows.filter((row) => row.group === "check");
  expect(checks.slice(0, 2).map((row) => row.label)).toEqual(["IMU", "Gyro sample"]);
  expect(model.rows.slice(0, 2).map((row) => row.label)).toEqual(["Link", "Data"]);
});

it("is bad when the heartbeat is lost", () => {
  expect(build({ telemetry: esp32({ heartbeatAlive: false }) }).tone).toBe("bad");
});

it("counts unreported checks and sorts them above passing ones", () => {
  const model = build({ telemetry: esp32({ imuReady: null }) });
  expect(model.headline).toBe("1 of 10 not reported");
  expect(model.rows.filter((row) => row.group === "check")[0]?.label).toBe("IMU");
});

it("reports all OK only when every check passes on a fresh link", () => {
  const model = build({ telemetry: esp32({}) });
  expect(model).toMatchObject({ tone: "good", headline: "All systems OK", pillLabel: "All OK" });
});

it("lets a link problem override a healthy snapshot", () => {
  expect(build({ telemetry: esp32({}), connection: "disconnected" }))
    .toMatchObject({ tone: "bad", pillLabel: "Disconnected" });
  expect(build({ telemetry: esp32({}), connection: "stale" }))
    .toMatchObject({ tone: "warn", pillLabel: "Data stale" });
});

it("keeps battery and PS4 controller for ESP32 and omits PS4 for ROS", () => {
  const esp = build({ telemetry: esp32({}, { batteryV: 12.345, ps4Connected: true }) });
  expect(esp.rows.find((row) => row.label === "Battery")?.value).toBe("12.35 V");
  expect(esp.rows.find((row) => row.label === "PS4 controller")?.value).toBe("Connected");
  const ros = build({ telemetry: ros2AllHealthy(), source: "ros2" });
  expect(ros.rows.some((row) => row.label === "PS4 controller")).toBe(false);
  expect(ros.rows.filter((row) => row.group === "check")).toHaveLength(5);
});
```

- [ ] **Step 2: Run `npx vitest run src/lib/healthPanel.test.ts`.** Expected: FAIL, module not found.
- [ ] **Step 3: Implement `buildHealthPanel`** in `healthPanel.ts`. Keep the label → value mapping as data in this file; do not import from `DiagnosticsCard.tsx`.
- [ ] **Step 4: Run the test file.** Expected: PASS.
- [ ] **Step 5: Run the four checks; commit.**

```bash
git add dashboard/src/lib/healthPanel.ts dashboard/src/lib/healthPanel.test.ts
git commit -m "feat(dashboard): add health panel view-model"
```

---

### Task 3: Status bar with one pill (Claude)

**Files:**
- Modify: `dashboard/src/layout/StatusBar.tsx`, `dashboard/src/app/App.tsx`, `dashboard/src/pages/types.ts`, `dashboard/src/styles/layout.css`
- Test: `dashboard/src/layout/StatusBar.test.tsx`

**Interfaces:**
- Consumes: `HealthPanelModel` from Task 2.
- Produces: `StatusBar` props become `{ page: NavItem; health: HealthPanelModel; lidarPage: boolean; theme: ThemePreference; menuOpen: boolean; onMenu: () => void; onThemeCycle: () => void; onShowOverview: () => void }` (the `status` prop is removed).
- Produces: `PageProps` gains `health: HealthPanelModel`. `App.tsx` calls `buildHealthPanel` once per render and passes the result to `StatusBar` and to pages.

- [ ] **Step 1: Write the failing test.**

```tsx
it("shows one pill carrying the health label and tone", () => {
  const markup = render({ health: { tone: "warn", headline: "2 of 10 need attention", pillLabel: "2 need attention", rows: [] } });
  expect(markup).toContain("2 need attention");
  expect(markup).toContain("tone-warn");
  expect(markup.match(/class="readout/g) ?? []).toHaveLength(1);
});

it("keeps the neutral LiDAR notice on the LiDAR page", () => {
  const markup = render({ lidarPage: true });
  expect(markup).toContain("Status shown in radar");
  expect(markup).toContain("tone-neutral");
});
```

- [ ] **Step 2: Run it.** Expected: FAIL (five readouts rendered; `health` prop unknown).
- [ ] **Step 3: Replace the five readouts with one pill.** The pill is a `<button>` that calls `onShowOverview`, shows `health.pillLabel`, carries `tone-${health.tone}`, and exposes `health.headline` in `title` and an `sr-only` span. On the LiDAR page render the existing neutral "LiDAR USB / Status shown in radar" readout instead, not a button. Remove the readout CSS that only the five-up layout used.
- [ ] **Step 4: Wire `App.tsx`:** build the model, pass `health`, and pass `onShowOverview={() => selectPage("overview")}`.
- [ ] **Step 5: Run the test, then the four checks. Verify in the browser** at 1440 and 375 px that the header is one row and the pill navigates to Overview. Commit.

```bash
git add dashboard/src/layout dashboard/src/app/App.tsx dashboard/src/pages/types.ts dashboard/src/styles/layout.css
git commit -m "feat(dashboard): collapse status bar into one health pill"
```

---

### Task 4: Overview layout B (Claude)

**Files:**
- Create: `dashboard/src/lib/motionStrip.ts`, `dashboard/src/components/HealthPanel.tsx`, `dashboard/src/components/MotionStrip.tsx`, `dashboard/src/styles/pages/overview.css`
- Modify: `dashboard/src/pages/OverviewPage.tsx`, `dashboard/src/styles/index.css` (import), `dashboard/src/styles/pages/pages.css` (remove the Overview block only)
- Test: `dashboard/src/lib/motionStrip.test.ts`, `dashboard/src/pages/OverviewPage.test.tsx`

**Interfaces:**
- Consumes: `HealthPanelModel` (Task 2), `PageProps.health` (Task 3), `motionDisplayState` and `MotionType` from `lib/format.ts`.
- Produces:

```ts
export interface MotionStripModel {
  label: string;               // from motionDisplayState
  motionType: MotionType | null; // null when there is no motion sample
  speedMps: number | null;     // hypot(vx, vy) of telemetry.velocity
  headingDeg: number | null;   // telemetry.pose.yaw converted from radians
  turnRadS: number | null;     // telemetry.velocity.wz
}
export function buildMotionStrip(
  telemetry: RobotTelemetry | null,
  source: DataSource,
): MotionStripModel;
```

- `HealthPanel({ health }: { health: HealthPanelModel })` and `MotionStrip({ source, telemetry })`.
- The motion label follows `MotionCard.tsx`: use `telemetry.command` when present (type `commanded`), else `telemetry.velocity` (type `measured`). The three numbers always come from measured `velocity` and `pose`.

- [ ] **Step 1: Write the failing `motionStrip` tests.**

```ts
it("derives speed, heading and turn from measured data", () => {
  const model = buildMotionStrip(
    { velocity: { vx: 0.3, vy: 0.4, wz: -0.2 }, pose: { x: 0, y: 0, yaw: Math.PI / 2 }, command: null } as RobotTelemetry,
    "ros2",
  );
  expect(model.speedMps).toBeCloseTo(0.5);
  expect(model.headingDeg).toBeCloseTo(90);
  expect(model.turnRadS).toBe(-0.2);
  expect(model.motionType).toBe("measured");
});

it("returns nulls and a waiting label without telemetry", () => {
  expect(buildMotionStrip(null, "esp32")).toEqual({
    label: "Waiting for motion data", motionType: null, speedMps: null, headingDeg: null, turnRadS: null,
  });
});

it("labels from the command but measures from velocity", () => {
  const model = buildMotionStrip(
    { command: { vx: 0.2, vy: 0, wz: 0 }, velocity: { vx: 0, vy: 0, wz: 0 }, pose: null } as RobotTelemetry,
    "esp32",
  );
  expect(model.motionType).toBe("commanded");
  expect(model.speedMps).toBe(0);
  expect(model.headingDeg).toBeNull();
});
```

- [ ] **Step 2: Run them (FAIL), implement `buildMotionStrip`, run them (PASS).**
- [ ] **Step 3: Write the failing page test.**

```tsx
it("shows health, map and motion and nothing else", () => {
  const markup = renderOverview({ health: attentionModel });
  expect(markup).toContain("System health");
  expect(markup).toContain("2 of 10 need attention");
  expect(markup).toContain("map-panel");
  expect(markup).toContain("motion-strip");
  expect(markup).not.toContain("status-grid");
  expect(markup).not.toContain("Body velocity");
  expect(markup).not.toContain("Diagnostics / Alerts");
});

it("renders failing rows before passing rows", () => {
  const markup = renderOverview({ health: attentionModel });
  expect(markup.indexOf("IMU")).toBeLessThan(markup.indexOf("Heartbeat"));
});
```

- [ ] **Step 4: Build `HealthPanel`** as a `Panel` titled `System health`: the headline with `role="status"` and `tone-${health.tone}`, then rows as a `DataList`. Rows whose tone is `good` get a class that dims them. The `info` group sits below a divider.
- [ ] **Step 5: Build `MotionStrip`** (class `motion-strip`, a glass surface): the motion label with a `commanded` / `measured` tag, then Speed (`m/s`, 2 digits), Heading (`°`, 0 digits), Turn (`rad/s`, 2 digits), formatted with `formatValue`.
- [ ] **Step 6: Rewrite `OverviewPage`** as two columns: `HealthPanel` on the left; on the right `MapLocationCard` above `MotionStrip`. Layout in `overview.css`: left column `minmax(260px, 320px)`, right column `minmax(0, 1fr)`; the map panel fills the remaining viewport height at ≥ 1160 px so the page does not scroll at 1440 × 900. Below 920 px stack in the order health, map, motion strip.
- [ ] **Step 7: Run the tests and the four checks. Verify in the browser** in both themes at 375 / 768 / 1024 / 1440 px: no horizontal scroll, map pan / zoom / Fit / Center / LiDAR toggle still work, the strip does not overlap the map canvas. Commit.

```bash
git add dashboard/src
git commit -m "feat(dashboard): rebuild overview around health and motion"
```

---

### Task 5: Details page, 5-item navigation, cleanup (Codex)

**Files:**
- Create: `dashboard/src/pages/DetailsPage.tsx`, `dashboard/src/pages/DetailsPage.test.tsx`, `dashboard/src/app/navigation.test.ts`
- Modify: `dashboard/src/app/navigation.ts`, `dashboard/src/app/App.tsx`, `dashboard/src/styles/pages/pages.css`, `dashboard/src/styles/components.css` (deletions only), `dashboard/src/components/cards/index.ts`
- Delete: `dashboard/src/pages/TelemetryPage.tsx`, `HardwarePage.tsx`, `dashboard/src/components/cards/StatusCards.tsx`, `DiagnosticsCard.tsx`, `dashboard/src/components/ui/StatusTile.tsx` if nothing else imports it

**Interfaces:**
- Consumes: `PageProps` (with `health`, unused here), the card components exported from `components/cards`.
- Produces: `PageKey = "overview" | "control" | "details" | "lidar" | "settings"`; the Details nav item `{ key: "details", label: "Details", icon: "telemetry", description: "Motion readings, pose, trends, sensors, drive hardware and ESP32 resources." }`; `DetailsPage(props: PageProps)`.

- [ ] **Step 1: Write the failing tests.**

```ts
it("offers exactly five destinations", () => {
  expect(NAV_ITEMS.map((item) => item.key)).toEqual(["overview", "control", "details", "lidar", "settings"]);
});
```

```tsx
it("groups every remaining card under Motion and Hardware, once each", () => {
  const markup = renderDetails();
  expect(markup.indexOf(">Motion<")).toBeLessThan(markup.indexOf(">Hardware<"));
  for (const cls of ["motion-panel", "telemetry-panel", "command-panel", "trend-panel"]) {
    expect(markup.split(cls).length - 1).toBeGreaterThanOrEqual(1);
  }
  expect(markup).toContain("Hardware Resources");
  expect(markup).not.toContain("status-grid");
  expect(markup).not.toContain("Diagnostics / Alerts");
});
```

- [ ] **Step 2: Run them.** Expected: FAIL.
- [ ] **Step 3: Update `navigation.ts` and the `PageContent` switch in `App.tsx`.**
- [ ] **Step 4: Build `DetailsPage`** with two `<section>`s, each with an `<h2>` group heading. Motion: `MotionCard`, `TelemetryCard`, `CommandCard`, `SpeedTrendCard`, `PoseDetailCard`. Hardware: `ImuCard`, `MotorDutyCard`, `EncoderCard`, `HardwareResourcesCard`. Two-column grid at ≥ 920 px, one column below; the 3D model panel keeps a solid surface.
- [ ] **Step 5: Delete the two old pages, `StatusCards`, `DiagnosticsCard`, and their CSS** (`.status-grid`, `.diagnostics-*`, `.telemetry-readings`, `.hardware-grid`, and `.status-tile*` if `StatusTile` goes). Before each deletion run a repo-wide search for the name and confirm no remaining reference. Do not delete `OdometryCard`.
- [ ] **Step 6: Settings page:** confirm it reads correctly on glass; replace any hard-coded colour or radius in its `pages.css` block with tokens. No layout or copy change.
- [ ] **Step 7: Run the four checks. Verify in the browser** in both themes at 375 and 1440 px that Details shows every card and the sidebar lists five items. Commit.

```bash
git add -A dashboard/src
git commit -m "feat(dashboard): merge telemetry and hardware into details page"
```

---

### Task 6: Glass audit for Manual control and LiDAR (Codex)

**Files:**
- Modify: `dashboard/src/styles/pages/control.css`, `dashboard/src/styles/pages/lidar.css`
- Modify only if a class rename is unavoidable: `dashboard/src/components/GestureControlPanel.tsx`, `dashboard/src/pages/LidarPage.tsx` (class names only, no logic, no copy)

**Interfaces:**
- Consumes: the Task 1 tokens and the `.glass` / `.surface-solid` classes.
- Produces: nothing other tasks depend on.

- [ ] **Step 1: Baseline.** Run the four checks; note that `LidarPage.test.tsx`, `gestureControl.test.ts` and `manualControlStatus.test.ts` pass.
- [ ] **Step 2: Audit `control.css`.** Replace hard-coded colours, borders and radii with tokens. `.gesture-camera-stage`, `.gesture-video` and any overlay drawn on the camera use `--surface-solid` and no `backdrop-filter`. Elements inside a panel use `--surface-2` / `--surface-3`, never `.glass`.
- [ ] **Step 3: Audit `lidar.css`** the same way. `.lidar-radar-shell`, `.lidar-radar-frame` and `.lidar-radar-placeholder` are solid surfaces.
- [ ] **Step 4: Verify in the browser** in both themes at 375 and 1440 px. Manual control: every interlock row, the mode selector, and the arm / disarm control are present, legible and in the same order as on `main`; warn and bad states are clearly distinguishable. LiDAR: the placeholder, the start instructions, the retry button and the session note render; switching away and back keeps the iframe mounted.
- [ ] **Step 5: Run the four checks. `git diff --stat` shows no `.ts` / `.tsx` logic change.** Commit.

```bash
git add dashboard/src/styles/pages/control.css dashboard/src/styles/pages/lidar.css
git commit -m "style(dashboard): apply glass surfaces to control and lidar pages"
```

---

### Task 7: Integrate and verify (Claude)

- [ ] **Step 1: Review each Codex branch** against its task and the Global Constraints, then merge both into `feat/dashboard-glass-redesign`.
- [ ] **Step 2: Run the four checks on the merged branch.**
- [ ] **Step 3: Field inventory.** List every data field rendered on `main` (from the card components) and confirm each appears exactly once on the branch. Record the table in the PR description.
- [ ] **Step 4: Browser matrix:** five pages × dark / light × 375 / 768 / 1024 / 1440 px. No horizontal scroll, drawer menu works, map interactions work, LiDAR session survives tab changes, pill navigates to Overview.
- [ ] **Step 5: Search `dashboard/src/styles` for `backdrop-filter`** and confirm none applies to, or sits above, a painted surface.
- [ ] **Step 6: Update `dashboard/README.md`** where it names the Telemetry or Hardware pages.
- [ ] **Step 7: State in the PR description** that a run against the real robot and a live ROS gateway was not possible on the development machine and is left to the user.

import { renderToStaticMarkup } from "react-dom/server";
import { expect, it, vi } from "vitest";
import { DrivePanel } from "./DrivePanel";
import { parseDriveState } from "../lib/robotDrive";
import { normalizeRosSnapshot } from "../services/robotTelemetry";
import type { OperatorSessionState } from "../types/telemetry";

const state = {
  version: 2,
  auto_locked: false,
  drive_mode: "manual",
  linked: true,
  armed: true,
  lease_age_ms: 40,
  stop_reason: "",
  rtt_ms_p95: 25,
  loss: 0,
  state_age_s: 0.05,
  boot_id: 1,
  returning_home: false,
  home: { x: 1, y: 2, yaw: 0.5 },
};

function render(
  payload: unknown,
  tools?: React.ReactNode,
  operatorSession: OperatorSessionState | null = {
    clientId: "dashboard:current",
    ownerClientId: "dashboard:current",
    ownerPresent: true,
    handoffPending: false,
    ownsControl: true,
  },
) {
  const telemetry = normalizeRosSnapshot({
    valid: true,
    pose: { x: 0, y: 0, yaw: 0.5 },
    velocity: { vx: 0, vy: 0, wz: 0 },
    map: {
      width: 1,
      height: 1,
      resolution: 1,
      origin: { x: 0, y: 0, yaw: 0 },
      data: [0],
    },
  });
  return renderToStaticMarkup(
    <DrivePanel
      driveState={parseDriveState(payload)}
      onCommand={vi.fn()}
      tools={tools}
      operatorSession={operatorSession}
      mapProps={{
        source: "ros2",
        telemetry,
        connection: "connected",
        theme: "dark",
      }}
    />,
  );
}

it("shows the dashboard as read-only while another client owns control", () => {
  const html = render(state, undefined, {
    clientId: "dashboard:current",
    ownerClientId: "rviz:current",
    ownerPresent: true,
    handoffPending: false,
    ownsControl: false,
  });
  expect(html).toContain("Read-only · another operator owns control");
  expect(html).toContain("Claim control");
  expect(html).toMatch(/<button[^>]*disabled=""[^>]*>Forward/);
});

it("puts Stop before mode selection and the tools after it", () => {
  const html = render(state, <span>Map tool</span>);
  expect(html).toContain('class="map-workspace"');
  expect(html).toContain('class="map-workspace-map"');
  expect(html).toMatch(/<aside[^>]*aria-label="Robot drive"[^>]*>/);
  expect(html).toContain('aria-label="Drive mode"');
  expect(html).toContain("Map tool");
  expect(html.indexOf("drive-stop")).toBeLessThan(
    html.indexOf('aria-label="Drive mode"'),
  );
  expect(html.indexOf("Map tool")).toBeGreaterThan(
    html.indexOf('aria-label="Drive mode"'),
  );
});

it("explains the current stop reason while Auto is PS4 locked", () => {
  const html = render({
    ...state,
    drive_mode: "auto",
    auto_locked: true,
    stop_reason: "proximity_stop",
  });
  expect(html).toContain("PS4 locked - press X to stop");
  expect(html).toContain("Obstacle too close");
});

it("shows Link lost and disables motion controls without drive state", () => {
  const html = render(null);
  expect(html).toContain("Link lost");
  expect(html).toMatch(/<button[^>]*disabled=""[^>]*>Arm<\/button>/);
  expect(html).toMatch(/<button[^>]*disabled=""[^>]*>Stop<\/button>/);
  expect(html).not.toContain("Return home");
});

it("disables the pad when unlinked or disarmed and keeps Stop enabled when linked", () => {
  for (const payload of [
    { ...state, linked: false },
    { ...state, armed: false },
  ]) {
    const html = render(payload);
    expect(html).toMatch(/<button[^>]*disabled=""[^>]*>Forward/);
    expect(html).not.toContain("Click the map to select a Nav2 goal.");
  }
  const html = render({ ...state, armed: false });
  expect(html).toMatch(/<button(?:(?!disabled)[^>])*>Stop<\/button>/);
  expect(html).toMatch(/<button(?:(?!disabled)[^>])*>Arm<\/button>/);
});

it("allows goal selection and shows the home legend on a live armed map", () => {
  const html = render({ ...state, drive_mode: "auto", auto_locked: true });
  expect(html).toContain("Click the map to select a Nav2 goal.");
  expect(html).toContain("can-pick-goal");
  expect(html).toContain("H · Home");
  expect(html).not.toContain("Confirm goal");
});

it("shows the returning-home banner with Stop and Cancel return home", () => {
  const html = render({
    ...state,
    returning_home: true,
    drive_mode: "auto",
    auto_locked: true,
  });
  expect(html).toContain("Returning home");
  expect(html).toMatch(/<button(?:(?!disabled)[^>])*>Stop<\/button>/);
  expect(html).toMatch(
    /<button(?:(?!disabled)[^>])*>Cancel return home<\/button>/,
  );
  expect(html).not.toContain("Hold to drive");
});

it("keeps map goal picking and Auto actions out of Manual", () => {
  const html = render(state);
  expect(html).toContain("Hold to drive");
  expect(html).not.toContain("can-pick-goal");
  expect(html).not.toContain("Confirm goal");
  expect(html).not.toContain("Cancel navigation");
});

it("shows contract-derived PS4 messages", () => {
  expect(render({ ...state, stop_reason: "ps4_estop" })).toContain(
    "Stopped by PS4 X",
  );
  expect(render({ ...state, stop_reason: "ps4_takeover" })).toContain(
    "PS4 took over",
  );
  expect(render({ ...state, drive_mode: "auto", auto_locked: true })).toContain(
    "PS4 locked - press X to stop",
  );
});

it("explains an odometry fault and how to resume Auto", () => {
  const html = render({ ...state, armed: false, stop_reason: "odom_fault" });
  expect(html).toContain(
    "Stopped: IMU/odometry fault — check sensors, re-arm to continue",
  );
  expect(html).not.toContain("<p>odom_fault</p>");
});

it("explains battery and onboard proximity stops", () => {
  const low = render({ ...state, armed: false, stop_reason: "battery_low" });
  expect(low).toContain("Battery low");
  expect(low).not.toContain("<p>battery_low</p>");
  const near = render({ ...state, stop_reason: "proximity_stop" });
  expect(near).toContain("Obstacle too close");
  expect(near).not.toContain("<p>proximity_stop</p>");
});

it("disables Auto unless linked, armed and not returning home", () => {
  for (const fields of [
    { linked: false },
    { armed: false },
    { returning_home: true },
  ]) {
    expect(render({ ...state, ...fields })).toMatch(
      /<button[^>]*disabled=""[^>]*>Auto<\/button>/,
    );
  }
});

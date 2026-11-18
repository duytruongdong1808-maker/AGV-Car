import { renderToStaticMarkup } from "react-dom/server";
import { expect, it, vi } from "vitest";
import { DrivePanel } from "./DrivePanel";
import { parseDriveState } from "../lib/robotDrive";
import { normalizeRosSnapshot } from "../services/robotTelemetry";

const state = {
  version: 1,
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

function render(payload: unknown) {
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
      mapProps={{
        source: "ros2",
        telemetry,
        connection: "connected",
        theme: "dark",
      }}
    />,
  );
}

it("shows Link lost and disables motion controls without drive state", () => {
  const html = render(null);
  expect(html).toContain("Link lost");
  expect(html).toMatch(/<button[^>]*disabled=""[^>]*>Arm<\/button>/);
  expect(html).toMatch(/<button[^>]*disabled=""[^>]*>Stop<\/button>/);
  expect(html).toMatch(/<button[^>]*disabled=""[^>]*>Return home<\/button>/);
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
  const html = render(state);
  expect(html).toContain("Click the map to select a Nav2 goal.");
  expect(html).toContain("can-pick-goal");
  expect(html).toContain("H · Home");
  expect(html).not.toContain("Confirm goal");
});

it("shows the returning-home banner with Stop and Cancel return home", () => {
  const html = render({ ...state, returning_home: true });
  expect(html).toContain("Returning home");
  expect(html).toMatch(/<button(?:(?!disabled)[^>])*>Stop<\/button>/);
  expect(html).toMatch(
    /<button(?:(?!disabled)[^>])*>Cancel return home<\/button>/,
  );
  expect(html).toMatch(/<button[^>]*disabled=""[^>]*>Forward/);
});

import { renderToStaticMarkup } from "react-dom/server";
import { describe, expect, it } from "vitest";
import type { DriveState } from "../lib/robotDrive";
import type { HealthPanelModel } from "../lib/healthPanel";
import type { PageProps } from "./types";
import { OverviewPage } from "./OverviewPage";

const ATTENTION: HealthPanelModel = {
  tone: "warn",
  headline: "2 of 10 need attention",
  pillLabel: "2 need attention",
  rows: [
    {
      key: "link",
      label: "Link",
      value: "Connected",
      tone: "good",
      group: "link",
    },
    {
      key: "IMU",
      label: "IMU",
      value: "Missing",
      tone: "warn",
      group: "check",
    },
    {
      key: "Heartbeat",
      label: "Heartbeat",
      value: "Alive",
      tone: "good",
      group: "check",
    },
    {
      key: "battery",
      label: "Battery",
      value: "12.40 V",
      tone: "neutral",
      group: "info",
    },
  ],
};

function renderOverview(health: HealthPanelModel = ATTENTION) {
  return renderToStaticMarkup(
    <OverviewPage
      source="esp32"
      telemetry={null}
      connection="connected"
      endpoint="orc-k2.local"
      history={[]}
      theme="dark"
      health={health}
    />,
  );
}

describe("overview page", () => {
  it("shows system health and motion without a map or robot drive in a bench session", () => {
    const markup = renderOverview();
    expect(markup).toContain("System health · robot view");
    expect(markup).toContain("<em>2 of 10</em> need attention");
    expect(markup).toContain("twin-robot");
    expect(markup).not.toContain("map-panel");
    expect(markup).not.toContain("drive-status-line");
    expect(markup).toContain("motion-strip");
    expect(markup).not.toContain("status-grid");
    expect(markup).not.toContain("Body velocity");
    expect(markup).not.toContain("Speed trend");
  });

  it("puts each check on its robot part with the part's tone", () => {
    const markup = renderOverview();
    expect(markup).toMatch(/twin-callout tone-warn[^>]*>.*?IMU.*?Missing/s);
    expect(markup).toMatch(/twin-callout tone-good[^>]*>.*?Link/s);
    expect(markup).toMatch(
      /twin-callout tone-info[^>]*>.*?Battery.*?12\.40 V/s,
    );
  });

  it("dims parts the source does not report instead of calling them OK", () => {
    const markup = renderOverview();
    expect(markup).toMatch(
      /twin-callout tone-neutral is-unavailable[^>]*>.*?Localization.*?Not on this source/s,
    );
    expect(markup).toContain("1 check passing");
  });
});

describe("overview robot drive status", () => {
  const driveState: DriveState = {
    version: 2,
    auto_locked: true,
    drive_mode: "auto",
    linked: true,
    armed: true,
    lease_age_ms: 40,
    stop_reason: "proximity_stop",
    rtt_ms_p95: 25,
    loss: 0,
    state_age_s: 0.05,
    boot_id: 1,
    returning_home: false,
    home: null,
  };
  const command = () => Promise.resolve(null);
  const render = (overrides: Partial<PageProps> = {}) =>
    renderToStaticMarkup(
      <OverviewPage
        source="ros2"
        mode="robot"
        telemetry={null}
        connection="connected"
        endpoint="gateway"
        history={[]}
        theme="dark"
        health={ATTENTION}
        driveState={driveState}
        onOpenMap={() => {}}
        onSaveMap={command}
        onDriveCommand={command}
        lidarMotor={{ available: false, error: "" }}
        onLidarMotor={command}
        {...overrides}
      />,
    );

  it("shows robot drive status and offers Open Map without drive or map controls", () => {
    const markup = render();
    expect(markup).toContain("Linked");
    expect(markup).toContain("Armed");
    expect(markup).toContain("Auto");
    expect(markup).toContain(
      "Obstacle too close — onboard LiDAR is holding motion in that direction",
    );
    expect(markup).toMatch(/<button[^>]*>Open Map<\/button>/);
    expect(markup).not.toContain("drive-stop");
    expect(markup).not.toContain("Save map");
    expect(markup).not.toContain("map-canvas");
    expect(markup).not.toContain("Start LiDAR");
  });

  it("reports Link lost when the robot drive state is missing", () => {
    expect(render({ driveState: null })).toContain("Link lost");
  });

  it("reports return home progress and an unrecognized stop reason", () => {
    const markup = render({
      driveState: {
        ...driveState,
        returning_home: true,
        stop_reason: "lease_stop",
      },
    });
    expect(markup).toContain("Returning home");
    expect(markup).toContain("lease_stop");
  });

  it("omits the drive status in simulation", () => {
    const markup = render({
      mode: "simulation",
      health: { ...ATTENTION, mode: "simulation" },
    });
    expect(markup).not.toContain("drive-status-line");
    expect(markup).not.toContain("Open Map");
    expect(markup).toContain("Not in simulation");
  });
});

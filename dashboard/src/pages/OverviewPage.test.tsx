import { renderToStaticMarkup } from "react-dom/server";
import { describe, expect, it } from "vitest";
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
  it("shows the robot health view, map and motion and nothing else", () => {
    const markup = renderOverview();
    expect(markup).toContain("System health · robot view");
    expect(markup).toContain("<em>2 of 10</em> need attention");
    expect(markup).toContain("twin-robot");
    expect(markup).toContain("map-panel");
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

describe("overview LiDAR motor control", () => {
  const motor = {
    available: true as const,
    connected: true,
    ready: true,
    motor: "STOP",
    controlSource: "none",
    pending: null,
    error: "",
  };
  const command = () => Promise.resolve(null);
  const render = (source: "esp32" | "ros2") =>
    renderToStaticMarkup(
      <OverviewPage
        source={source}
        telemetry={null}
        connection="connected"
        endpoint="gateway"
        history={[]}
        theme="dark"
        health={ATTENTION}
        lidarMotor={motor}
        onLidarMotor={command}
      />,
    );

  it("offers Start LiDAR on the ROS overview", () => {
    const markup = render("ros2");
    expect(markup).toContain("LiDAR motor");
    expect(markup).toContain("Start LiDAR");
  });

  it("does not show the control in a bench session", () => {
    expect(render("esp32")).not.toContain("Start LiDAR");
  });
});

describe("overview map saving", () => {
  const render = (source: PageProps["source"], mode?: PageProps["mode"]) =>
    renderToStaticMarkup(
      <OverviewPage
        source={source}
        mode={mode}
        telemetry={null}
        connection="connected"
        endpoint="gateway"
        history={[]}
        theme="dark"
        health={{ ...ATTENTION, mode }}
        onSaveMap={() => Promise.resolve(null)}
      onDriveCommand={() => Promise.resolve(null)}
      />,
    );

  it("shows Save map in a robot session", () => {
    const markup = render("ros2", "robot");
    expect(markup).toMatch(/<button[^>]*>Save map<\/button>/);
    expect(markup).toContain("Robot drive");
    expect(markup).toContain("Link lost");
  });

  it("omits Save map and marks hardware inapplicable in simulation", () => {
    const markup = render("ros2", "simulation");
    expect(markup).not.toContain("Save map");
    expect(markup).not.toContain("Robot drive");
    expect(markup).toContain("Not in simulation");
  });

  it("omits Save map in a bench session", () => {
    expect(render("esp32")).not.toContain("Save map");
  });
});

import { renderToStaticMarkup } from "react-dom/server";
import { describe, expect, it } from "vitest";
import type { HealthPanelModel } from "../lib/healthPanel";
import { OverviewPage } from "./OverviewPage";

const ATTENTION: HealthPanelModel = {
  tone: "warn",
  headline: "2 of 10 need attention",
  pillLabel: "2 need attention",
  rows: [
    { key: "link", label: "Link", value: "Connected", tone: "good", group: "link" },
    { key: "IMU", label: "IMU", value: "Missing", tone: "warn", group: "check" },
    { key: "Heartbeat", label: "Heartbeat", value: "Alive", tone: "good", group: "check" },
    { key: "battery", label: "Battery", value: "12.40 V", tone: "neutral", group: "info" },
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
  it("shows health, map and motion and nothing else", () => {
    const markup = renderOverview();
    expect(markup).toContain("System health");
    expect(markup).toContain("2 of 10 need attention");
    expect(markup).toContain("map-panel");
    expect(markup).toContain("motion-strip");
    expect(markup).not.toContain("status-grid");
    expect(markup).not.toContain("Body velocity");
    expect(markup).not.toContain("Diagnostics / Alerts");
    expect(markup).not.toContain("Speed trend");
  });

  it("renders rows in model order and keeps the info group last", () => {
    const markup = renderOverview();
    expect(markup.indexOf("IMU")).toBeLessThan(markup.indexOf("Heartbeat"));
    expect(markup.indexOf("Heartbeat")).toBeLessThan(markup.indexOf("Battery"));
    expect(markup).toContain("12.40 V");
  });

  it("dims passing rows and colours failing ones", () => {
    const markup = renderOverview();
    expect(markup).toMatch(/health-row is-ok[^>]*>.*?Heartbeat/s);
    expect(markup).toMatch(/health-row tone-warn[^>]*>.*?IMU/s);
  });
});

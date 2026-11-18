import { renderToStaticMarkup } from "react-dom/server";
import { describe, expect, it } from "vitest";
import { normalizeFirmwareStatus } from "../services/robotTelemetry";
import { DetailsPage } from "./DetailsPage";

describe("details page", () => {
  it("uses hardware telemetry for the hardware cards in a ROS session", () => {
    const hardware = normalizeFirmwareStatus({
      hardware: { imu: true, motor_driver: true },
      imu: { sample_valid: true, gyro_z_raw_radps: 1.23456 },
      motor_duty: [0.42, 0, 0, 0],
      encoders: { e1_raw: 123 },
      resources: { cpu: { core0_pct: 17, window_ms: 1000 } },
    });
    const markup = renderToStaticMarkup(
      <DetailsPage
        source="ros2"
        telemetry={null}
        hardware={hardware}
        connection="connected"
        endpoint="gateway"
        history={[]}
        theme="dark"
        health={{ tone: "neutral", headline: "", pillLabel: "", rows: [] }}
      />,
    );
    expect(markup).toContain("1.23456");
    expect(markup).toContain("42%");
    expect(markup).toContain(">123<");
    expect(markup).toContain("Hardware Resources");
    expect(markup).toContain("17%");
  });

  it("groups every remaining card under Motion and Hardware, once each", () => {
    const markup = renderToStaticMarkup(
      <DetailsPage
        source="esp32"
        telemetry={null}
        connection="connected"
        endpoint="orc-k2.local"
        history={[]}
        theme="dark"
        health={{
          tone: "neutral",
          headline: "Waiting for data",
          pillLabel: "Waiting for data",
          rows: [],
        }}
      />,
    );
    expect(markup.indexOf(">Motion<")).toBeGreaterThanOrEqual(0);
    expect(markup.indexOf(">Motion<")).toBeLessThan(
      markup.indexOf(">Hardware<"),
    );
    for (const cls of [
      "motion-panel",
      "telemetry-panel",
      "command-panel",
      "trend-panel",
      "pose-detail-panel",
      "imu-panel",
      "duty-panel",
      "encoder-panel",
      "resources-panel",
    ]) {
      expect(markup.split(cls).length - 1).toBe(1);
      const index = markup.indexOf(cls);
      if (
        [
          "imu-panel",
          "duty-panel",
          "encoder-panel",
          "resources-panel",
        ].includes(cls)
      ) {
        expect(index).toBeGreaterThan(markup.indexOf(">Hardware<"));
      } else {
        expect(index).toBeLessThan(markup.indexOf(">Hardware<"));
      }
    }
    expect(markup).toContain("Hardware Resources");
    expect(markup).not.toContain("status-grid");
    expect(markup).not.toContain("Diagnostics / Alerts");
  });

  it("hides the PS4 command card on the ROS source, which never reports one", () => {
    const markup = renderToStaticMarkup(
      <DetailsPage
        source="ros2"
        telemetry={null}
        connection="connected"
        endpoint="localhost:8080"
        history={[]}
        theme="dark"
        health={{
          tone: "neutral",
          headline: "Waiting for data",
          pillLabel: "Waiting for data",
          rows: [],
        }}
      />,
    );
    expect(markup).not.toContain("command-panel");
    expect(markup).toContain("telemetry-panel");
  });
});

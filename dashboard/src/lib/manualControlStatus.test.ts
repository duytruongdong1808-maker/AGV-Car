import { createElement } from "react";
import { renderToStaticMarkup } from "react-dom/server";
import { describe, expect, it } from "vitest";
import { SpeedTrendCard } from "../components/cards";
import { trendStaleReason } from "./telemetryFreshness";
import { normalizeFirmwareStatus } from "../services/robotTelemetry";
import { gestureLeaseLabel, robotDriveLabel } from "./manualControlStatus";

const ps4Driving = normalizeFirmwareStatus({
  state: "driving",
  fault: "none",
  hardware: { ps4_connected: true, motor_driver: true },
  command: { vx: 0.2, vy: 0, wz: 0 },
  gesture: { available: true, mode: "ps4", armed: false },
  active_control: { source: "ps4", vx: 0.2 },
  odometry: { valid: true, x: 0, y: 0, yaw: 0, vx: 0.2, vy: 0, wz: 0 },
});

describe("manual control status labels", () => {
  it("never claims motor output is off while PS4 drives", () => {
    const labels = [
      gestureLeaseLabel(false, false),
      robotDriveLabel(ps4Driving, true),
    ].join(" · ");
    expect(labels).toBe("Gesture drive disarmed · PS4 driving");
    expect(labels.toLowerCase()).not.toContain("motor output off");
  });

  it("reports the gesture lease only once firmware confirms the arm", () => {
    expect(gestureLeaseLabel(true, false)).toBe("Gesture arm pending");
    expect(gestureLeaseLabel(true, true)).toBe("Gesture lease active");
  });

  it("does not guess the drive state from stale or missing telemetry", () => {
    expect(robotDriveLabel(ps4Driving, false)).toBe("Drive state unknown");
    expect(robotDriveLabel(null, true)).toBe("Drive state unknown");
  });

  it("names an idle state with the selected source", () => {
    const ready = normalizeFirmwareStatus({
      state: "ready",
      fault: "none",
      hardware: {},
      active_control: { source: "ps4" },
    });
    expect(robotDriveLabel(ready, true)).toBe("Ready · PS4 selected");
  });
});

describe("speed trend freshness", () => {
  const history = [
    { time: 1_000, vx: 0.1, vy: 0, wz: 0 },
    { time: 1_400, vx: 0.2, vy: 0, wz: 0 },
  ];
  const odometryInvalid = normalizeFirmwareStatus({
    state: "ready",
    fault: "none",
    hardware: {},
    odometry: { valid: false, vx: 0.2, vy: 0, wz: 0 },
  });

  it("marks the trend stale when odometry stops while status keeps arriving", () => {
    expect(trendStaleReason("connected", odometryInvalid, history)).toBe(
      "odometry stopped reporting valid samples",
    );
    const markup = renderToStaticMarkup(
      createElement(SpeedTrendCard, {
        source: "esp32",
        history,
        connection: "connected",
        telemetry: odometryInvalid,
        now: 6_400,
      }),
    );
    expect(markup).toContain("is-stale");
    expect(markup).toContain(
      "Not live: odometry stopped reporting valid samples. Last valid sample 5s ago.",
    );
  });

  it("stays live while valid odometry keeps arriving", () => {
    expect(trendStaleReason("connected", ps4Driving, history)).toBeNull();
    expect(trendStaleReason("disconnected", null, history)).toBe(
      "the connection changed",
    );
    expect(trendStaleReason("connected", odometryInvalid, [])).toBeNull();
  });
});

import { describe, expect, it } from "vitest";
import { lidarHealthRow, type LidarSummary } from "./lidarSummary";

const LIVE: LidarSummary = {
  connected: true,
  ready: true,
  status_fresh: true,
  link: "usb",
  motor: "RUN",
  scan_hz: 5.04,
  pwm_fault: false,
  capture_error: null,
  error: "",
};

describe("lidar health row", () => {
  it("is good while the radar reports fresh status and a spinning motor", () => {
    expect(lidarHealthRow(LIVE)).toEqual({
      key: "LiDAR",
      label: "LiDAR",
      value: "Scanning 5.0 Hz",
      tone: "good",
      group: "check",
    });
  });

  it("is good but idle when connected with the motor stopped", () => {
    expect(lidarHealthRow({ ...LIVE, motor: "STOP" })).toMatchObject({
      value: "Ready · motor stopped",
      tone: "good",
    });
  });

  it("is bad on a PWM or capture fault", () => {
    expect(lidarHealthRow({ ...LIVE, pwm_fault: true })).toMatchObject({
      value: "PWM fault",
      tone: "bad",
    });
    expect(
      lidarHealthRow({ ...LIVE, capture_error: "disk full" }),
    ).toMatchObject({ value: "Capture error", tone: "bad" });
  });

  it("warns when connected but the status is not fresh", () => {
    expect(lidarHealthRow({ ...LIVE, status_fresh: false })).toMatchObject({
      value: "Status stale",
      tone: "warn",
    });
  });

  it("stays neutral when the radar is not connected or not running", () => {
    expect(lidarHealthRow({ ...LIVE, connected: false })).toMatchObject({
      value: "Not connected",
      tone: "neutral",
    });
    expect(lidarHealthRow(null)).toMatchObject({
      value: "Radar offline",
      tone: "neutral",
    });
  });
});

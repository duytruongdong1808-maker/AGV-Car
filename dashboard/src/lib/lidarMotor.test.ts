import { describe, expect, it } from "vitest";
import { lidarMotorView, parseLidarMotor } from "./lidarMotor";

const STOPPED = {
  available: true,
  connected: true,
  ready: true,
  motor: "STOP",
  controlSource: "none",
  pending: null,
  error: "",
};

describe("lidar motor state from the gateway", () => {
  it("accepts the gateway's allowlisted payload", () => {
    expect(parseLidarMotor(STOPPED)).toEqual(STOPPED);
  });

  it("keeps an unavailable radar with its reason", () => {
    expect(
      parseLidarMotor({ available: false, error: "radar unavailable" }),
    ).toEqual({ available: false, error: "radar unavailable" });
  });

  it("rejects malformed payloads", () => {
    expect(parseLidarMotor(null)).toBeNull();
    expect(parseLidarMotor({ available: true, motor: 3 })).toBeNull();
  });
});

describe("lidar motor control view", () => {
  it("offers Start when the radar is ready and the motor is stopped", () => {
    expect(lidarMotorView(STOPPED, false)).toMatchObject({
      status: "Stopped",
      action: "start",
      button: "Start LiDAR",
      disabled: false,
    });
  });

  it("offers Stop while running and names who started it", () => {
    expect(
      lidarMotorView(
        { ...STOPPED, motor: "RUN", controlSource: "ps4" },
        false,
      ),
    ).toMatchObject({
      status: "Running · started from PS4",
      action: "stop",
      button: "Stop LiDAR",
      disabled: false,
    });
  });

  it("disables the button while a command is in flight or pending", () => {
    expect(lidarMotorView(STOPPED, true).disabled).toBe(true);
    expect(lidarMotorView({ ...STOPPED, pending: "start" }, false)).toMatchObject(
      { disabled: true, status: "Starting…" },
    );
  });

  it("cannot start before the radar has connected to the robot", () => {
    expect(
      lidarMotorView({ ...STOPPED, connected: false, ready: false }, false),
    ).toMatchObject({ disabled: true, status: "Radar not connected to robot" });
    expect(
      lidarMotorView({ available: false, error: "radar unavailable" }, false),
    ).toMatchObject({ disabled: true, status: "Radar bridge unavailable" });
  });
});

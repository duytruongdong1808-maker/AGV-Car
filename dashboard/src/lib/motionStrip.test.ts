import { describe, expect, it } from "vitest";
import type { RobotTelemetry } from "../types/telemetry";
import { buildMotionStrip } from "./motionStrip";

describe("motion strip model", () => {
  it("derives speed, heading and turn from measured data", () => {
    const model = buildMotionStrip(
      {
        velocity: { vx: 0.3, vy: 0.4, wz: -0.2 },
        pose: { x: 0, y: 0, yaw: Math.PI / 2 },
        command: null,
      } as RobotTelemetry,
      "ros2",
    );
    expect(model.speedMps).toBeCloseTo(0.5);
    expect(model.headingDeg).toBeCloseTo(90);
    expect(model.turnRadS).toBe(-0.2);
    expect(model.motionType).toBe("measured");
  });

  it("returns nulls and a waiting label without telemetry", () => {
    expect(buildMotionStrip(null, "esp32")).toEqual({
      label: "Waiting for motion data",
      motionType: null,
      speedMps: null,
      headingDeg: null,
      turnRadS: null,
    });
  });

  it("labels from the command but measures from velocity", () => {
    const model = buildMotionStrip(
      {
        command: { vx: 0.2, vy: 0, wz: 0 },
        velocity: { vx: 0, vy: 0, wz: 0 },
        pose: null,
      } as RobotTelemetry,
      "esp32",
    );
    expect(model.motionType).toBe("commanded");
    expect(model.label).toBe("Forward");
    expect(model.speedMps).toBe(0);
    expect(model.headingDeg).toBeNull();
  });
});

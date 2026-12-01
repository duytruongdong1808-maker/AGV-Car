import { describe, expect, it } from "vitest";
import {
  describeMotionForSource,
  motionDirectionState,
  motionDisplayState,
  motionForDisplay,
} from "./format";

describe("shared motion direction labels and indicators", () => {
  it.each([
    [{ vx: 0.2, vy: 0, wz: 0 }, "Forward", true, false, false, false],
    [{ vx: -0.2, vy: 0, wz: 0 }, "Reverse", false, true, false, false],
    [{ vx: 0, vy: 0.2, wz: 0 }, "Strafe left", false, false, true, false],
    [{ vx: 0, vy: -0.2, wz: 0 }, "Strafe right", false, false, false, true],
    [{ vx: 0, vy: 0, wz: 0.2 }, "Turn left", false, false, false, false],
    [{ vx: 0, vy: 0, wz: -0.2 }, "Turn right", false, false, false, false],
    [
      { vx: 0.2, vy: 0.15, wz: -0.3 },
      "Forward · Strafe left · Turn right",
      true,
      false,
      true,
      false,
    ],
  ])(
    "classifies %o consistently as %s",
    (velocity, label, forward, reverse, left, right) => {
      const state = motionDirectionState(velocity);
      expect(state.label).toBe(label);
      expect(state).toMatchObject({ forward, reverse, left, right });
    },
  );

  it("distinguishes in-place rotation from translation and combined motion", () => {
    expect(motionDirectionState({ vx: 0, vy: 0, wz: 0.2 }).mode).toBe(
      "In-place rotation",
    );
    expect(motionDirectionState({ vx: 0.2, vy: 0, wz: 0 }).mode).toBe(
      "Translation",
    );
    expect(motionDirectionState({ vx: 0.2, vy: 0, wz: 0.2 }).mode).toBe(
      "Translation and rotation",
    );
  });

  it("preserves the strict 0.01 display threshold and treats zero as stationary", () => {
    expect(motionDirectionState({ vx: 0.01, vy: -0.01, wz: 0.01 }).label).toBe(
      "Stationary",
    );
    expect(motionDirectionState({ vx: 0.0101, vy: 0, wz: 0 }).label).toBe(
      "Forward",
    );
    expect(motionDirectionState({ vx: -0.0101, vy: 0, wz: 0 }).label).toBe(
      "Reverse",
    );
    expect(motionDirectionState({ vx: 0, vy: 0, wz: 0 }).label).toBe(
      "Stationary",
    );
    expect(motionDirectionState(null).label).toBe("-");
    expect(motionDirectionState(null).available).toBe(false);
  });

  it("preserves ESP32 commanded lateral motion without mutating telemetry", () => {
    const command = { vx: 0.2, vy: 0.4, wz: -0.3 };
    expect(motionForDisplay(command, "esp32", "commanded")).toEqual({
      vx: 0.2,
      vy: 0.4,
      wz: -0.3,
    });
    expect(command.vy).toBe(0.4);
    expect(motionDisplayState(command, "esp32", "commanded")).toMatchObject({
      forward: true,
      reverse: false,
      left: true,
      right: false,
      turnLeft: false,
      turnRight: true,
      label: "Forward · Strafe left · Turn right",
      lateralLabel: "strafe",
    });
  });

  it("describes measured ESP32 lateral velocity as drift and keeps stale data clear", () => {
    expect(
      motionDisplayState({ vx: 0, vy: -0.2, wz: 0 }, "esp32", "measured"),
    ).toMatchObject({
      right: true,
      label: "Lateral drift right (measured)",
      lateralLabel: "lateral drift",
    });
    expect(describeMotionForSource(null, "ros2", "measured")).toBe(
      "Waiting for motion data",
    );
    expect(motionDisplayState(null, "ros2", "measured").available).toBe(false);
  });
});

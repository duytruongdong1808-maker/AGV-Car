import { describe, expect, it } from "vitest";
import { describeMotion, motionDirectionState } from "./format";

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
      expect(describeMotion(velocity)).toBe(label);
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
    expect(describeMotion({ vx: 0.01, vy: -0.01, wz: 0.01 })).toBe(
      "Stationary",
    );
    expect(describeMotion({ vx: 0.0101, vy: 0, wz: 0 })).toBe("Forward");
    expect(describeMotion({ vx: -0.0101, vy: 0, wz: 0 })).toBe("Reverse");
    expect(describeMotion({ vx: 0, vy: 0, wz: 0 })).toBe("Stationary");
    expect(describeMotion(null)).toBe("-");
    expect(motionDirectionState(null).available).toBe(false);
  });
});

import { describe, expect, it } from "vitest";
import { MECANUM_GEOMETRY, mecanumWheelSpeeds } from "./mecanumKinematics";

const scale = MECANUM_GEOMETRY.halfLengthM + MECANUM_GEOMETRY.halfWidthM;

describe("mecanum wheel kinematics", () => {
  it("drives every wheel forward for a forward twist", () => {
    expect(mecanumWheelSpeeds({ vx: 0.2, vy: 0, wz: 0 })).toEqual({
      FL: 0.2,
      FR: 0.2,
      RL: 0.2,
      RR: 0.2,
    });
  });

  it("matches the firmware's mirrored lateral terms when strafing left", () => {
    expect(mecanumWheelSpeeds({ vx: 0, vy: 0.1, wz: 0 })).toEqual({
      FL: 0.1,
      FR: -0.1,
      RL: -0.1,
      RR: 0.1,
    });
  });

  it("spins right wheels forward and left wheels backward for a left turn", () => {
    const speeds = mecanumWheelSpeeds({ vx: 0, vy: 0, wz: 1 });
    expect(speeds.FL).toBeCloseTo(-scale);
    expect(speeds.RL).toBeCloseTo(-scale);
    expect(speeds.FR).toBeCloseTo(scale);
    expect(speeds.RR).toBeCloseTo(scale);
  });
});

import { describe, expect, it } from "vitest";
import { BufferAttribute, Color } from "three";
import { createWheelColors } from "./wheelColors";

describe("wheel colors", () => {
  it("colors connected plates and centre separately from rollers, pins and bushings", () => {
    // Centered scene coordinates: X is the axle, 0.01 units is one mm.
    // Put the hub last so classification cannot depend on component order.
    const triangles = [
      [-0.12, 0.23, 0, 0.12, 0.23, 0, 0, 0.29, 0], // roller
      [-0.17, -0.25, 0, 0.17, -0.25, 0, 0, -0.3, 0], // pin
      [0.1, 0, 0.26, 0.12, 0, 0.26, 0.11, 0, 0.28], // bushing
      [-0.2, 0.01, 0, 0.2, 0.01, 0, 0.2, 0.17, 0], // centre
      [-0.2, 0.01, 0, 0.2, 0.17, 0, -0.2, 0.17, 0], // centre
      [0.2, 0.17, 0, -0.2, 0.17, 0, 0.2, 0.3, 0], // plate
      [-0.2, 0.17, 0, 0.2, 0.3, 0, -0.2, 0.3, 0], // plate
    ];
    const position = new BufferAttribute(new Float32Array(triangles.flat()), 3);
    const before = position.array.slice();
    const colors = createWheelColors(position);
    const expected = [
      "#151515",
      "#303030",
      "#f2c000",
      "#151515",
      "#151515",
      "#f2c000",
      "#f2c000",
    ];

    expected.forEach((hex, triangle) => {
      const color = new Color(hex);
      for (let vertex = triangle * 3; vertex < triangle * 3 + 3; vertex++) {
        expect(colors.getX(vertex)).toBeCloseTo(color.r);
        expect(colors.getY(vertex)).toBeCloseTo(color.g);
        expect(colors.getZ(vertex)).toBeCloseTo(color.b);
      }
    });
    expect(position.array).toEqual(before);
  });
});

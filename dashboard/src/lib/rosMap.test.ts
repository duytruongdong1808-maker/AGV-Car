import { describe, expect, it } from "vitest";
import {
  canvasRobotHeading,
  gridToScreen,
  gridToWorld,
  niceDistance,
  robotGridHeading,
  screenToMapPoint,
  worldToGrid,
} from "./rosMap";
import type { OccupancyGrid } from "../types/telemetry";

function closeToPoint(
  actual: { x: number; y: number },
  expected: { x: number; y: number },
) {
  expect(actual.x).toBeCloseTo(expected.x, 8);
  expect(actual.y).toBeCloseTo(expected.y, 8);
}

describe("ROS occupancy map coordinate transforms", () => {
  const map: OccupancyGrid = {
    width: 7,
    height: 4,
    resolution: 0.25,
    origin: { x: -2.5, y: 3.75, yaw: 0 },
    data: Array(28).fill(0),
  };

  it.each([0, Math.PI / 2, -Math.PI / 2, Math.PI])(
    "round trips grid and world coordinates for origin yaw %s",
    (yaw) => {
      const rotatedMap = { ...map, origin: { ...map.origin, yaw } };
      const cell = { x: 5.5, y: 1.25 };
      const world = gridToWorld(cell, rotatedMap);
      closeToPoint(worldToGrid(world, rotatedMap), cell);
    },
  );

  it("uses one pixel scale for X and Y on a non-square map", () => {
    const view = { pixelsPerCell: 9, left: 20, top: 30 };
    const origin = gridToScreen({ x: 2, y: 1 }, map, view);
    const oneMeterX = gridToScreen({ x: 6, y: 1 }, map, view);
    const oneMeterY = gridToScreen({ x: 2, y: 5 }, map, view);
    expect(Math.abs(oneMeterX.x - origin.x)).toBe(36);
    expect(Math.abs(oneMeterY.y - origin.y)).toBe(36);
  });

  it("mirrors grid edges across the map rectangle", () => {
    const view = { pixelsPerCell: 9, left: 20, top: 30 };
    expect(gridToScreen({ x: 0, y: 1 }, map, view).x).toBe(83);
    expect(gridToScreen({ x: map.width, y: 1 }, map, view).x).toBe(20);
  });

  it("round trips a world point through the mirrored screen", () => {
    const view = { pixelsPerCell: 9, left: 20, top: 30 };
    const rotatedMap = { ...map, origin: { ...map.origin, yaw: Math.PI / 2 } };
    const world = gridToWorld({ x: 2.5, y: 1.25 }, rotatedMap);
    const screen = gridToScreen(worldToGrid(world, rotatedMap), rotatedMap, view);
    closeToPoint(screenToMapPoint(screen, rotatedMap, view)!, world);
  });

  it.each([
    [0, -1, 0],
    [Math.PI / 2, 0, -1],
    [Math.PI / 4, -Math.SQRT1_2, -Math.SQRT1_2],
  ])("mirrors heading %s in canvas coordinates", (heading, x, y) => {
    const angle = canvasRobotHeading(heading);
    expect(Math.cos(angle)).toBeCloseTo(x);
    expect(Math.sin(angle)).toBeCloseTo(y);
  });

  it("picks a clicked map point with pan, zoom and rotation applied", () => {
    const view = { pixelsPerCell: 9, left: 20, top: 30 };
    const rotatedMap = { ...map, origin: { ...map.origin, yaw: Math.PI / 2 } };
    const world = screenToMapPoint({ x: 38, y: 57 }, rotatedMap, view);
    expect(world?.x).toBeCloseTo(-2.75);
    expect(world?.y).toBeCloseTo(5);
    expect(screenToMapPoint({ x: 19, y: 57 }, rotatedMap, view)).toBeNull();
  });

  it.each([0, Math.PI / 2, -Math.PI / 2, Math.PI])(
    "keeps robot heading relative to the rotated map at yaw %s",
    (yaw) => {
      const rotatedMap = {
        ...map,
        origin: { ...map.origin, yaw: Math.PI / 2 },
      };
      const heading = robotGridHeading({ x: -1, y: 2, yaw }, rotatedMap);
      expect(heading).toBeCloseTo(yaw - Math.PI / 2);
    },
  );

  it("chooses a readable metric scale distance", () => {
    expect(niceDistance(0.8)).toBe(0.5);
    expect(niceDistance(3)).toBe(2);
    expect(niceDistance(8)).toBe(5);
  });
});

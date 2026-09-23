import type { OccupancyGrid, Point2D, Pose } from "../types/telemetry";

export interface GridPoint {
  x: number;
  y: number;
}

export interface MapViewTransform {
  pixelsPerCell: number;
  left: number;
  top: number;
}

export function worldToGrid(
  point: Point2D,
  map: Pick<OccupancyGrid, "resolution" | "origin">,
): GridPoint {
  const dx = point.x - map.origin.x;
  const dy = point.y - map.origin.y;
  const cosine = Math.cos(map.origin.yaw);
  const sine = Math.sin(map.origin.yaw);
  return {
    x: (dx * cosine + dy * sine) / map.resolution,
    y: (-dx * sine + dy * cosine) / map.resolution,
  };
}

export function gridToWorld(
  point: GridPoint,
  map: Pick<OccupancyGrid, "resolution" | "origin">,
): Point2D {
  const localX = point.x * map.resolution;
  const localY = point.y * map.resolution;
  const cosine = Math.cos(map.origin.yaw);
  const sine = Math.sin(map.origin.yaw);
  return {
    x: map.origin.x + localX * cosine - localY * sine,
    y: map.origin.y + localX * sine + localY * cosine,
  };
}

export function gridToScreen(
  point: GridPoint,
  map: Pick<OccupancyGrid, "width" | "height">,
  view: MapViewTransform,
): Point2D {
  return {
    x: view.left + point.x * view.pixelsPerCell,
    y: view.top + (map.height - point.y) * view.pixelsPerCell,
  };
}

export function screenToGrid(
  point: Point2D,
  map: Pick<OccupancyGrid, "width" | "height">,
  view: MapViewTransform,
): GridPoint {
  return {
    x: (point.x - view.left) / view.pixelsPerCell,
    y: map.height - (point.y - view.top) / view.pixelsPerCell,
  };
}

export function screenToWorld(
  point: Point2D,
  map: OccupancyGrid,
  view: MapViewTransform,
): Point2D {
  return gridToWorld(screenToGrid(point, map, view), map);
}

export function robotGridHeading(pose: Pose, map: OccupancyGrid): number {
  return pose.yaw - map.origin.yaw;
}

export function niceDistance(meters: number): number {
  if (!Number.isFinite(meters) || meters <= 0) return 1;
  const power = 10 ** Math.floor(Math.log10(meters));
  const scaled = meters / power;
  return (scaled < 2 ? 1 : scaled < 5 ? 2 : 5) * power;
}

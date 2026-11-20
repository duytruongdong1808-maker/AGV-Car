import type { OccupancyGrid, Point2D, Pose } from "../types/telemetry";

export const MIRROR_MAP_X = true;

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
    x: view.left + (MIRROR_MAP_X ? map.width - point.x : point.x) * view.pixelsPerCell,
    y: view.top + (map.height - point.y) * view.pixelsPerCell,
  };
}

export function screenToMapPoint(
  point: Point2D,
  map: OccupancyGrid,
  view: MapViewTransform,
): Point2D | null {
  const screenX = (point.x - view.left) / view.pixelsPerCell;
  const x = MIRROR_MAP_X ? map.width - screenX : screenX;
  const y = map.height - (point.y - view.top) / view.pixelsPerCell;
  if (x < 0 || x >= map.width || y < 0 || y >= map.height) return null;
  return gridToWorld({ x, y }, map);
}

export function robotGridHeading(pose: Pose, map: OccupancyGrid): number {
  return pose.yaw - map.origin.yaw;
}

export function canvasRobotHeading(heading: number): number {
  return MIRROR_MAP_X ? Math.PI + heading : -heading;
}

export function niceDistance(meters: number): number {
  if (!Number.isFinite(meters) || meters <= 0) return 1;
  const power = 10 ** Math.floor(Math.log10(meters));
  const scaled = meters / power;
  return (scaled < 2 ? 1 : scaled < 5 ? 2 : 5) * power;
}

import type { Pose } from "../types/telemetry";

export type ExplorationPhase =
  | "idle"
  | "running"
  | "stopping"
  | "paused"
  | "completed"
  | "blocked"
  | "stopped";

export type MapSaveStatus = "not_requested" | "saving" | "saved" | "failed";
export type ReturnHomeStatus =
  | "not_requested"
  | "planning"
  | "requesting"
  | "running"
  | "completed"
  | "requested"
  | "skipped"
  | "failed";

export interface ExplorationState {
  state: ExplorationPhase;
  reason: string | null;
  attempts: number;
  canStart: boolean;
  readinessReason: string | null;
  canPause: boolean;
  canResume: boolean;
  waitingForMap: boolean;
  currentGoal: Pose | null;
  discoveredAreaM2: number | null;
  elapsedSeconds: number;
  remainingReachableFrontiers: number | null;
  mapSaveStatus: MapSaveStatus;
  mapSaveMessage: string | null;
  returnHomeStatus: ReturnHomeStatus;
  returnHomeMessage: string | null;
}

function record(value: unknown): Record<string, unknown> | null {
  return typeof value === "object" && value !== null && !Array.isArray(value)
    ? (value as Record<string, unknown>)
    : null;
}

function finite(value: unknown): number | null {
  return typeof value === "number" && Number.isFinite(value) ? value : null;
}

function optionalNonNegative(value: unknown): number | null | undefined {
  if (value === null) return null;
  const number = finite(value);
  return number !== null && number >= 0 ? number : undefined;
}

function pose(value: unknown): Pose | null | undefined {
  if (value === null) return null;
  const source = record(value);
  if (!source) return undefined;
  const x = finite(source.x);
  const y = finite(source.y);
  const yaw = finite(source.yaw);
  return x === null || y === null || yaw === null ? undefined : { x, y, yaw };
}

const phases = new Set<ExplorationPhase>([
  "idle",
  "running",
  "stopping",
  "paused",
  "completed",
  "blocked",
  "stopped",
]);
const mapSaveStatuses = new Set<MapSaveStatus>([
  "not_requested",
  "saving",
  "saved",
  "failed",
]);
const returnHomeStatuses = new Set<ReturnHomeStatus>([
  "not_requested",
  "planning",
  "requesting",
  "running",
  "completed",
  "requested",
  "skipped",
  "failed",
]);

export function parseExplorationState(value: unknown): ExplorationState | null {
  const source = record(value);
  if (!source || !phases.has(source.state as ExplorationPhase)) return null;
  const attempts = finite(source.attempts);
  const discoveredAreaM2 = optionalNonNegative(source.discoveredAreaM2);
  const elapsedSeconds = optionalNonNegative(source.elapsedSeconds);
  const remainingReachableFrontiers = optionalNonNegative(
    source.remainingReachableFrontiers,
  );
  const currentGoal = pose(source.currentGoal);
  const mapSaveStatus = source.mapSaveStatus ?? "not_requested";
  const mapSaveMessage = source.mapSaveMessage ?? null;
  const returnHomeStatus = source.returnHomeStatus ?? "not_requested";
  const returnHomeMessage = source.returnHomeMessage ?? null;
  const readinessReason = source.readinessReason ?? null;
  const waitingForMap =
    source.waitingForMap === undefined ? false : source.waitingForMap;
  if (
    (source.reason !== null && typeof source.reason !== "string") ||
    (readinessReason !== null && typeof readinessReason !== "string") ||
    attempts === null ||
    !Number.isInteger(attempts) ||
    attempts < 0 ||
    typeof source.canStart !== "boolean" ||
    typeof source.canPause !== "boolean" ||
    typeof source.canResume !== "boolean" ||
    typeof waitingForMap !== "boolean" ||
    discoveredAreaM2 === undefined ||
    elapsedSeconds === undefined ||
    elapsedSeconds === null ||
    remainingReachableFrontiers === undefined ||
    (remainingReachableFrontiers !== null &&
      !Number.isInteger(remainingReachableFrontiers)) ||
    currentGoal === undefined ||
    !mapSaveStatuses.has(mapSaveStatus as MapSaveStatus) ||
    (mapSaveMessage !== null && typeof mapSaveMessage !== "string") ||
    !returnHomeStatuses.has(returnHomeStatus as ReturnHomeStatus) ||
    (returnHomeMessage !== null && typeof returnHomeMessage !== "string")
  ) {
    return null;
  }
  return {
    state: source.state as ExplorationPhase,
    reason: source.reason as string | null,
    attempts,
    canStart: source.canStart,
    readinessReason: readinessReason as string | null,
    canPause: source.canPause,
    canResume: source.canResume,
    waitingForMap,
    currentGoal,
    discoveredAreaM2,
    elapsedSeconds,
    remainingReachableFrontiers,
    mapSaveStatus: mapSaveStatus as MapSaveStatus,
    mapSaveMessage: mapSaveMessage as string | null,
    returnHomeStatus: returnHomeStatus as ReturnHomeStatus,
    returnHomeMessage: returnHomeMessage as string | null,
  };
}

import type { Pose } from "../types/telemetry";

export type ExplorationPhase =
  | "idle"
  | "running"
  | "stopping"
  | "paused"
  | "completed"
  | "blocked"
  | "stopped";

export interface ExplorationState {
  state: ExplorationPhase;
  reason: string | null;
  attempts: number;
  canStart: boolean;
  canPause: boolean;
  canResume: boolean;
  currentGoal: Pose | null;
  discoveredAreaM2: number | null;
  elapsedSeconds: number;
  remainingReachableFrontiers: number | null;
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
  if (
    (source.reason !== null && typeof source.reason !== "string") ||
    attempts === null ||
    !Number.isInteger(attempts) ||
    attempts < 0 ||
    typeof source.canStart !== "boolean" ||
    typeof source.canPause !== "boolean" ||
    typeof source.canResume !== "boolean" ||
    discoveredAreaM2 === undefined ||
    elapsedSeconds === undefined ||
    elapsedSeconds === null ||
    remainingReachableFrontiers === undefined ||
    (remainingReachableFrontiers !== null &&
      !Number.isInteger(remainingReachableFrontiers)) ||
    currentGoal === undefined
  ) {
    return null;
  }
  return {
    state: source.state as ExplorationPhase,
    reason: source.reason as string | null,
    attempts,
    canStart: source.canStart,
    canPause: source.canPause,
    canResume: source.canResume,
    currentGoal,
    discoveredAreaM2,
    elapsedSeconds,
    remainingReachableFrontiers,
  };
}

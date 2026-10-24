import type {
  ConnectionState,
  RobotTelemetry,
  TrendSample,
} from "../types/telemetry";

/**
 * Why the trend no longer reflects live odometry, or null while it does.
 * The odometry stream can stop (invalid sample) while status keeps arriving.
 */
export function trendStaleReason(
  connection: ConnectionState,
  telemetry: RobotTelemetry | null,
  history: TrendSample[],
): string | null {
  if (!history.length) return null;
  if (connection !== "connected") return "the connection changed";
  if (!telemetry?.velocity) return "odometry stopped reporting valid samples";
  return null;
}

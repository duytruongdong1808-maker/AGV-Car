import type { RobotTelemetry } from "../types/telemetry";

/** Local gesture permission only; it says nothing about motor output. */
export function gestureLeaseLabel(
  armed: boolean,
  firmwareConfirmed: boolean,
): string {
  if (armed && firmwareConfirmed) return "Gesture lease active";
  if (armed) return "Gesture arm pending";
  return "Gesture drive disarmed";
}

/**
 * Robot drive state and its controlling source, read from firmware telemetry
 * so it stays truthful while PS4 or gesture drives the robot.
 */
export function robotDriveLabel(
  telemetry: RobotTelemetry | null,
  fresh: boolean,
): string {
  if (!telemetry || !fresh) return "Drive state unknown";
  const source = telemetry.activeControl?.source ?? null;
  const sourceName =
    source === "ps4" ? "PS4" : source === "gesture" ? "Gesture" : null;
  if (telemetry.state === "driving")
    return sourceName ? `${sourceName} driving` : "Driving";
  if (!telemetry.state) return "Drive state unknown";
  const state = telemetry.state
    .replace(/[-_/]+/g, " ")
    .replace(/^\w/, (letter) => letter.toUpperCase());
  return source === "none" || sourceName === null
    ? state
    : `${state} · ${sourceName} selected`;
}

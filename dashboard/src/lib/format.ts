import type { DataSource, Velocity } from "../types/telemetry";

/** The dashboard UI is English-only; pin number formatting so it does not follow the host OS locale. */
export const DISPLAY_LOCALE = "en-US";

export interface FormatOptions {
  digits?: number;
  suffix?: string;
  grouping?: boolean;
}

export function formatValue(
  value: number | null | undefined,
  options: FormatOptions = {},
): string {
  if (value === null || value === undefined || !Number.isFinite(value))
    return "-";

  const { digits = 2, suffix = "", grouping = false } = options;
  const displayValue = Math.abs(value) < 0.5 * 10 ** -digits ? 0 : value;
  const formatted = displayValue.toLocaleString(DISPLAY_LOCALE, {
    minimumFractionDigits: digits,
    maximumFractionDigits: digits,
    useGrouping: grouping,
  });
  return `${formatted}${suffix}`;
}

export function formatInteger(value: number | null | undefined): string {
  if (value === null || value === undefined || !Number.isFinite(value))
    return "-";
  return Math.trunc(value).toLocaleString(DISPLAY_LOCALE);
}

export function formatAge(timestamp: number | null, now = Date.now()): string {
  if (timestamp === null || !Number.isFinite(timestamp)) return "-";
  const seconds = Math.max(0, Math.floor((now - timestamp) / 1000));
  return seconds < 2 ? "Just now" : `${seconds}s ago`;
}

export interface MotionDirectionState {
  available: boolean;
  forward: boolean;
  reverse: boolean;
  left: boolean;
  right: boolean;
  turnLeft: boolean;
  turnRight: boolean;
  translating: boolean;
  rotating: boolean;
  label: string;
  mode: string;
}

export function motionDirectionState(
  velocity: { vx: number; vy: number; wz: number } | null,
): MotionDirectionState {
  if (!velocity) {
    return {
      available: false,
      forward: false,
      reverse: false,
      left: false,
      right: false,
      turnLeft: false,
      turnRight: false,
      translating: false,
      rotating: false,
      label: "-",
      mode: "Waiting for motion data",
    };
  }

  const forward = velocity.vx > 0.01;
  const reverse = velocity.vx < -0.01;
  const left = velocity.vy > 0.01;
  const right = velocity.vy < -0.01;
  const turnLeft = velocity.wz > 0.01;
  const turnRight = velocity.wz < -0.01;
  const translating = forward || reverse || left || right;
  const rotating = turnLeft || turnRight;
  const parts = [
    forward && "Forward",
    reverse && "Reverse",
    left && "Strafe left",
    right && "Strafe right",
    turnLeft && "Turn left",
    turnRight && "Turn right",
  ].filter((part): part is string => Boolean(part));

  return {
    available: true,
    forward,
    reverse,
    left,
    right,
    turnLeft,
    turnRight,
    translating,
    rotating,
    label: parts.length ? parts.join(" · ") : "Stationary",
    mode:
      translating && rotating
        ? "Translation and rotation"
        : translating
          ? "Translation"
          : rotating
            ? "In-place rotation"
            : "Stationary",
  };
}

export function describeMotion(
  velocity: { vx: number; vy: number; wz: number } | null,
): string {
  return motionDirectionState(velocity).label;
}

export type MotionType = "commanded" | "measured";

export interface MotionDisplayState extends MotionDirectionState {
  source: DataSource;
  motionType: MotionType;
  displayedMotion: Velocity | null;
  lateralLabel: "strafe" | "lateral drift";
}

/** Return motion telemetry unchanged before labeling or drawing motion. */
export function motionForDisplay(
  motion: Velocity | null,
  source: DataSource,
  motionType: MotionType,
): Velocity | null {
  void source;
  void motionType;
  return motion;
}

/** Keep the direction mapping and its source-specific wording in one place. */
export function motionDisplayState(
  motion: Velocity | null,
  source: DataSource,
  motionType: MotionType,
): MotionDisplayState {
  const displayedMotion = motionForDisplay(motion, source, motionType);
  const direction = motionDirectionState(displayedMotion);
  const measuredEsp32 = source === "esp32" && motionType === "measured";
  const label = !direction.available
    ? "Waiting for motion data"
    : measuredEsp32
      ? direction.label
          .replaceAll("Strafe left", "Lateral drift left (measured)")
          .replaceAll("Strafe right", "Lateral drift right (measured)")
      : direction.label;

  return {
    ...direction,
    label,
    source,
    motionType,
    displayedMotion,
    lateralLabel: measuredEsp32 ? "lateral drift" : "strafe",
  };
}

export function describeMotionForSource(
  motion: Velocity | null,
  source: DataSource,
  motionType: MotionType,
): string {
  return motionDisplayState(motion, source, motionType).label;
}

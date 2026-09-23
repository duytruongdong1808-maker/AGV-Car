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
  const formatted = displayValue.toLocaleString(undefined, {
    minimumFractionDigits: digits,
    maximumFractionDigits: digits,
    useGrouping: grouping,
  });
  return `${formatted}${suffix}`;
}

export function formatInteger(value: number | null | undefined): string {
  if (value === null || value === undefined || !Number.isFinite(value))
    return "-";
  return Math.trunc(value).toLocaleString();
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

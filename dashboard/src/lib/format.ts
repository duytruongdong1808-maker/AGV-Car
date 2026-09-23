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

export function describeMotion(
  velocity: { vx: number; vy: number; wz: number } | null,
): string {
  if (!velocity) return "-";

  const parts: string[] = [];
  if (Math.abs(velocity.vy) > 0.01)
    parts.push(velocity.vy > 0 ? "Forward" : "Reverse");
  if (Math.abs(velocity.vx) > 0.01)
    parts.push(velocity.vx > 0 ? "Right" : "Left");
  if (Math.abs(velocity.wz) > 0.01)
    parts.push(velocity.wz > 0 ? "Turn left" : "Turn right");
  return parts.length ? parts.join(" · ") : "Stationary";
}

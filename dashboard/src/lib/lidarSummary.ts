import type { HealthRow } from "./healthPanel";

/** Read-only `/api/summary` from the local LDS02RR radar bridge. */
export interface LidarSummary {
  connected: boolean;
  ready: boolean;
  status_fresh: boolean;
  link: string;
  motor: string;
  scan_hz: number;
  pwm_fault: boolean | null;
  capture_error: string | null;
  error: string;
}

function lidarRow(value: string, tone: HealthRow["tone"]): HealthRow {
  return { key: "LiDAR", label: "LiDAR", value, tone, group: "check" };
}

/** `null` means the radar bridge did not answer. */
export function lidarHealthRow(summary: LidarSummary | null): HealthRow {
  if (!summary) return lidarRow("Radar offline", "neutral");
  if (!summary.connected) return lidarRow("Not connected", "neutral");
  if (summary.pwm_fault) return lidarRow("PWM fault", "bad");
  if (summary.capture_error) return lidarRow("Capture error", "bad");
  if (!summary.ready || !summary.status_fresh)
    return lidarRow("Status stale", "warn");
  return summary.motor === "RUN"
    ? lidarRow(`Scanning ${summary.scan_hz.toFixed(1)} Hz`, "good")
    : lidarRow("Ready · motor stopped", "good");
}

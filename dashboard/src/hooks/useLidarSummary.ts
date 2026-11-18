import { useEffect, useState } from "react";
import type { LidarSummary } from "../lib/lidarSummary";

const POLL_INTERVAL_MS = 1_000;
const REQUEST_TIMEOUT_MS = 800;

/**
 * Polls the radar bridge's read-only summary through the Vite proxy. Returns
 * `undefined` while disabled and `null` when the bridge does not answer.
 */
export function useLidarSummary(
  enabled: boolean,
): LidarSummary | null | undefined {
  const [summary, setSummary] = useState<LidarSummary | null | undefined>();

  useEffect(() => {
    if (!enabled) {
      setSummary(undefined);
      return;
    }
    let active = true;
    let timeoutId: ReturnType<typeof setTimeout> | undefined;
    const poll = async () => {
      try {
        const response = await fetch("/api/lidar/summary", {
          cache: "no-store",
          signal: AbortSignal.timeout(REQUEST_TIMEOUT_MS),
        });
        const next = response.ok
          ? ((await response.json()) as LidarSummary)
          : null;
        if (active) setSummary(next);
      } catch {
        if (active) setSummary(null);
      }
      if (active) timeoutId = setTimeout(poll, POLL_INTERVAL_MS);
    };
    void poll();
    return () => {
      active = false;
      if (timeoutId) clearTimeout(timeoutId);
    };
  }, [enabled]);

  return summary;
}

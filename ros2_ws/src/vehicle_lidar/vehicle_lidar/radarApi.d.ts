export type RadarActionResult =
  | { id: number; current: boolean; data: Record<string, unknown> }
  | { id: number; current: boolean; error: Error };

export function createRadarApi(options?: {
  token?: string;
  timeoutMs?: number;
  fetcher?: typeof fetch;
}): {
  request(path: string, data?: Record<string, unknown>): Promise<unknown>;
  command(
    action: "start" | "stop",
    expectedGeneration?: number,
  ): { id: number; promise: Promise<RadarActionResult> };
  acceptState(snapshot: { session_id: string; command_generation: number }): {
    accepted: boolean;
    newSession: boolean;
  };
  isCurrentAction(id: number): boolean;
};

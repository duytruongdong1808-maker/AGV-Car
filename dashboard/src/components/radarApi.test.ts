import { afterEach, describe, expect, it, vi } from "vitest";
import { createRadarApi } from "../../../ros2_ws/src/vehicle_lidar/vehicle_lidar/radarApi.js";

function jsonResponse(value: unknown): Response {
  return {
    ok: true,
    status: 200,
    json: async () => value,
  } as Response;
}

describe("standalone radar requests", () => {
  afterEach(() => vi.useRealTimers());

  it("aborts a stalled request at its deadline", async () => {
    vi.useFakeTimers();
    const fetcher = vi.fn<typeof fetch>(
      (_input, init) =>
        new Promise((_resolve, reject) => {
          init?.signal?.addEventListener("abort", () =>
            reject(new DOMException("Aborted", "AbortError")),
          );
        }),
    );
    const api = createRadarApi({ token: "test-token", timeoutMs: 30, fetcher });
    const request = api.request("/api/state");
    const rejected = expect(request).rejects.toThrow(
      "did not respond before the timeout",
    );

    await vi.advanceTimersByTimeAsync(30);

    await rejected;
    expect(fetcher.mock.calls[0]?.[1]?.signal?.aborted).toBe(true);
  });

  it("sends STOP immediately, preempts START, and ignores the late START result", async () => {
    const calls: Array<{
      input: RequestInfo | URL;
      init: RequestInit | undefined;
      resolve: (response: Response) => void;
    }> = [];
    const fetcher = vi.fn<typeof fetch>(
      (input, init) =>
        new Promise((resolve) => calls.push({ input, init, resolve })),
    );
    const api = createRadarApi({ token: "secret-token", fetcher });

    const start = api.command("start", 41);
    const stop = api.command("stop");

    expect(calls).toHaveLength(2);
    expect(calls[0]?.init?.signal?.aborted).toBe(true);
    expect(JSON.parse(String(calls[0]?.init?.body))).toEqual({
      action: "start",
      expected_generation: 41,
    });
    expect(JSON.parse(String(calls[1]?.init?.body))).toEqual({
      action: "stop",
    });
    expect(
      (calls[1]?.init?.headers as Record<string, string>)["X-Radar-Token"],
    ).toBe("secret-token");

    calls[1]!.resolve(jsonResponse({ ok: true, command_generation: 43 }));
    expect((await stop.promise).current).toBe(true);
    calls[0]!.resolve(jsonResponse({ ok: true, command_generation: 42 }));
    const lateStart = await start.promise;
    expect(lateStart.current).toBe(false);
    expect(api.isCurrentAction(start.id)).toBe(false);
  });

  it("accepts a restarted backend with a lower generation and invalidates old actions", async () => {
    let resolveStart!: (response: Response) => void;
    const fetcher = vi.fn<typeof fetch>(
      () => new Promise((resolve) => (resolveStart = resolve)),
    );
    const api = createRadarApi({ token: "test-token", fetcher });

    expect(
      api.acceptState({ session_id: "backend-a", command_generation: 900 }),
    ).toEqual({ accepted: true, newSession: true });
    const staleStart = api.command("start", 900);
    expect(
      api.acceptState({ session_id: "backend-a", command_generation: 899 }),
    ).toEqual({ accepted: false, newSession: false });
    expect(
      api.acceptState({ session_id: "backend-b", command_generation: 12 }),
    ).toEqual({ accepted: true, newSession: true });

    resolveStart(jsonResponse({ ok: true, command_generation: 901 }));
    expect((await staleStart.promise).current).toBe(false);
  });
});

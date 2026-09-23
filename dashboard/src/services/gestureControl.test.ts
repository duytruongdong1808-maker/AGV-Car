import { describe, expect, it, vi } from "vitest";
import type { NormalizedLandmark } from "@mediapipe/tasks-vision";
import {
  classifyHands,
  countRaisedFingers,
  GestureCommandClient,
  GestureStabilizer,
} from "./gestureControl";

function point(x: number, y: number): NormalizedLandmark {
  return { x, y, z: 0, visibility: 1 };
}

function hand(): NormalizedLandmark[] {
  const landmarks = Array.from({ length: 21 }, () => point(0.5, 0.5));
  landmarks[0] = point(0.5, 0.85);
  landmarks[2] = point(0.39, 0.61);
  landmarks[4] = point(0.48, 0.56);
  landmarks[5] = point(0.42, 0.58);
  landmarks[6] = point(0.42, 0.45);
  landmarks[8] = point(0.42, 0.52);
  landmarks[9] = point(0.5, 0.55);
  landmarks[10] = point(0.5, 0.42);
  landmarks[12] = point(0.5, 0.5);
  landmarks[14] = point(0.56, 0.45);
  landmarks[16] = point(0.56, 0.52);
  landmarks[17] = point(0.61, 0.59);
  landmarks[18] = point(0.61, 0.5);
  landmarks[20] = point(0.61, 0.57);
  return landmarks;
}

function liftFinger(landmarks: NormalizedLandmark[], tip: number, pip: number) {
  landmarks[pip] = point(landmarks[tip]!.x, 0.38);
  landmarks[tip] = point(landmarks[tip]!.x, 0.2);
}

function foldThumb(landmarks: NormalizedLandmark[]) {
  landmarks[2] = point(0.39, 0.61);
  landmarks[4] = point(0.48, 0.56);
  landmarks[5] = point(0.42, 0.58);
  landmarks[17] = point(0.61, 0.59);
}

describe("hand finger classification", () => {
  it("maps a single raised index finger to forward", () => {
    const landmarks = hand();
    foldThumb(landmarks);
    liftFinger(landmarks, 8, 6);

    expect(countRaisedFingers(landmarks)).toBe(1);
    expect(classifyHands([landmarks]).command).toBe(1);
  });

  it("maps two raised fingers to reverse", () => {
    const landmarks = hand();
    foldThumb(landmarks);
    liftFinger(landmarks, 8, 6);
    liftFinger(landmarks, 12, 10);

    expect(classifyHands([landmarks]).command).toBe(2);
  });

  it("stops for no hand, multiple hands, zero fingers, or more than two", () => {
    const folded = hand();
    foldThumb(folded);
    const three = hand();
    foldThumb(three);
    liftFinger(three, 8, 6);
    liftFinger(three, 12, 10);
    liftFinger(three, 16, 14);

    expect(classifyHands([])).toMatchObject({ state: "no-hand", command: 0 });
    expect(classifyHands([folded]).command).toBe(0);
    expect(classifyHands([folded, folded])).toMatchObject({
      state: "multiple-hands",
      command: 0,
    });
    expect(classifyHands([three]).command).toBe(0);
  });

  it("counts an extended thumb when it clears the palm edge", () => {
    const landmarks = hand();
    landmarks[2] = point(0.42, 0.48);
    landmarks[4] = point(0.23, 0.45);
    landmarks[5] = point(0.43, 0.42);
    landmarks[17] = point(0.61, 0.43);

    expect(countRaisedFingers(landmarks)).toBe(1);
  });

  it("detects index extension when the hand is turned sideways", () => {
    const landmarks = hand();
    foldThumb(landmarks);
    landmarks[0] = point(0.2, 0.5);
    landmarks[9] = point(0.5, 0.5);
    landmarks[5] = point(0.45, 0.43);
    landmarks[17] = point(0.45, 0.61);
    landmarks[6] = point(0.56, 0.43);
    landmarks[8] = point(0.72, 0.43);

    expect(countRaisedFingers(landmarks)).toBe(1);
  });

  it("waits for two matching frames to start motion and stops immediately", () => {
    const stabilizer = new GestureStabilizer();
    expect(stabilizer.update(1)).toBe(0);
    expect(stabilizer.update(1)).toBe(1);
    expect(stabilizer.update(0)).toBe(0);
    expect(stabilizer.update(1)).toBe(0);
  });
});

describe("gesture command transport", () => {
  it("selects Camera and confirms firmware mode before arming", async () => {
    const requests: Array<{ url: string; method: string; body: unknown }> = [];
    let mode = "ps4";
    let armed = false;
    const fetcher: typeof fetch = vi.fn(async (input, init) => {
      const url = String(input);
      const method = init?.method ?? "GET";
      requests.push({ url, method, body: init?.body });
      if (url.endsWith("/gesture/stop")) {
        armed = false;
        return new Response("{}", { status: 202 });
      }
      if (url.endsWith("/gesture/mode")) {
        mode = String(init?.body);
        armed = false;
        return new Response("{}", { status: 202 });
      }
      if (url.endsWith("/gesture/arm")) {
        armed = true;
        return new Response("{}", { status: 202 });
      }
      return new Response(JSON.stringify({ gesture: { mode, armed } }), {
        status: 200,
      });
    });
    const client = new GestureCommandClient(fetcher);

    await client.mode("camera");
    await client.arm();

    expect(requests.map((request) => [request.url, request.body])).toEqual([
      ["/api/robot/gesture/stop", undefined],
      ["/api/robot/gesture/mode", "camera"],
      ["/api/robot/status", undefined],
      ["/api/robot/gesture/arm", undefined],
      ["/api/robot/status", undefined],
    ]);
  });

  it("rejects an unconfirmed arm, queues a stop, and revokes Camera mode", async () => {
    const requests: Array<{ url: string; body: unknown }> = [];
    const onError = vi.fn();
    let mode = "ps4";
    const fetcher: typeof fetch = vi.fn(async (input, init) => {
      const url = String(input);
      requests.push({ url, body: init?.body });
      if (url.endsWith("/gesture/stop")) {
        return new Response("{}", { status: 202 });
      }
      if (url.endsWith("/gesture/mode")) {
        mode = String(init?.body);
        return new Response("{}", { status: 202 });
      }
      if (url.endsWith("/gesture/arm")) {
        return new Response("{}", { status: 202 });
      }
      return new Response(JSON.stringify({ gesture: { mode, armed: false } }), {
        status: 200,
      });
    });
    const client = new GestureCommandClient(fetcher, onError);
    await client.mode("camera");

    await expect(client.arm()).rejects.toThrow(
      "Firmware did not confirm camera mode",
    );
    await vi.waitFor(() =>
      expect(
        requests.some(
          (request) =>
            request.url.endsWith("/gesture/mode") && request.body === "ps4",
        ),
      ).toBe(true),
    );
    expect(
      requests.some((request) => request.url.endsWith("/gesture/stop")),
    ).toBe(true);
    expect(onError).toHaveBeenCalledOnce();
  });

  it("serializes an in-flight command and gives PS4 mode priority", async () => {
    let releaseFirst!: (response: Response) => void;
    let concurrent = 0;
    let maximumConcurrent = 0;
    const requests: Array<{ url: string; body: BodyInit | null | undefined }> =
      [];
    let mode = "ps4";
    let holdNextCommand = false;
    const fetcher: typeof fetch = vi.fn(async (input, init) => {
      concurrent += 1;
      maximumConcurrent = Math.max(maximumConcurrent, concurrent);
      const url = String(input);
      requests.push({ url, body: init?.body });
      if (url.endsWith("/gesture/cmd") && holdNextCommand) {
        holdNextCommand = false;
        await new Promise<Response>((resolve) => {
          releaseFirst = resolve;
        });
      } else if (url.endsWith("/gesture/mode")) {
        mode = String(init?.body);
      }
      concurrent -= 1;
      if (url.endsWith("/status")) {
        return new Response(
          JSON.stringify({ gesture: { mode, armed: false } }),
          { status: 200 },
        );
      }
      return new Response("{}", { status: 202 });
    });
    const client = new GestureCommandClient(fetcher);

    await client.mode("camera");
    requests.length = 0;
    holdNextCommand = true;
    client.command(1);
    await Promise.resolve();
    client.command(2);
    const ps4Mode = client.mode("ps4");
    releaseFirst(new Response("{}", { status: 202 }));
    await ps4Mode;

    expect(requests.map((request) => request.url)).toEqual([
      "/api/robot/gesture/cmd",
      "/api/robot/gesture/stop",
      "/api/robot/gesture/mode",
      "/api/robot/status",
    ]);
    expect(requests[0]?.body).toBe("1");
    expect(requests[2]?.body).toBe("ps4");
    expect(maximumConcurrent).toBe(1);
  });
});

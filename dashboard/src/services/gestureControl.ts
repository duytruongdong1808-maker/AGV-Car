import type { NormalizedLandmark } from "@mediapipe/tasks-vision";

export type MotionGesture = 0 | 1 | 2;
export type HandDetectionState = "no-hand" | "one-hand" | "multiple-hands";

export interface GestureObservation {
  state: HandDetectionState;
  fingerCount: number;
  command: MotionGesture;
}

function distance(
  first: NormalizedLandmark,
  second: NormalizedLandmark,
): number {
  return Math.hypot(first.x - second.x, first.y - second.y);
}

function distanceFromSegment(
  point: NormalizedLandmark,
  start: NormalizedLandmark,
  end: NormalizedLandmark,
): number {
  const dx = end.x - start.x;
  const dy = end.y - start.y;
  const lengthSquared = dx * dx + dy * dy;
  if (lengthSquared === 0) return distance(point, start);
  const projection = Math.max(
    0,
    Math.min(
      1,
      ((point.x - start.x) * dx + (point.y - start.y) * dy) / lengthSquared,
    ),
  );
  return Math.hypot(
    point.x - (start.x + projection * dx),
    point.y - (start.y + projection * dy),
  );
}

export function countRaisedFingers(landmarks: NormalizedLandmark[]): number {
  if (landmarks.length < 21) return 0;

  const wrist = landmarks[0]!;
  const palmCenter = landmarks[9]!;
  const handAxisLength = distance(wrist, palmCenter);
  if (handAxisLength === 0) return 0;
  const axisX = (palmCenter.x - wrist.x) / handAxisLength;
  const axisY = (palmCenter.y - wrist.y) / handAxisLength;
  let count = 0;
  const fingerPairs: ReadonlyArray<readonly [number, number]> = [
    [8, 6],
    [12, 10],
    [16, 14],
    [20, 18],
  ];
  for (const [tip, pip] of fingerPairs) {
    const advance =
      (landmarks[tip]!.x - landmarks[pip]!.x) * axisX +
      (landmarks[tip]!.y - landmarks[pip]!.y) * axisY;
    if (advance > handAxisLength * 0.06) count += 1;
  }

  // Count a thumb only when its tip clears the palm's index-to-pinky edge.
  // Segment distance works for either hand and for a rotated palm.
  const indexBase = landmarks[5]!;
  const pinkyBase = landmarks[17]!;
  const thumbMcp = landmarks[2]!;
  const thumbTip = landmarks[4]!;
  const palmWidth = distance(indexBase, pinkyBase);
  const thumbOutsidePalm =
    distanceFromSegment(thumbTip, indexBase, pinkyBase) > palmWidth * 0.35;
  if (
    palmWidth > 0 &&
    thumbOutsidePalm &&
    distance(thumbTip, thumbMcp) > palmWidth * 0.65
  ) {
    count += 1;
  }

  return count;
}

export function classifyHands(
  hands: NormalizedLandmark[][],
): GestureObservation {
  if (hands.length === 0) {
    return { state: "no-hand", fingerCount: 0, command: 0 };
  }
  if (hands.length !== 1) {
    return { state: "multiple-hands", fingerCount: 0, command: 0 };
  }

  const fingerCount = countRaisedFingers(hands[0]!);
  return {
    state: "one-hand",
    fingerCount,
    command: fingerCount === 1 || fingerCount === 2 ? fingerCount : 0,
  };
}

export class GestureStabilizer {
  private candidate: MotionGesture = 0;
  private consecutiveFrames = 0;

  update(command: MotionGesture): MotionGesture {
    if (command === 0) {
      this.reset();
      return 0;
    }
    if (this.candidate === command) {
      this.consecutiveFrames += 1;
    } else {
      this.candidate = command;
      this.consecutiveFrames = 1;
    }
    return this.consecutiveFrames >= 2 ? command : 0;
  }

  reset(): void {
    this.candidate = 0;
    this.consecutiveFrames = 0;
  }
}

export type GestureControlMode = "ps4" | "camera";

type ArmJob = {
  kind: "arm";
  resolve: () => void;
  reject: (error: Error) => void;
};

type ModeJob = {
  kind: "mode";
  mode: GestureControlMode;
  resolve: () => void;
  reject: (error: Error) => void;
};

type CommandJob = { kind: "command"; count: MotionGesture };
type StopJob = { kind: "stop" };
type Job = ArmJob | ModeJob | CommandJob | StopJob;
type Fetcher = typeof fetch;

const COMMAND_TIMEOUT_MS = 350;
const MODE_CONFIRM_TIMEOUT_MS = 350;

export class GestureCommandClient {
  private pendingArm: ArmJob | null = null;
  private pendingMode: ModeJob | null = null;
  private pendingCommand: CommandJob | null = null;
  private stopPending = false;
  private running = false;
  private activeJob: Job["kind"] | null = null;
  private activeArmReject: ((error: Error) => void) | null = null;
  private activeModeReject: ((error: Error) => void) | null = null;
  private confirmedMode: GestureControlMode = "ps4";

  constructor(
    private readonly fetcher: Fetcher = fetch,
    private readonly onError: (error: Error) => void = () => undefined,
  ) {}

  mode(mode: GestureControlMode): Promise<void> {
    return new Promise((resolve, reject) => {
      this.pendingCommand = null;
      if (this.pendingArm) {
        this.pendingArm.reject(new Error("Mode change cancelled camera arm"));
        this.pendingArm = null;
      }
      if (this.activeJob === "arm") {
        this.activeArmReject?.(new Error("Mode change cancelled camera arm"));
      }
      if (this.pendingMode) {
        this.pendingMode.reject(new Error("Mode request was replaced"));
      }
      if (this.activeJob === "mode") {
        this.activeModeReject?.(new Error("Mode request was replaced"));
      }
      if (mode === "ps4") this.confirmedMode = "ps4";
      this.stopPending = true;
      this.pendingMode = { kind: "mode", mode, resolve, reject };
      void this.pump();
    });
  }

  arm(): Promise<void> {
    return new Promise((resolve, reject) => {
      if (this.confirmedMode !== "camera" || this.pendingMode) {
        reject(new Error("Select Camera mode first"));
        return;
      }
      if (this.pendingArm) {
        this.pendingArm.reject(new Error("Arm request was replaced"));
      }
      this.pendingArm = { kind: "arm", resolve, reject };
      void this.pump();
    });
  }

  command(count: MotionGesture): void {
    if (
      this.confirmedMode !== "camera" ||
      this.stopPending ||
      this.activeJob === "stop" ||
      this.pendingMode ||
      this.activeJob === "mode" ||
      this.pendingArm ||
      this.activeJob === "arm"
    ) {
      return;
    }
    // Keep only the latest un-sent frame. The active HTTP request is never
    // overlapped, so an older moving command cannot arrive after a stop.
    this.pendingCommand = { kind: "command", count };
    void this.pump();
  }

  stop(): void {
    this.pendingCommand = null;
    if (this.pendingArm) {
      this.pendingArm.reject(new Error("Arm request was cancelled"));
      this.pendingArm = null;
    }
    if (this.activeJob === "arm") {
      this.activeArmReject?.(new Error("Arm request was cancelled"));
    }
    if (this.activeJob !== "stop") this.stopPending = true;
    void this.pump();
  }

  private async pump(): Promise<void> {
    if (this.running) return;
    this.running = true;
    try {
      while (
        this.stopPending ||
        this.pendingMode ||
        this.pendingArm ||
        this.pendingCommand
      ) {
        let job: Job;
        if (this.stopPending) {
          this.stopPending = false;
          job = { kind: "stop" };
        } else if (this.pendingArm) {
          job = this.pendingArm;
          this.pendingArm = null;
        } else if (this.pendingMode) {
          job = this.pendingMode;
          this.pendingMode = null;
        } else {
          job = this.pendingCommand!;
          this.pendingCommand = null;
        }

        this.activeJob = job.kind;
        if (job.kind === "arm") this.activeArmReject = job.reject;
        if (job.kind === "mode") this.activeModeReject = job.reject;
        try {
          await this.send(job);
          if (job.kind === "arm") job.resolve();
          if (job.kind === "mode") {
            this.confirmedMode = job.mode;
            job.resolve();
          }
        } catch (cause) {
          const error =
            cause instanceof Error
              ? cause
              : new Error("Gesture request failed");
          if (job.kind === "arm") job.reject(error);
          if (job.kind === "mode") job.reject(error);
          if (job.kind !== "stop") {
            this.pendingCommand = null;
            this.stopPending = true;
            const shouldRevokeCameraMode =
              this.confirmedMode === "camera" ||
              (job.kind === "mode" && job.mode === "camera");
            this.confirmedMode = "ps4";
            if (
              shouldRevokeCameraMode &&
              !(job.kind === "mode" && job.mode === "ps4")
            ) {
              if (this.pendingMode?.mode === "camera") {
                this.pendingMode.reject(
                  new Error("Camera mode cancelled after command failure"),
                );
                this.pendingMode = null;
              }
              if (!this.pendingMode) {
                this.pendingMode = {
                  kind: "mode",
                  mode: "ps4",
                  resolve: () => undefined,
                  reject: () => undefined,
                };
              }
            }
            this.onError(error);
          } else {
            this.onError(error);
          }
        } finally {
          this.activeJob = null;
          this.activeArmReject = null;
          this.activeModeReject = null;
        }
      }
    } finally {
      this.running = false;
    }
  }

  private async send(job: Job): Promise<void> {
    const controller = new AbortController();
    const timeout = globalThis.setTimeout(
      () => controller.abort(),
      job.kind === "stop" ? COMMAND_TIMEOUT_MS : 800,
    );
    const headers: Record<string, string> = { Accept: "application/json" };
    let path: string;
    let body: string | undefined;
    if (job.kind === "mode") {
      path = "/api/robot/gesture/mode";
      headers["Content-Type"] = "text/plain;charset=UTF-8";
      body = job.mode;
    } else if (job.kind === "arm") {
      path = "/api/robot/gesture/arm";
    } else if (job.kind === "command") {
      path = "/api/robot/gesture/cmd";
      headers["Content-Type"] = "text/plain;charset=UTF-8";
      body = String(job.count);
    } else {
      path = "/api/robot/gesture/stop";
    }

    try {
      const response = await this.fetcher(path, {
        method: "POST",
        headers,
        body,
        cache: "no-store",
        signal: controller.signal,
      });
      if (!response.ok) {
        const detail = await response.text().catch(() => "");
        throw new Error(detail || `Robot returned HTTP ${response.status}`);
      }
      if (job.kind === "mode") {
        await this.waitForFirmwareStatus(job.mode, false, controller.signal);
      } else if (job.kind === "arm") {
        await this.waitForFirmwareStatus("camera", true, controller.signal);
      }
    } finally {
      globalThis.clearTimeout(timeout);
    }
  }

  private async waitForFirmwareStatus(
    mode: GestureControlMode,
    requireArmed: boolean,
    signal: AbortSignal,
  ): Promise<void> {
    const deadline = Date.now() + MODE_CONFIRM_TIMEOUT_MS;
    while (Date.now() < deadline) {
      const response = await this.fetcher("/api/robot/status", {
        method: "GET",
        headers: { Accept: "application/json" },
        cache: "no-store",
        signal,
      });
      if (!response.ok) {
        throw new Error(`Robot returned HTTP ${response.status} while arming`);
      }
      const status = (await response.json()) as {
        gesture?: { mode?: unknown; armed?: unknown };
      };
      if (
        status.gesture?.mode === mode &&
        (!requireArmed
          ? mode !== "ps4" || status.gesture?.armed === false
          : status.gesture?.armed === true)
      ) {
        return;
      }
      await new Promise((resolve) => globalThis.setTimeout(resolve, 25));
    }
    throw new Error(
      "Firmware did not confirm " +
        mode +
        " mode within " +
        MODE_CONFIRM_TIMEOUT_MS +
        " ms",
    );
  }
}

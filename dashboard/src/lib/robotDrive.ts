import type { Pose } from "../types/telemetry";

export interface DriveState {
  version: 2;
  auto_locked: boolean;
  drive_mode: "manual" | "auto";
  linked: boolean;
  armed: boolean;
  lease_age_ms: number | null;
  stop_reason: string;
  rtt_ms_p95: number | null;
  loss: number;
  state_age_s: number | null;
  boot_id: number | null;
  returning_home: boolean;
  home: Pose | null;
}

// Firmware stop reasons that get a plain-language explanation.
const STOP_MESSAGES: Record<string, string> = {
  ps4_takeover: "PS4 took over",
  ps4_estop: "Stopped by PS4 X",
  odom_fault:
    "Stopped: IMU/odometry fault — check sensors, re-arm to continue",
  battery_low:
    "Battery low — Auto and return home are off; charge, then re-arm",
  proximity_stop:
    "Obstacle too close — onboard LiDAR is holding motion in that direction",
};

export function driveStopMessage(reason: string | undefined): string | undefined {
  return reason !== undefined && Object.hasOwn(STOP_MESSAGES, reason)
    ? STOP_MESSAGES[reason]
    : undefined;
}

function isNumber(value: unknown): value is number {
  return typeof value === "number" && Number.isFinite(value);
}

export function parseDriveState(payload: unknown): DriveState | null {
  if (!payload || typeof payload !== "object") return null;
  const state = payload as Partial<DriveState>;
  if (
    state.version !== 2 ||
    typeof state.auto_locked !== "boolean" ||
    (state.drive_mode !== "manual" && state.drive_mode !== "auto") ||
    typeof state.linked !== "boolean" ||
    typeof state.armed !== "boolean" ||
    typeof state.returning_home !== "boolean" ||
    typeof state.stop_reason !== "string" ||
    !isNumber(state.loss) ||
    ![
      state.lease_age_ms,
      state.rtt_ms_p95,
      state.state_age_s,
      state.boot_id,
    ].every((value) => value === null || isNumber(value))
  )
    return null;

  const home = state.home;
  return {
    ...(state as DriveState),
    home:
      home && isNumber(home.x) && isNumber(home.y) && isNumber(home.yaw)
        ? home
        : null,
  };
}

type DriveAction =
  | "claim_operator"
  | "release_operator"
  | "drive_arm"
  | "drive_disarm"
  | "soft_stop"
  | "cancel_navigation"
  | "return_home"
  | "cancel_return_home"
  | "set_home"
  | "start_exploration"
  | "pause_exploration"
  | "resume_exploration"
  | "cancel_exploration";

export type DriveCommand =
  | { type: DriveAction }
  | { type: "set_drive_mode"; mode: DriveState["drive_mode"] }
  | ({ type: "navigate_goal" } & Pose)
  | {
      type: "teleop_heartbeat";
      vx: number;
      vy: number;
      wz: number;
      deadman: boolean;
    };

export function driveMessage(
  { type, ...fields }: DriveCommand,
  requestId: string,
) {
  return { type, requestId, ...fields };
}

export const stopCommands = [
  { type: "soft_stop" },
  { type: "drive_disarm" },
  { type: "cancel_navigation" },
] as const;

export const drivePad = [
  { key: "w", label: "Forward" },
  { key: "s", label: "Back" },
  { key: "a", label: "Strafe left" },
  { key: "d", label: "Strafe right" },
  { key: "q", label: "Turn left" },
  { key: "e", label: "Turn right" },
] as const;

type DriveKey = (typeof drivePad)[number]["key"];
const MAX_TRANSLATION = 0.35;
const MAX_YAW = 1.2;

export function teleopHeartbeat(keys: readonly DriveKey[]): DriveCommand {
  const forward = Number(keys.includes("w")) - Number(keys.includes("s"));
  const strafe = Number(keys.includes("a")) - Number(keys.includes("d"));
  const yaw = Number(keys.includes("q")) - Number(keys.includes("e"));
  const speed = MAX_TRANSLATION / Math.max(1, Math.hypot(forward, strafe));
  return {
    type: "teleop_heartbeat",
    vx: forward * speed,
    vy: strafe * speed,
    wz: yaw * MAX_YAW,
    deadman: keys.length > 0,
  };
}

export function attachHoldToDrive(
  target: EventTarget,
  hasFocus: () => boolean,
  send: (command: DriveCommand) => void,
) {
  const keys = new Map<string, DriveKey>();
  let pad: DriveKey | null = null;
  let timer: ReturnType<typeof setInterval> | undefined;

  const release = () => {
    keys.clear();
    pad = null;
    if (timer === undefined) return;
    clearInterval(timer);
    timer = undefined;
    send(teleopHeartbeat([]));
  };
  const tick = () => {
    if (!hasFocus()) {
      release();
      return;
    }
    const activeKeys = [...keys.values()];
    if (pad) activeKeys.push(pad);
    send(teleopHeartbeat(activeKeys));
  };
  const start = () => {
    if (timer !== undefined) return;
    timer = setInterval(tick, 100);
    tick();
  };
  const keydown = (event: Event) => {
    const key = event as KeyboardEvent;
    if (key.repeat || key.altKey || key.ctrlKey || key.metaKey || !hasFocus())
      return;
    const element = key.target as HTMLElement | null;
    if (
      element?.isContentEditable ||
      element?.closest?.("input, textarea, select")
    )
      return;
    const direction = drivePad.find(
      ({ key: value }) => value === key.key.toLowerCase(),
    );
    if (!direction) return;
    key.preventDefault();
    keys.set(key.code || direction.key, direction.key);
    start();
  };
  const keyup = (event: Event) => {
    const key = event as KeyboardEvent;
    if (keys.has(key.code || key.key.toLowerCase())) release();
  };

  target.addEventListener("keydown", keydown);
  target.addEventListener("keyup", keyup);
  target.addEventListener("blur", release);
  return {
    press(key: DriveKey) {
      if (!hasFocus() || pad) return;
      pad = key;
      start();
    },
    release,
    dispose() {
      target.removeEventListener("keydown", keydown);
      target.removeEventListener("keyup", keyup);
      target.removeEventListener("blur", release);
      release();
    },
  };
}

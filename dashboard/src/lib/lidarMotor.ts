/** LiDAR motor state the ROS gateway relays from the radar bridge. */
export type LidarMotorState =
  | { available: false; error: string }
  | {
      available: true;
      connected: boolean;
      ready: boolean;
      motor: string;
      controlSource: string;
      pending: string | null;
      error: string;
    };

export type LidarMotorAction = "start" | "stop";

export function parseLidarMotor(payload: unknown): LidarMotorState | null {
  if (!payload || typeof payload !== "object") return null;
  const value = payload as Record<string, unknown>;
  if (value.available === false)
    return {
      available: false,
      error: typeof value.error === "string" ? value.error : "",
    };
  if (
    value.available !== true ||
    typeof value.connected !== "boolean" ||
    typeof value.ready !== "boolean" ||
    typeof value.motor !== "string" ||
    typeof value.controlSource !== "string" ||
    (value.pending !== null && typeof value.pending !== "string") ||
    typeof value.error !== "string"
  )
    return null;
  return {
    available: true,
    connected: value.connected,
    ready: value.ready,
    motor: value.motor,
    controlSource: value.controlSource,
    pending: value.pending,
    error: value.error,
  };
}

const OWNER: Record<string, string> = {
  ps4: "PS4",
  wifi: "dashboard",
  usb: "USB radar",
};

export interface LidarMotorView {
  status: string;
  action: LidarMotorAction;
  button: string;
  disabled: boolean;
  error: string;
}

export function lidarMotorView(
  state: LidarMotorState,
  busy: boolean,
): LidarMotorView {
  if (!state.available)
    return {
      status: "Radar bridge unavailable",
      action: "start",
      button: "Start LiDAR",
      disabled: true,
      error: state.error,
    };
  const running = state.motor === "RUN";
  const action: LidarMotorAction = running ? "stop" : "start";
  const button = running ? "Stop LiDAR" : "Start LiDAR";
  if (!state.connected || !state.ready)
    return {
      status: "Radar not connected to robot",
      action,
      button,
      disabled: true,
      error: state.error,
    };
  if (state.pending)
    return {
      status: state.pending === "start" ? "Starting…" : "Stopping…",
      action,
      button,
      disabled: true,
      error: state.error,
    };
  const owner = OWNER[state.controlSource];
  return {
    status: running
      ? `Running${owner ? ` · started from ${owner}` : ""}`
      : "Stopped",
    action,
    button,
    disabled: busy,
    error: state.error,
  };
}

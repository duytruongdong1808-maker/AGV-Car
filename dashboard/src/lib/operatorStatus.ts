import { describeMotionForSource } from "./format";
import type {
  ConnectionState,
  DataSource,
  RobotTelemetry,
} from "../types/telemetry";

export type OperatorStatusTone = "good" | "warn" | "bad" | "neutral" | "info";

export interface OperatorReadout {
  label: string;
  detail: string;
  tone: OperatorStatusTone;
}

export interface OperatorStatusSnapshot {
  connection: OperatorReadout;
  freshness: OperatorReadout;
  robot: OperatorReadout;
  fault: OperatorReadout;
  motion: OperatorReadout;
}

export interface OperatorStatusInput {
  connection: ConnectionState;
  source: DataSource;
  endpoint: string;
  telemetry: RobotTelemetry | null;
  lastPacketAt: number | null;
  now: number;
}

export interface ControlSelectionInput {
  localControl: boolean;
  controlMode: "ps4" | "camera";
  fresh: boolean;
  ps4Connected: boolean | null | undefined;
  armed: boolean;
  firmwareConfirmed: boolean;
}

const STALE_AFTER_MS = 1_600;

export function describeControlSelection({
  localControl,
  controlMode,
  fresh,
  ps4Connected,
  armed,
  firmwareConfirmed,
}: ControlSelectionInput): string {
  if (!localControl) return "ROS session is read-only";
  if (controlMode === "camera")
    return armed && firmwareConfirmed
      ? "Camera lease active"
      : "Camera selected · disarmed";
  if (fresh && ps4Connected === true) return "PS4 control active";
  if (!fresh) return "PS4 selected · awaiting live confirmation";
  if (ps4Connected === false) return "PS4 selected · controller not connected";
  return "PS4 selected · controller status unknown";
}

function pretty(value: string): string {
  return value
    .replace(/[-_/]+/g, " ")
    .replace(/\b\w/g, (letter) => letter.toUpperCase());
}

function present(value: string | null | undefined): value is string {
  return Boolean(value?.trim());
}

function isClear(value: string | null | undefined): boolean {
  return (
    present(value) &&
    /^(none|clear|ok|no fault|no stop reason)$/i.test(value.trim())
  );
}

function telemetryIsFresh({
  connection,
  telemetry,
  lastPacketAt,
  now,
}: Pick<
  OperatorStatusInput,
  "connection" | "telemetry" | "lastPacketAt" | "now"
>): boolean {
  return (
    connection === "connected" &&
    telemetry !== null &&
    lastPacketAt !== null &&
    now - lastPacketAt <= STALE_AFTER_MS
  );
}

export function buildOperatorStatus(
  input: OperatorStatusInput,
): OperatorStatusSnapshot {
  const { connection, source, endpoint, telemetry, lastPacketAt, now } = input;
  const fresh = telemetryIsFresh(input);

  const connectionReadout: OperatorReadout =
    connection === "connected"
      ? { label: "Connected", detail: endpoint, tone: "good" }
      : connection === "connecting"
        ? { label: "Connecting", detail: endpoint, tone: "warn" }
        : connection === "stale"
          ? { label: "Data stale", detail: endpoint, tone: "warn" }
          : { label: "Disconnected", detail: endpoint, tone: "bad" };

  let freshness: OperatorReadout;
  if (connection === "connecting") {
    freshness = {
      label: "Waiting for data",
      detail: "No robot snapshot received yet",
      tone: "neutral",
    };
  } else if (connection === "disconnected") {
    freshness = {
      label: "Unavailable",
      detail: "Live robot data is not available",
      tone: "bad",
    };
  } else if (connection === "stale") {
    freshness = {
      label: "Stale",
      detail: "Waiting for a new valid sample",
      tone: "warn",
    };
  } else if (!telemetry || lastPacketAt === null) {
    freshness = {
      label: "Awaiting snapshot",
      detail: "Connection is open, but no valid telemetry arrived",
      tone: "warn",
    };
  } else if (!fresh) {
    const ageSeconds = Math.floor(Math.max(0, now - lastPacketAt) / 1_000);
    freshness = {
      label: "Stale",
      detail: `Last valid sample ${ageSeconds}s ago`,
      tone: "warn",
    };
  } else {
    const ageSeconds = Math.floor(Math.max(0, now - lastPacketAt) / 1_000);
    freshness = {
      label: "Fresh",
      detail:
        ageSeconds === 0
          ? "Received less than 1s ago"
          : `Received ${ageSeconds}s ago`,
      tone: "good",
    };
  }

  let robot: OperatorReadout;
  let fault: OperatorReadout;
  let motion: OperatorReadout;

  if (!fresh || !telemetry) {
    robot = {
      label: "No live state",
      detail: "Waiting for a current robot snapshot",
      tone: "neutral",
    };
    fault = {
      label: "Unavailable",
      detail: "Fault and stop details need current telemetry",
      tone: "neutral",
    };
    motion = {
      label: "No live motion",
      detail: "A current velocity sample is not available",
      tone: "neutral",
    };
  } else {
    const state = telemetry.state;
    const activeFault = present(telemetry.fault) && !isClear(telemetry.fault);
    const activeStop =
      present(telemetry.stopReason) && !isClear(telemetry.stopReason);

    const rosSpeed =
      source === "ros2" && telemetry.velocity
        ? Math.hypot(
            telemetry.velocity.vx,
            telemetry.velocity.vy,
            telemetry.velocity.wz,
          )
        : null;

    robot =
      source === "ros2"
        ? rosSpeed === null
          ? {
              label: "Unknown",
              detail: "ROS velocity was not reported",
              tone: "neutral",
            }
          : {
              label: rosSpeed > 0.01 ? "Moving" : "Stationary",
              detail: "Inferred from ROS odometry",
              tone: "info",
            }
        : activeFault
          ? { label: "Fault", detail: pretty(telemetry.fault!), tone: "bad" }
          : activeStop
            ? {
                label: "Stopped",
                detail: pretty(telemetry.stopReason!),
                tone: "warn",
              }
            : present(state)
              ? {
                  label: pretty(state),
                  detail: "Current firmware state",
                  tone:
                    state.toLowerCase() === "ready" ||
                    state.toLowerCase() === "driving"
                      ? "good"
                      : state.toLowerCase().includes("fault") ||
                          state.toLowerCase().includes("error")
                        ? "bad"
                        : "warn",
                }
              : {
                  label: "Unknown",
                  detail: "Robot state was not reported",
                  tone: "neutral",
                };

    if (source === "ros2") {
      fault = {
        label: "Not reported",
        detail: "ROS telemetry does not include firmware fault codes",
        tone: "neutral",
      };
    } else if (activeFault) {
      fault = {
        label: `Fault · ${pretty(telemetry.fault!)}`,
        detail: "Inspect Diagnostics before operating",
        tone: "bad",
      };
    } else if (activeStop) {
      fault = {
        label: `Stopped · ${pretty(telemetry.stopReason!)}`,
        detail: isClear(telemetry.fault)
          ? "No active firmware fault"
          : "Fault state not reported",
        tone: "warn",
      };
    } else if (isClear(telemetry.fault) && isClear(telemetry.stopReason)) {
      fault = {
        label: "No active fault",
        detail: "No stop reason reported",
        tone: "good",
      };
    } else if (isClear(telemetry.fault)) {
      fault = {
        label: "Fault clear",
        detail: "Stop reason was not reported",
        tone: "neutral",
      };
    } else {
      fault = {
        label: "Unknown",
        detail: "Firmware did not report fault and stop status",
        tone: "neutral",
      };
    }

    const motionValue = telemetry.command ?? telemetry.velocity;
    const motionType = telemetry.command ? "commanded" : "measured";
    motion = motionValue
      ? {
          label: describeMotionForSource(motionValue, source, motionType),
          detail: telemetry.command
            ? "Commanded velocity"
            : source === "ros2"
              ? "Measured ROS odometry"
              : "Measured ESP32 odometry",
          tone: "info",
        }
      : {
          label: "No motion data",
          detail: "The current snapshot has no velocity sample",
          tone: "neutral",
        };
  }

  return {
    connection: connectionReadout,
    freshness,
    robot,
    fault,
    motion,
  };
}

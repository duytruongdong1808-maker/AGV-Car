import { useCallback, useEffect, useRef, useState } from "react";
import {
  normalizeFirmwareStatus,
  normalizeRosSnapshot,
} from "../services/robotTelemetry";
import {
  parseLidarMotor,
  type LidarMotorAction,
} from "../lib/lidarMotor";
import {
  driveMessage,
  parseDriveState,
  type DriveCommand,
} from "../lib/robotDrive";
import {
  connectRosGateway,
  type RosGatewayController,
} from "../services/rosGatewayConnection";
import type {
  RobotTelemetry,
  RosSessionMode,
  TelemetryState,
  TrendSample,
} from "../types/telemetry";

const STALE_AFTER_MS = 1_600;
const DRIVE_STATE_STALE_AFTER_MS = 1_000;
const MAX_SAMPLES = 90;
const LIDAR_COMMAND_TIMEOUT_MS = 4_000;
const DRIVE_COMMAND_TIMEOUT_MS = 4_000;
// Longer than the gateway's 15 s save_map deadline so its error text arrives first.
const SAVE_MAP_TIMEOUT_MS = 16_000;

export function applyHardwareMessage(
  state: TelemetryState,
  payload: unknown,
  now: number,
): TelemetryState {
  const status = (payload as { status?: unknown } | null)?.status;
  return {
    ...state,
    hardware:
      status && typeof status === "object" && !Array.isArray(status)
        ? normalizeFirmwareStatus(status, now)
        : null,
  };
}

export function markRosTelemetryStale(
  previous: TelemetryState,
  error: string,
): TelemetryState {
  return {
    ...previous,
    connection: "stale",
    telemetry: null,
    lastPacketAt: null,
    error,
  };
}

export const MISSING_GATEWAY_TOKEN =
  "This is the ROS gateway, but the link has no session token. Open the private URL printed by the running gateway (http://127.0.0.1:8765/#token=…).";

export const MISSING_GATEWAY_URL =
  "Open the private gateway URL printed by the running gateway (http://127.0.0.1:8765/#token=...).";

/** Only the private gateway link carries the token. */
export function gatewaySession(
  port: string,
  hash: string,
): { token: string | null } {
  if (port !== "8765") return { token: null };
  return {
    token: new URLSearchParams(hash.slice(1)).get("token"),
  };
}

export interface RobotTelemetryControls {
  /** ROS sessions only: resolves with an error message, or null on success. */
  sendLidarMotor: (action: LidarMotorAction) => Promise<string | null>;
  saveMap: () => Promise<string | null>;
  sendDriveCommand: (command: DriveCommand) => Promise<string | null>;
}

export function useRobotTelemetry(): TelemetryState & RobotTelemetryControls {
  const { token: gatewayToken } = gatewaySession(
    window.location.port,
    window.location.hash,
  );
  const historyRef = useRef<TrendSample[]>([]);
  const gatewayRef = useRef<RosGatewayController | null>(null);
  const pendingAcks = useRef(new Map<string, (error: string | null) => void>());
  const nextRequest = useRef(0);
  const [state, setState] = useState<TelemetryState>({
    connection: window.location.port === "8765" ? "connecting" : "disconnected",
    source: "ros2",
    telemetry: null,
    history: [],
    lastPacketAt: null,
    error: window.location.port === "8765" ? null : MISSING_GATEWAY_URL,
  });

  useEffect(() => {
    let active = true;
    let staleTimer: ReturnType<typeof setInterval> | undefined;
    let driveStateTimer: ReturnType<typeof setTimeout> | undefined;

    const acceptSnapshot = (telemetry: RobotTelemetry, mode?: RosSessionMode) => {
      const receivedAt = Date.now();
      const stamped = { ...telemetry, receivedAt };
      if (stamped.velocity) {
        historyRef.current = [
          ...historyRef.current,
          { ...stamped.velocity, time: receivedAt },
        ].slice(-MAX_SAMPLES);
      }
      setState((previous) => ({
        ...previous,
        connection: "connected",
        telemetry: stamped,
        mode,
        history: historyRef.current,
        lastPacketAt: receivedAt,
        error: null,
      }));
    };

    if (window.location.port !== "8765") return;
    if (!gatewayToken) {
      setState((previous) => ({
        ...previous,
        connection: "disconnected",
        error: MISSING_GATEWAY_TOKEN,
      }));
      return;
    }

    if (gatewayToken) {
      const protocol = window.location.protocol === "https:" ? "wss:" : "ws:";
      let lastSnapshotAt = 0;
      let authenticatedAt = 0;

      const markInvalid = (error: string, mode?: RosSessionMode) => {
        lastSnapshotAt = 0;
        authenticatedAt = 0;
        if (!active) return;
        setState((previous) => ({
          ...markRosTelemetryStale(previous, error),
          mode: mode ?? previous.mode,
        }));
      };
      const disconnect = connectRosGateway({
        url: `${protocol}//${window.location.host}/ws`,
        token: gatewayToken,
        handlers: {
          onAuthenticated: () => {
            authenticatedAt = Date.now();
            if (!active) return;
            setState((previous) => ({
              ...previous,
              connection: "connected",
              telemetry: null,
              lastPacketAt: null,
              error: null,
            }));
          },
          onMessage: (data) => {
            let message: { type?: string; payload?: unknown } | null;
            try {
              message = JSON.parse(String(data)) as typeof message;
            } catch {
              markInvalid("Invalid message from ROS gateway");
              return;
            }
            if (message?.type === "hardware_status") {
              const now = Date.now();
              if (active)
                setState((previous) =>
                  applyHardwareMessage(previous, message.payload, now),
                );
              return;
            }
            if (message?.type === "lidar_motor") {
              const lidarMotor = parseLidarMotor(message.payload);
              if (active) setState((previous) => ({ ...previous, lidarMotor }));
              return;
            }
            if (message?.type === "drive_state") {
              if (!active) return;
              const driveState = parseDriveState(message.payload);
              clearTimeout(driveStateTimer);
              setState((previous) => ({ ...previous, driveState }));
              if (driveState) {
                driveStateTimer = setTimeout(() => {
                  setState((previous) => ({ ...previous, driveState: null }));
                }, DRIVE_STATE_STALE_AFTER_MS);
              }
              return;
            }
            if (message?.type === "ack") {
              const ack = message as {
                requestId?: string;
                ok?: boolean;
                error?: string;
              };
              const resolve = ack.requestId
                ? pendingAcks.current.get(ack.requestId)
                : undefined;
              if (resolve && ack.requestId) {
                pendingAcks.current.delete(ack.requestId);
                resolve(
                  ack.error ??
                    (ack.ok === false ? "ROS gateway rejected the command" : null),
                );
              }
              return;
            }
            if (message?.type !== "snapshot") return;
            // The gateway reports its mode even while the map is invalid.
            const reportedMode = (message.payload as { mode?: unknown } | null)
              ?.mode;
            const mode =
              reportedMode === "robot" || reportedMode === "simulation"
                ? reportedMode
                : undefined;
            const snapshot = normalizeRosSnapshot(message.payload);
            if (snapshot) {
              lastSnapshotAt = Date.now();
              if (active) acceptSnapshot(snapshot, mode);
            } else {
              markInvalid(
                "Invalid ROS snapshot. Waiting for valid pose, velocity, and occupancy map data.",
                mode,
              );
            }
          },
          onDisconnected: (error) => {
            // Reset freshness so the stale timer cannot relabel a closed
            // socket as merely "stale".
            lastSnapshotAt = 0;
            authenticatedAt = 0;
            if (!active) return;
            clearTimeout(driveStateTimer);
            setState((previous) => ({
              ...previous,
              connection: "disconnected",
              telemetry: null,
              hardware: null,
              lidarMotor: null,
              driveState: null,
              lastPacketAt: null,
              error,
            }));
          },
        },
      });
      gatewayRef.current = disconnect;
      staleTimer = setInterval(() => {
        const latest = lastSnapshotAt || authenticatedAt;
        if (!active || latest === 0 || Date.now() - latest <= STALE_AFTER_MS)
          return;
        lastSnapshotAt = 0;
        authenticatedAt = 0;
        setState((previous) => ({
          ...previous,
          connection: "stale",
          telemetry: null,
          lastPacketAt: null,
          error: "No fresh ROS telemetry",
        }));
      }, 300);

      return () => {
        active = false;
        if (staleTimer) clearInterval(staleTimer);
        clearTimeout(driveStateTimer);
        disconnect();
        gatewayRef.current = null;
      };
    }

  }, [gatewayToken]);

  const sendCommand = useCallback(
    (
      command:
        | DriveCommand
        | { type: "lidar_motor"; action: LidarMotorAction }
        | { type: "save_map" },
    ) =>
      new Promise<string | null>((resolve) => {
        nextRequest.current += 1;
        const { type } = command;
        const prefix =
          type === "lidar_motor" ? "lidar" : type === "save_map" ? "map" : "drive";
        const requestId = `${prefix}-${nextRequest.current}`;
        const message =
          command.type === "lidar_motor"
            ? { type, requestId, action: command.action }
            : command.type === "save_map"
              ? { type, requestId }
              : driveMessage(command, requestId);
        const sent = gatewayRef.current?.send(message);
        if (!sent) {
          resolve("Not connected to the ROS gateway");
          return;
        }
        if (type === "teleop_heartbeat") {
          resolve(null);
          return;
        }
        const timeout =
          type === "save_map"
            ? SAVE_MAP_TIMEOUT_MS
            : type === "lidar_motor"
              ? LIDAR_COMMAND_TIMEOUT_MS
              : DRIVE_COMMAND_TIMEOUT_MS;
        const timer = setTimeout(() => {
          pendingAcks.current.delete(requestId);
          resolve("No reply from the ROS gateway");
        }, timeout);
        pendingAcks.current.set(requestId, (error) => {
          clearTimeout(timer);
          resolve(error);
        });
      }),
    [],
  );
  const sendLidarMotor = useCallback(
    (action: LidarMotorAction) => sendCommand({ type: "lidar_motor", action }),
    [sendCommand],
  );
  const saveMap = useCallback(() => sendCommand({ type: "save_map" }), [sendCommand]);

  return { ...state, sendLidarMotor, saveMap, sendDriveCommand: sendCommand };
}

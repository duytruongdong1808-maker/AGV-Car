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
import { parseExplorationState } from "../lib/exploration";
import {
  parseMapManagerState,
  type InitialPoseEstimate,
  type MapAlignmentPose,
} from "../lib/mapManager";
import { applyOperatorState, parseOperatorSession } from "../lib/operatorSession";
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
const OPERATOR_STATE_STALE_AFTER_MS = 700;
const MAX_SAMPLES = 90;
const LIDAR_COMMAND_TIMEOUT_MS = 4_000;
const DRIVE_COMMAND_TIMEOUT_MS = 4_000;
// The map saver takes up to 15 s; map loading has a 10 s server/map-update guard.
const SAVE_MAP_TIMEOUT_MS = 16_000;
const EXTEND_MAP_TIMEOUT_MS = 30_000;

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

export const MISSING_GATEWAY_URL =
  "Open the dashboard from the running ROS gateway: http://127.0.0.1:8765/";

/** Only a page served by the gateway can reach its WebSocket. */
const onGateway = () => window.location.port === "8765";

export interface RobotTelemetryControls {
  /** ROS sessions only: resolves with an error message, or null on success. */
  sendLidarMotor: (action: LidarMotorAction) => Promise<string | null>;
  saveMap: () => Promise<string | null>;
  loadMap: (name: string) => Promise<string | null>;
  previewMap: (name: string) => Promise<string | null>;
  extendMap: (
    name: string,
    mapId: string,
    pose: MapAlignmentPose,
  ) => Promise<string | null>;
  setInitialPose: (pose: InitialPoseEstimate) => Promise<string | null>;
  sendDriveCommand: (command: DriveCommand) => Promise<string | null>;
}

export function useRobotTelemetry(): TelemetryState & RobotTelemetryControls {
  const historyRef = useRef<TrendSample[]>([]);
  const gatewayRef = useRef<RosGatewayController | null>(null);
  const pendingAcks = useRef(new Map<string, (error: string | null) => void>());
  const nextRequest = useRef(0);
  const operatorSessionRef = useRef<TelemetryState["operatorSession"]>(null);
  const [state, setState] = useState<TelemetryState>({
    connection: onGateway() ? "connecting" : "disconnected",
    source: "ros2",
    telemetry: null,
    history: [],
    lastPacketAt: null,
    error: onGateway() ? null : MISSING_GATEWAY_URL,
    operatorSession: null,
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

    if (!onGateway()) return;

    {
      const protocol = window.location.protocol === "https:" ? "wss:" : "ws:";
      let lastSnapshotAt = 0;
      let connectedAt = 0;
      let lastOperatorStateAt = 0;

      const markInvalid = (error: string, mode?: RosSessionMode) => {
        lastSnapshotAt = 0;
        connectedAt = 0;
        if (!active) return;
        setState((previous) => ({
          ...markRosTelemetryStale(previous, error),
          mode: mode ?? previous.mode,
        }));
      };
      const disconnect = connectRosGateway({
        url: `${protocol}//${window.location.host}/ws`,
        handlers: {
          onConnected: () => {
            connectedAt = Date.now();
            lastOperatorStateAt = 0;
            operatorSessionRef.current = null;
            if (!active) return;
            setState((previous) => ({
              ...previous,
              connection: "connected",
              telemetry: null,
              operatorSession: null,
              explorationState: null,
              mapManager: null,
              lastPacketAt: null,
              error: null,
            }));
          },
          onMessage: (data) => {
            let message:
              | { type?: string; payload?: unknown; version?: unknown }
              | null;
            try {
              message = JSON.parse(String(data)) as typeof message;
            } catch {
              markInvalid("Invalid message from ROS gateway");
              return;
            }
            if (message?.type === "operator_session") {
              const operatorSession = parseOperatorSession(message.payload);
              if (active && operatorSession) {
                lastOperatorStateAt = Date.now();
                operatorSessionRef.current = operatorSession;
                setState((previous) => ({ ...previous, operatorSession }));
              }
              return;
            }
            if (message?.type === "operator_state") {
              const payload = message.payload as { operator?: unknown } | null;
              const previous = operatorSessionRef.current ?? null;
              const operatorSession = applyOperatorState(
                previous,
                payload?.operator,
              );
              const valid = operatorSession !== null && operatorSession !== previous;
              lastOperatorStateAt = valid ? Date.now() : 0;
              operatorSessionRef.current = valid ? operatorSession : null;
              if (active) {
                setState((previousState) => ({
                  ...previousState,
                  operatorSession: valid ? operatorSession : null,
                }));
              }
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
            if (message?.type === "exploration_state") {
              const explorationState =
                message.version === 1
                  ? parseExplorationState(message.payload)
                  : null;
              if (active)
                setState((previous) => ({ ...previous, explorationState }));
              return;
            }
            if (message?.type === "map_manager") {
              const mapManager =
                message.version === 1 ? parseMapManagerState(message.payload) : null;
              if (active) setState((previous) => ({ ...previous, mapManager }));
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
              const payload = message.payload as { operator?: unknown } | null;
              const previous = operatorSessionRef.current ?? null;
              const operatorSession = applyOperatorState(
                previous,
                payload?.operator,
              );
              const validOperatorState =
                operatorSession !== null && operatorSession !== previous;
              if (validOperatorState) lastOperatorStateAt = Date.now();
              operatorSessionRef.current = validOperatorState
                ? operatorSession
                : null;
              lastSnapshotAt = Date.now();
              if (active) {
                setState((previousState) => ({
                  ...previousState,
                  operatorSession: validOperatorState ? operatorSession : null,
                }));
                acceptSnapshot(snapshot, mode);
              }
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
            connectedAt = 0;
            lastOperatorStateAt = 0;
            operatorSessionRef.current = null;
            if (!active) return;
            clearTimeout(driveStateTimer);
            setState((previous) => ({
              ...previous,
              connection: "disconnected",
              telemetry: null,
              hardware: null,
              lidarMotor: null,
              driveState: null,
              operatorSession: null,
              explorationState: null,
              mapManager: null,
              lastPacketAt: null,
              error,
            }));
          },
        },
      });
      gatewayRef.current = disconnect;
      staleTimer = setInterval(() => {
        if (
          active &&
          lastOperatorStateAt > 0 &&
          Date.now() - lastOperatorStateAt > OPERATOR_STATE_STALE_AFTER_MS
        ) {
          lastOperatorStateAt = 0;
          operatorSessionRef.current = null;
          setState((previous) => ({ ...previous, operatorSession: null }));
        }
        const latest = lastSnapshotAt || connectedAt;
        if (!active || latest === 0 || Date.now() - latest <= STALE_AFTER_MS)
          return;
        lastSnapshotAt = 0;
        connectedAt = 0;
        setState((previous) => ({
          ...previous,
          connection: "stale",
          telemetry: null,
          lastPacketAt: null,
          error: "No fresh ROS telemetry",
          mapManager: null,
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

  }, []);

  const sendCommand = useCallback(
    (
      command:
        | DriveCommand
        | { type: "lidar_motor"; action: LidarMotorAction }
        | { type: "save_map" }
        | { type: "load_map"; name: string }
        | { type: "preview_map"; name: string }
        | ({ type: "extend_map"; name: string; map_id: string } & MapAlignmentPose)
        | ({ type: "set_initial_pose" } & InitialPoseEstimate),
    ) =>
      new Promise<string | null>((resolve) => {
        if (
          command.type !== "claim_operator" &&
          !operatorSessionRef.current?.ownsControl
        ) {
          resolve("Dashboard is read-only until it owns operator control");
          return;
        }
        nextRequest.current += 1;
        const { type } = command;
        const prefix =
          type === "claim_operator" || type === "release_operator"
            ? "operator"
            : type === "lidar_motor"
            ? "lidar"
            : type === "set_initial_pose"
              ? "pose"
              : type === "save_map" || type === "load_map" || type === "preview_map" || type === "extend_map"
                ? "map"
                : "drive";
        const requestId = `${prefix}-${nextRequest.current}`;
        const message =
          command.type === "claim_operator" || command.type === "release_operator"
            ? { type, requestId }
            : command.type === "lidar_motor"
            ? { type, requestId, action: command.action }
            : command.type === "save_map"
              ? { type, requestId }
              : command.type === "load_map"
                ? { type, requestId, name: command.name }
                  : command.type === "preview_map"
                    ? { type, requestId, name: command.name }
                : command.type === "extend_map"
                  ? {
                      type,
                      requestId,
                      name: command.name,
                      map_id: command.map_id,
                      x: command.x,
                      y: command.y,
                      yaw: command.yaw,
                    }
                : command.type === "set_initial_pose"
                  ? {
                      type,
                      requestId,
                      x: command.x,
                      y: command.y,
                      yaw: command.yaw,
                      sigma_x: command.sigma_x,
                      sigma_y: command.sigma_y,
                      sigma_yaw: command.sigma_yaw,
                    }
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
            : type === "load_map"
              ? 12_000
              : type === "preview_map"
                ? 12_000
              : type === "extend_map"
                ? EXTEND_MAP_TIMEOUT_MS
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
  const loadMap = useCallback(
    (name: string) => sendCommand({ type: "load_map", name }),
    [sendCommand],
  );
  const previewMap = useCallback(
    (name: string) => sendCommand({ type: "preview_map", name }),
    [sendCommand],
  );
  const extendMap = useCallback(
    (name: string, mapId: string, pose: MapAlignmentPose) =>
      sendCommand({ type: "extend_map", name, map_id: mapId, ...pose }),
    [sendCommand],
  );
  const setInitialPose = useCallback(
    (pose: InitialPoseEstimate) => sendCommand({ type: "set_initial_pose", ...pose }),
    [sendCommand],
  );

  return {
    ...state,
    sendLidarMotor,
    saveMap,
    loadMap,
    previewMap,
    extendMap,
    setInitialPose,
    sendDriveCommand: sendCommand,
  };
}

import { useCallback, useEffect, useRef, useState } from "react";
import {
  fetchFirmwareStatus,
  normalizeFirmwareStatus,
  normalizeRosSnapshot,
} from "../services/robotTelemetry";
import {
  parseLidarMotor,
  type LidarMotorAction,
} from "../lib/lidarMotor";
import {
  connectRosGateway,
  type RosGatewayController,
} from "../services/rosGatewayConnection";
import type {
  DataSource,
  RobotTelemetry,
  RosSessionMode,
  TelemetryState,
  TrendSample,
} from "../types/telemetry";

const POLL_INTERVAL_MS = 400;
const REQUEST_TIMEOUT_MS = 1_200;
const STALE_AFTER_MS = 1_600;
const MAX_SAMPLES = 90;
const LIDAR_COMMAND_TIMEOUT_MS = 4_000;
const SAVE_MAP_TIMEOUT_MS = 10_000;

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

/** The gateway port always means ROS; only its private link carries the token. */
export function gatewaySession(
  port: string,
  hash: string,
): { source: DataSource; token: string | null } {
  if (port !== "8765") return { source: "esp32", token: null };
  return {
    source: "ros2",
    token: new URLSearchParams(hash.slice(1)).get("token"),
  };
}

export interface RobotTelemetryControls {
  /** ROS sessions only: resolves with an error message, or null on success. */
  sendLidarMotor: (action: LidarMotorAction) => Promise<string | null>;
  saveMap: () => Promise<string | null>;
}

export function useRobotTelemetry(): TelemetryState & RobotTelemetryControls {
  const { source, token: gatewayToken } = gatewaySession(
    window.location.port,
    window.location.hash,
  );
  const historyRef = useRef<TrendSample[]>([]);
  const gatewayRef = useRef<RosGatewayController | null>(null);
  const pendingAcks = useRef(new Map<string, (error: string | null) => void>());
  const nextRequest = useRef(0);
  const [state, setState] = useState<TelemetryState>({
    connection: "connecting",
    source,
    telemetry: null,
    history: [],
    lastPacketAt: null,
    error: null,
  });

  useEffect(() => {
    let active = true;
    let timeoutId: ReturnType<typeof setTimeout> | undefined;
    let staleTimer: ReturnType<typeof setInterval> | undefined;
    let controller: AbortController | undefined;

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

    if (source === "ros2" && !gatewayToken) {
      // The gateway serves this page for any path; polling the Vite-only
      // robot API here would only parse HTML as JSON.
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
            setState((previous) => ({
              ...previous,
              connection: "disconnected",
              telemetry: null,
              hardware: null,
              lidarMotor: null,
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
        disconnect();
        gatewayRef.current = null;
      };
    }

    const poll = async () => {
      if (!active) return;
      controller = new AbortController();
      const requestController = controller;
      const requestTimeout = setTimeout(
        () => requestController.abort(),
        REQUEST_TIMEOUT_MS,
      );
      try {
        const telemetry = await fetchFirmwareStatus(requestController.signal);
        if (active) acceptSnapshot(telemetry);
      } catch (error) {
        if (active) {
          const message = requestController.signal.aborted
            ? "Robot status request timed out"
            : error instanceof Error
              ? error.message
              : "Unable to read robot status";
          setState((previous) => ({
            ...previous,
            connection: "disconnected",
            telemetry: null,
            error: message,
          }));
        }
      } finally {
        clearTimeout(requestTimeout);
        if (active) timeoutId = setTimeout(poll, POLL_INTERVAL_MS);
      }
    };

    void poll();
    return () => {
      active = false;
      if (timeoutId) clearTimeout(timeoutId);
      controller?.abort();
    };
  }, [gatewayToken, source]);

  const sendCommand = useCallback(
    (type: "lidar_motor" | "save_map", action?: LidarMotorAction) =>
      new Promise<string | null>((resolve) => {
        nextRequest.current += 1;
        const lidar = type === "lidar_motor";
        const requestId = `${lidar ? "lidar" : "map"}-${nextRequest.current}`;
        const sent = gatewayRef.current?.send({
          type,
          requestId,
          ...(action === undefined ? {} : { action }),
        });
        if (!sent) {
          resolve("Not connected to the ROS gateway");
          return;
        }
        const timer = setTimeout(() => {
          pendingAcks.current.delete(requestId);
          resolve("No reply from the ROS gateway");
        }, lidar ? LIDAR_COMMAND_TIMEOUT_MS : SAVE_MAP_TIMEOUT_MS);
        pendingAcks.current.set(requestId, (error) => {
          clearTimeout(timer);
          resolve(error);
        });
      }),
    [],
  );
  const sendLidarMotor = useCallback(
    (action: LidarMotorAction) => sendCommand("lidar_motor", action),
    [sendCommand],
  );
  const saveMap = useCallback(() => sendCommand("save_map"), [sendCommand]);

  return { ...state, sendLidarMotor, saveMap };
}

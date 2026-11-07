import { useEffect, useRef, useState } from "react";
import {
  fetchFirmwareStatus,
  normalizeRosSnapshot,
} from "../services/robotTelemetry";
import { connectRosGateway } from "../services/rosGatewayConnection";
import type {
  DataSource,
  RobotTelemetry,
  TelemetryState,
  TrendSample,
} from "../types/telemetry";

const POLL_INTERVAL_MS = 400;
const REQUEST_TIMEOUT_MS = 1_200;
const STALE_AFTER_MS = 1_600;
const MAX_SAMPLES = 90;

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

function readGatewayToken(): string | null {
  if (window.location.port !== "8765") return null;
  return new URLSearchParams(window.location.hash.slice(1)).get("token");
}

export function useRobotTelemetry(): TelemetryState {
  const gatewayToken = readGatewayToken();
  const source: DataSource = gatewayToken ? "ros2" : "esp32";
  const historyRef = useRef<TrendSample[]>([]);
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

    const acceptSnapshot = (telemetry: RobotTelemetry) => {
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
        history: historyRef.current,
        lastPacketAt: receivedAt,
        error: null,
      }));
    };

    if (gatewayToken) {
      const protocol = window.location.protocol === "https:" ? "wss:" : "ws:";
      let lastSnapshotAt = 0;
      let authenticatedAt = 0;

      const markInvalid = (error: string) => {
        lastSnapshotAt = 0;
        authenticatedAt = 0;
        if (!active) return;
        setState((previous) => markRosTelemetryStale(previous, error));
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
            let message: { type?: string; payload?: unknown };
            try {
              message = JSON.parse(String(data)) as typeof message;
            } catch {
              markInvalid("Invalid message from ROS gateway");
              return;
            }
            if (message.type !== "snapshot") return;
            const snapshot = normalizeRosSnapshot(message.payload);
            if (snapshot) {
              lastSnapshotAt = Date.now();
              if (active) acceptSnapshot(snapshot);
            } else {
              markInvalid(
                "Invalid ROS snapshot. Waiting for valid pose, velocity, and occupancy map data.",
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
              lastPacketAt: null,
              error,
            }));
          },
        },
      });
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
  }, [gatewayToken]);

  return state;
}

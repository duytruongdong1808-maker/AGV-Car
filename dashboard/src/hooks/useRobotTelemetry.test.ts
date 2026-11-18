import { describe, expect, it, vi } from "vitest";
import { createElement } from "react";
import { renderToStaticMarkup } from "react-dom/server";
import { MotionCard, PoseDetailCard, TelemetryCard } from "../components/cards";
import { RobotTwinPanel } from "../components/RobotTwinPanel";
import { buildHealthPanel } from "../lib/healthPanel";
import { buildOperatorStatus } from "../lib/operatorStatus";
import {
  applyHardwareMessage,
  gatewaySession,
  markRosTelemetryStale,
  MISSING_GATEWAY_TOKEN,
  MISSING_GATEWAY_URL,
  useRobotTelemetry,
} from "./useRobotTelemetry";
import { normalizeRosSnapshot } from "../services/robotTelemetry";
import type { TelemetryState } from "../types/telemetry";

it("clears hardware when the gateway sends null", () => {
  const state: TelemetryState = {
    source: "ros2",
    mode: "robot",
    connection: "connected",
    telemetry: null,
    history: [],
    lastPacketAt: null,
    error: null,
  };
  const live = applyHardwareMessage(
    state,
    { age_s: 0.2, status: { hardware: { imu: false } } },
    1_000,
  );
  expect(live.hardware).toMatchObject({
    source: "esp32",
    receivedAt: 1_000,
    hardware: { imuReady: false },
  });
  expect(applyHardwareMessage(live, null, 2_500)).toEqual({
    ...state,
    hardware: null,
  });
});

describe("ROS stale-data transition", () => {
  it("clears a previously live pose and map when the next message is malformed", () => {
    const telemetry = normalizeRosSnapshot({
      valid: true,
      pose: { x: 1.25, y: -0.4, yaw: 0.2 },
      velocity: { vx: 0.3, vy: 0.1, wz: 0.05 },
      map: {
        width: 2,
        height: 2,
        resolution: 0.1,
        origin: { x: -1, y: -1, yaw: 0 },
        data: [0, 100, -1, 50],
      },
      lidar: [{ x: 1.5, y: -0.25 }],
      health: { ros: true, controller: true, lidar: true, localization: true },
    });
    expect(telemetry).not.toBeNull();

    const live: TelemetryState = {
      source: "ros2",
      connection: "connected",
      telemetry,
      history: [{ time: 1, vx: 0.3, vy: 0.1, wz: 0.05 }],
      lastPacketAt: 1234,
      error: null,
    };

    const stale = markRosTelemetryStale(
      live,
      "Invalid message from ROS gateway",
    );

    expect(stale).toMatchObject({
      source: "ros2",
      connection: "stale",
      telemetry: null,
      lastPacketAt: null,
      error: "Invalid message from ROS gateway",
    });
    expect(stale.history).toBe(live.history);

    const cards = [
      renderToStaticMarkup(
        createElement(RobotTwinPanel, {
          source: stale.source,
          health: buildHealthPanel({
            status: buildOperatorStatus({
              ...stale,
              endpoint: "orc-k2.local",
              now: 1234,
            }),
            source: stale.source,
            telemetry: stale.telemetry,
            connection: stale.connection,
          }),
        }),
      ),
      renderToStaticMarkup(
        createElement(MotionCard, {
          source: stale.source,
          telemetry: stale.telemetry,
        }),
      ),
      renderToStaticMarkup(
        createElement(TelemetryCard, {
          source: stale.source,
          telemetry: stale.telemetry,
        }),
      ),
      renderToStaticMarkup(
        createElement(PoseDetailCard, {
          source: stale.source,
          telemetry: stale.telemetry,
        }),
      ),
    ].join(" ");

    expect(cards).toContain("Data stale");
    expect(cards).toContain("Waiting for valid ROS motion data");
    expect(cards).toContain("Current motion · Waiting for motion data");
    expect(cards).toContain('src="/models/orc-k2-poster.png"');
    expect(cards).toContain("ROS odometry · body velocity");
    expect(cards).toContain("ROS map-frame pose");
    expect(cards).not.toContain("Wi-Fi link");
    expect(cards).not.toContain("ESP32 odometry frame");
  });
});

it("never calls a robot or radar API", () => {
  const fetchSpy = vi.fn();
  vi.stubGlobal("fetch", fetchSpy);
  vi.stubGlobal("window", { location: { port: "5173", hash: "" } });
  let error: string | null = null;
  function Probe() {
    error = useRobotTelemetry().error;
    return null;
  }
  try {
    renderToStaticMarkup(createElement(Probe));
    expect(error).toBe(MISSING_GATEWAY_URL);
    expect(fetchSpy).not.toHaveBeenCalled();
  } finally {
    vi.unstubAllGlobals();
  }
});

describe("gateway session detection", () => {
  it("ignores tokens away from the gateway port", () => {
    expect(gatewaySession("5173", "#token=abc")).toEqual({
      token: null,
    });
  });

  it("uses ROS with the token from the private gateway link", () => {
    expect(gatewaySession("8765", "#token=abc")).toEqual({
      token: "abc",
    });
  });

  it("stays on ROS without a token so it never polls the robot API", () => {
    expect(gatewaySession("8765", "")).toEqual({ token: null });
    expect(MISSING_GATEWAY_TOKEN).toContain("#token=");
  });
});

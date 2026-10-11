import { describe, expect, it } from "vitest";
import type { RobotTelemetry } from "../types/telemetry";
import {
  buildOperatorStatus,
  describeControlSelection,
} from "./operatorStatus";

const NOW = 10_000;

function makeTelemetry(
  overrides: Partial<RobotTelemetry> = {},
): RobotTelemetry {
  return {
    source: "esp32",
    receivedAt: NOW,
    mode: null,
    state: "ready",
    fault: "none",
    stopReason: "none",
    driveCalibrationReady: true,
    odometryCalibrationReady: true,
    batteryV: 12.4,
    velocity: { vx: 0, vy: 0, wz: 0 },
    command: null,
    pose: { x: 0, y: 0, yaw: 0 },
    occupancyGrid: null,
    lidarPoints: null,
    mapStatus: "missing",
    lidarStatus: "missing",
    odometryStatus: "ready",
    hardware: {
      motorDriver: true,
      motorDriverIoOk: true,
      ps4ReceiverReady: true,
      ps4Connected: false,
      imuReady: true,
      gyroSampleValid: true,
      heartbeatAlive: true,
    },
    gesture: null,
    activeControl: null,
    resources: null,
    motorDuty: [null, null, null, null],
    encoders: { e1Raw: null, e1Delta: null, e2Raw: null, e2Delta: null },
    gyro: { rawRadps: null, calibratedRadps: null },
    rosHealth: {
      ros: null,
      controller: null,
      odometry: null,
      lidar: null,
      localization: null,
      amcl: null,
    },
    navigationState: null,
    ...overrides,
  };
}

function snapshot(
  connection: "connecting" | "connected" | "stale" | "disconnected",
  options: {
    telemetry?: RobotTelemetry | null;
    lastPacketAt?: number | null;
    source?: "esp32" | "ros2";
  } = {},
) {
  return buildOperatorStatus({
    connection,
    source: options.source ?? "esp32",
    endpoint: "orc-k2.local",
    telemetry:
      options.telemetry === undefined ? makeTelemetry() : options.telemetry,
    lastPacketAt:
      options.lastPacketAt === undefined ? NOW - 400 : options.lastPacketAt,
    now: NOW,
  });
}

describe("buildOperatorStatus", () => {
  it("labels all connection states explicitly", () => {
    expect(snapshot("connected").connection.label).toBe("Connected");
    expect(snapshot("connecting").connection.label).toBe("Connecting");
    expect(snapshot("stale").connection.label).toBe("Data stale");
    expect(snapshot("disconnected").connection.label).toBe("Disconnected");
  });

  it("marks a stale connection as stale while current values are cleared", () => {
    const status = snapshot("stale", { telemetry: null, lastPacketAt: null });

    expect(status.freshness.label).toBe("Stale");
    expect(status.freshness.detail).toBe("Waiting for a new valid sample");
    expect(status.freshness.tone).toBe("warn");
    expect(status.robot.label).toBe("No live state");
  });

  it("reports a live, recent snapshot as fresh", () => {
    const status = snapshot("connected");

    expect(status.freshness.label).toBe("Fresh");
    expect(status.robot.label).toBe("Ready");
    expect(status.fault.label).toBe("No active fault");
  });

  it("does not call an old sample healthy while the link still says connected", () => {
    const status = snapshot("connected", { lastPacketAt: NOW - 2_000 });

    expect(status.freshness.label).toBe("Stale");
    expect(status.freshness.tone).toBe("warn");
    expect(status.robot.label).toBe("No live state");
    expect(status.fault.label).toBe("Unavailable");
  });

  it("does not infer fresh data from a connected session without a snapshot", () => {
    const status = snapshot("connected", {
      telemetry: null,
      lastPacketAt: null,
    });

    expect(status.freshness.label).toBe("Awaiting snapshot");
    expect(status.freshness.tone).toBe("warn");
    expect(status.robot.tone).toBe("neutral");
  });

  it("surfaces an active firmware fault ahead of the nominal state", () => {
    const status = snapshot("connected", {
      telemetry: makeTelemetry({ fault: "motor_driver_fault" }),
    });

    expect(status.robot.label).toBe("Fault");
    expect(status.robot.tone).toBe("bad");
    expect(status.fault.label).toContain("Motor Driver Fault");
  });

  it("surfaces a stop reason and does not treat missing fault fields as clear", () => {
    const stopped = snapshot("connected", {
      telemetry: makeTelemetry({ stopReason: "ps4_priority" }),
    });
    const missing = snapshot("connected", {
      telemetry: makeTelemetry({ fault: null, stopReason: null }),
    });

    expect(stopped.robot.label).toBe("Stopped");
    expect(stopped.fault.label).toContain("Stopped · Ps4 Priority");
    expect(missing.fault.label).toBe("Unknown");
    expect(missing.fault.tone).toBe("neutral");
  });

  it("marks motion and hardware state unavailable after disconnect", () => {
    const status = snapshot("disconnected");

    expect(status.freshness.label).toBe("Unavailable");
    expect(status.robot.label).toBe("No live state");
    expect(status.motion.label).toBe("No live motion");
  });

  it("does not imply ROS telemetry includes firmware fault reporting", () => {
    const status = snapshot("connected", {
      source: "ros2",
      telemetry: makeTelemetry({
        source: "ros2",
        fault: null,
        stopReason: null,
      }),
    });

    expect(status.fault.label).toBe("Not reported");
    expect(status.fault.tone).toBe("neutral");
  });

  it("describes ROS state from measured velocity instead of firmware readiness", () => {
    const stationary = snapshot("connected", {
      source: "ros2",
      telemetry: makeTelemetry({
        source: "ros2",
        state: "ready",
        velocity: { vx: 0, vy: 0, wz: 0 },
      }),
    });
    const moving = snapshot("connected", {
      source: "ros2",
      telemetry: makeTelemetry({
        source: "ros2",
        state: "ready",
        velocity: { vx: 0.02, vy: 0, wz: 0 },
      }),
    });

    expect(stationary.robot.label).toBe("Stationary");
    expect(stationary.robot.detail).toBe("Inferred from ROS odometry");
    expect(stationary.robot.tone).toBe("info");
    expect(moving.robot.label).toBe("Moving");
    expect(moving.robot.detail).toBe("Inferred from ROS odometry");
    expect(moving.robot.tone).toBe("info");
  });

  it("labels PS4 active only when fresh telemetry confirms the controller", () => {
    const selectedOffline = describeControlSelection({
      localControl: true,
      controlMode: "ps4",
      fresh: false,
      ps4Connected: null,
      armed: false,
      firmwareConfirmed: false,
    });
    const selectedUnknown = describeControlSelection({
      localControl: true,
      controlMode: "ps4",
      fresh: true,
      ps4Connected: null,
      armed: false,
      firmwareConfirmed: false,
    });
    const disconnected = describeControlSelection({
      localControl: true,
      controlMode: "ps4",
      fresh: true,
      ps4Connected: false,
      armed: false,
      firmwareConfirmed: false,
    });
    const active = describeControlSelection({
      localControl: true,
      controlMode: "ps4",
      fresh: true,
      ps4Connected: true,
      armed: false,
      firmwareConfirmed: false,
    });

    expect(selectedOffline).toContain("selected");
    expect(selectedOffline).not.toContain("active");
    expect(selectedUnknown).toContain("status unknown");
    expect(selectedUnknown).not.toContain("active");
    expect(disconnected).toContain("controller not connected");
    expect(disconnected).not.toContain("active");
    expect(active).toBe("PS4 control active");
  });
});

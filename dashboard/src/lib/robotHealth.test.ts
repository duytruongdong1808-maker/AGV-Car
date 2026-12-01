import { describe, expect, it } from "vitest";
import { buildHealthPanel } from "./healthPanel";
import { buildOperatorStatus } from "./operatorStatus";
import {
  normalizeFirmwareStatus,
  normalizeRosSnapshot,
} from "../services/robotTelemetry";
import { evaluateRobotHealth } from "./robotHealth";

function firmwareStatus(overrides: {
  hardware?: Record<string, unknown>;
  [key: string]: unknown;
}) {
  const { hardware, ...rest } = overrides;
  return normalizeFirmwareStatus({
    state: "ready",
    fault: "none",
    stop_reason: "no-ps4-command",
    calibration: { drive_ready: true, odometry_ready: true },
    imu: { sample_valid: true },
    ...rest,
    hardware: {
      motor_driver: true,
      motor_driver_io_ok: true,
      imu: true,
      heartbeat: true,
      ...hardware,
    },
  });
}

describe("robot health model", () => {
  it("is nominal only when every ESP32 check passes", () => {
    const summary = evaluateRobotHealth(firmwareStatus({}));
    expect(summary.verdict).toBe("nominal");
    expect(summary.failing).toEqual([]);
  });

  it.each([
    [{ hardware: { motor_driver_io_ok: false } }, "Driver I/O"],
    [{ imu: { sample_valid: false } }, "Gyro sample"],
    [
      { calibration: { drive_ready: false, odometry_ready: true } },
      "Drive calibration",
    ],
    [
      { calibration: { drive_ready: true, odometry_ready: false } },
      "Odometry calibration",
    ],
    [{ stop_reason: "motor-driver-io-failure" }, "Stop reason"],
    [{ state: "calibration-locked" }, "Robot state"],
  ])("flags %o as %s", (overrides, label) => {
    const summary = evaluateRobotHealth(firmwareStatus(overrides));
    expect(summary.verdict).toBe("attention");
    expect(summary.failing).toContain(label);
  });

  it("does not count unreported checks as healthy", () => {
    const summary = evaluateRobotHealth(
      firmwareStatus({ hardware: { motor_driver_io_ok: undefined } }),
    );
    expect(summary.verdict).toBe("incomplete");
    expect(summary.unknown).toEqual(["Driver I/O"]);
  });

  it("includes ROS odometry health", () => {
    const telemetry = normalizeRosSnapshot({
      valid: true,
      pose: { x: 0, y: 0, yaw: 0 },
      velocity: { vx: 0, vy: 0, wz: 0 },
      map: {
        width: 1,
        height: 1,
        resolution: 0.1,
        origin: { x: 0, y: 0, yaw: 0 },
        data: [0],
      },
      health: {
        ros: true,
        controller: true,
        odometry: false,
        lidar: true,
        localization: true,
      },
    });
    expect(telemetry).not.toBeNull();
    const summary = evaluateRobotHealth(telemetry!);
    expect(summary.verdict).toBe("attention");
    expect(summary.failing).toEqual(["Odometry"]);
  });

  it("shows a driver I/O fault in system health", () => {
    const telemetry = firmwareStatus({
      hardware: { motor_driver_io_ok: false },
    });
    const status = buildOperatorStatus({
      source: "esp32",
      telemetry,
      connection: "connected",
      endpoint: "orc-k2.local",
      lastPacketAt: 1000,
      now: 1000,
    });
    const model = buildHealthPanel({
      source: "esp32",
      telemetry,
      connection: "connected",
      status,
    });
    expect(model.headline).not.toBe("All systems OK");
    expect(model.tone).toBe("warn");
    expect(model.rows.filter((row) => row.group === "check")[0]).toMatchObject({
      label: "Driver I/O",
      value: "Fault",
      tone: "warn",
    });
  });
});

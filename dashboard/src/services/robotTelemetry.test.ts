import { describe, expect, it } from "vitest";
import { describeMotion, formatValue } from "../lib/format";
import {
  normalizeFirmwareStatus,
  normalizeRosSnapshot,
} from "./robotTelemetry";

describe("missing-value formatting", () => {
  it("keeps missing and real zero distinct", () => {
    expect(formatValue(null)).toBe("-");
    expect(formatValue(undefined)).toBe("-");
    expect(formatValue(Number.NaN)).toBe("-");
    expect(formatValue(0)).toBe("0.00");
    expect(formatValue(-0.0002, { digits: 3 })).toBe("0.000");
    expect(formatValue(0, { digits: 0, suffix: "%" })).toBe("0%");
  });

  it("describes a measured zero as stationary, not missing", () => {
    expect(describeMotion(null)).toBe("-");
    expect(describeMotion({ vx: 0, vy: 0, wz: 0 })).toBe("Stationary");
  });
});

describe("firmware status normalization", () => {
  it("preserves measured zeros when their validity flags are true", () => {
    const telemetry = normalizeFirmwareStatus({
      state: "ready",
      fault: "none",
      hardware: {
        motor_driver: true,
        ps4_receiver_ready: true,
        ps4_connected: true,
        imu: true,
        heartbeat: true,
      },
      calibration: { drive_ready: true, odometry_ready: true },
      battery_v: 0,
      command: { vx: 0, vy: 0, wz: 0 },
      motor_duty: [0, 0, 0, 0],
      encoders: { e1_raw: 0, e1_delta: 0, e2_raw: 0, e2_delta: 0 },
      imu: { sample_valid: true, gyro_z_raw_radps: 0, gyro_z_radps: 0 },
      odometry: { valid: true, x: 0, y: 0, yaw: 0, vx: 0, vy: 0, wz: 0 },
    });

    expect(telemetry.batteryV).toBeNull();
    expect(telemetry.velocity).toEqual({ vx: 0, vy: 0, wz: 0 });
    expect(telemetry.pose).toEqual({ x: 0, y: 0, yaw: 0 });
    expect(telemetry.command).toEqual({ vx: 0, vy: 0, wz: 0 });
    expect(telemetry.motorDuty).toEqual([0, 0, 0, 0]);
    expect(telemetry.encoders.e1Raw).toBe(0);
    expect(telemetry.gyro.rawRadps).toBe(0);
  });

  it("retains a positive battery measurement", () => {
    const telemetry = normalizeFirmwareStatus({
      hardware: { motor_driver: true },
      battery_v: 22.8,
    });
    expect(telemetry.batteryV).toBe(22.8);
  });

  it("normalizes the gesture lease and active drive source", () => {
    const telemetry = normalizeFirmwareStatus({
      hardware: { motor_driver: true, motor_driver_io_ok: true },
      gesture: {
        available: true,
        mode: "camera",
        armed: true,
        finger_count: 2,
        vx: -0.175,
        speed_limit_mps: 0.175,
        lease_ms: 500,
      },
      active_control: { source: "gesture", vx: -0.175 },
    });

    expect(telemetry.hardware.motorDriverIoOk).toBe(true);
    expect(telemetry.gesture).toEqual({
      available: true,
      mode: "camera",
      armed: true,
      fingerCount: 2,
      vx: -0.175,
      speedLimitMps: 0.175,
      leaseMs: 500,
    });
    expect(telemetry.activeControl).toEqual({
      source: "gesture",
      vx: -0.175,
    });
  });

  it("masks initialized zeros when the related data is invalid or unavailable", () => {
    const telemetry = normalizeFirmwareStatus({
      state: "calibration-locked",
      hardware: { motor_driver: false, ps4_connected: false, imu: false },
      battery_v: 0,
      command: { vx: 0, vy: 0, wz: 0 },
      motor_duty: [0, 0, 0, 0],
      encoders: { e1_raw: 0, e1_delta: 0, e2_raw: 0, e2_delta: 0 },
      odometry: { valid: false, x: 0, y: 0, yaw: 0, vx: 0, vy: 0, wz: 0 },
      imu: { sample_valid: false, gyro_z_raw_radps: 0, gyro_z_radps: 0 },
    });

    expect(telemetry.batteryV).toBeNull();
    expect(telemetry.velocity).toBeNull();
    expect(telemetry.pose).toBeNull();
    expect(telemetry.command).toBeNull();
    expect(telemetry.motorDuty).toEqual([null, null, null, null]);
    expect(telemetry.encoders.e1Raw).toBeNull();
    expect(telemetry.gyro.rawRadps).toBeNull();
  });

  it("does not invent values for missing fields and rejects non-finite numbers", () => {
    const telemetry = normalizeFirmwareStatus({
      hardware: { motor_driver: true },
      odometry: {
        valid: true,
        x: Number.POSITIVE_INFINITY,
        y: 0,
        yaw: 0,
      },
    });
    expect(telemetry.batteryV).toBeNull();
    expect(telemetry.pose).toBeNull();
    expect(telemetry.velocity).toBeNull();
    expect(telemetry.hardware.heartbeatAlive).toBeNull();
  });
});

describe("ROS gateway normalization", () => {
  it("uses only valid, finite gateway snapshots", () => {
    expect(
      normalizeRosSnapshot({ valid: false, pose: { x: 0, y: 0, yaw: 0 } }),
    ).toBeNull();
    const telemetry = normalizeRosSnapshot({
      valid: true,
      mode: "simulation",
      pose: { x: 0, y: 0, yaw: 0 },
      velocity: { vx: 0, vy: 0, wz: 0 },
      health: { ros: true, controller: true, lidar: true, localization: true },
      navigation: { state: "idle" },
    });
    expect(telemetry?.pose).toEqual({ x: 0, y: 0, yaw: 0 });
    expect(telemetry?.velocity).toEqual({ vx: 0, vy: 0, wz: 0 });
    expect(telemetry?.batteryV).toBeNull();
    expect(telemetry?.hardware.imuReady).toBeNull();
  });
});

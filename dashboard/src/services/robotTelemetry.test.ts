import { describe, expect, it } from "vitest";
import { describeMotion, formatValue } from "../lib/format";
import {
  isFirmwareStatusEnvelope,
  normalizeFirmwareStatus,
  normalizeRosSnapshot,
} from "./robotTelemetry";

describe("missing-value formatting", () => {
  it("keeps missing and real zero distinct", () => {
    expect(formatValue(null)).toBe("-");
    expect(formatValue(undefined)).toBe("-");
    expect(formatValue(Number.NaN)).toBe("-");
    const twoDecimals = new Intl.NumberFormat(undefined, {
      minimumFractionDigits: 2,
      maximumFractionDigits: 2,
      useGrouping: false,
    });
    const threeDecimals = new Intl.NumberFormat(undefined, {
      minimumFractionDigits: 3,
      maximumFractionDigits: 3,
      useGrouping: false,
    });
    expect(formatValue(0)).toBe(twoDecimals.format(0));
    expect(formatValue(-0.0002, { digits: 3 })).toBe(threeDecimals.format(0));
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

  it("normalizes CPU and split memory resources, preserving measured zeros", () => {
    const telemetry = normalizeFirmwareStatus({
      resources: {
        cpu: { window_ms: 1000, core0_pct: 0, core1_pct: 63 },
        memory: {
          internal: {
            static_bytes: 100,
            heap_total_bytes: 900,
            heap_free_bytes: 600,
            min_free_bytes: 550,
            largest_free_block_bytes: 400,
            used_bytes: 400,
            capacity_bytes: 1000,
            used_pct: 40,
          },
          psram: null,
        },
      },
    });

    expect(telemetry.resources).toEqual({
      cpu: { windowMs: 1000, core0Pct: 0, core1Pct: 63 },
      memory: {
        internal: {
          staticBytes: 100,
          heapTotalBytes: 900,
          heapFreeBytes: 600,
          minFreeBytes: 550,
          largestFreeBlockBytes: 400,
          usedBytes: 400,
          capacityBytes: 1000,
          usedPct: 40,
        },
        psram: null,
      },
    });
  });

  it("keeps missing and invalid resource readings unavailable", () => {
    expect(normalizeFirmwareStatus({}).resources).toBeNull();
    const telemetry = normalizeFirmwareStatus({
      resources: {
        cpu: { window_ms: -1, core0_pct: Number.NaN, core1_pct: 101 },
        memory: {
          internal: { used_pct: 101, heap_free_bytes: -4 },
          psram: null,
        },
      },
    });

    expect(telemetry.resources?.cpu).toEqual({
      windowMs: null,
      core0Pct: null,
      core1Pct: null,
    });
    expect(telemetry.resources?.memory.internal).toMatchObject({
      usedPct: null,
      heapFreeBytes: null,
    });
    expect(telemetry.resources?.memory.psram).toBeNull();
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

describe("firmware status envelope", () => {
  it("accepts a status document with state, fault, and hardware", () => {
    expect(
      isFirmwareStatusEnvelope({
        state: "ready",
        fault: "none",
        hardware: { motor_driver: true },
      }),
    ).toBe(true);
  });

  it("rejects empty, wrongly typed, or unrelated JSON", () => {
    for (const payload of [
      {},
      [],
      null,
      "ok",
      { status: "ok" },
      { state: "ready", fault: "none" },
      { state: "", fault: "none", hardware: {} },
      { state: "ready", fault: "none", hardware: [] },
      { state: 1, fault: "none", hardware: {} },
    ]) {
      expect(isFirmwareStatusEnvelope(payload)).toBe(false);
    }
  });
});

describe("ROS gateway normalization", () => {
  it("keeps the map visible when ROS telemetry is valid", () => {
    expect(
      normalizeRosSnapshot({ valid: false, pose: { x: 0, y: 0, yaw: 0 } }),
    ).toBeNull();
    const telemetry = normalizeRosSnapshot({
      valid: true,
      mode: "simulation",
      pose: { x: 0, y: 0, yaw: 0 },
      velocity: { vx: 0, vy: 0, wz: 0 },
      map: {
        width: 2,
        height: 2,
        resolution: 0.1,
        origin: { x: -1, y: -1, yaw: 0 },
        data: [0, 100, -1, 50],
      },
      lidar: [{ x: 1.2, y: -0.4 }],
      health: { ros: true, controller: true, lidar: true, localization: true },
      navigation: { state: "idle" },
    });
    expect(telemetry?.pose).toEqual({ x: 0, y: 0, yaw: 0 });
    expect(telemetry?.velocity).toEqual({ vx: 0, vy: 0, wz: 0 });
    expect(telemetry?.command).toBeNull();
    expect(telemetry?.occupancyGrid?.data).toEqual([0, 100, -1, 50]);
    expect(telemetry?.lidarPoints).toEqual([{ x: 1.2, y: -0.4 }]);
    expect(telemetry?.mapStatus).toBe("ready");
    expect(telemetry?.lidarStatus).toBe("ready");
    expect(telemetry?.batteryV).toBeNull();
    expect(telemetry?.hardware.imuReady).toBeNull();
    expect(telemetry?.resources).toBeNull();
    const firmware = normalizeFirmwareStatus({
      hardware: { motor_driver: true },
    });
    expect(firmware.source).toBe("esp32");
    expect(firmware.mapStatus).toBe("unsupported");
    expect(firmware.occupancyGrid).toBeNull();
  });

  it("keeps the map visible and hides pose when localization TF is stale", () => {
    const telemetry = normalizeRosSnapshot({
      valid: true,
      mode: "simulation",
      pose: null,
      velocity: { vx: 0, vy: 0, wz: 0 },
      map: {
        width: 1,
        height: 1,
        resolution: 0.1,
        origin: { x: 0, y: 0, yaw: 0 },
        data: [100],
      },
      lidar: [],
      health: {
        ros: false,
        controller: false,
        odometry: true,
        lidar: false,
        localization: false,
        amcl: false,
      },
    });

    expect(telemetry?.occupancyGrid?.data).toEqual([100]);
    expect(telemetry?.mapStatus).toBe("ready");
    expect(telemetry?.pose).toBeNull();
    expect(telemetry?.velocity).toEqual({ vx: 0, vy: 0, wz: 0 });
    expect(telemetry?.state).toBe("fault/disconnected");
    expect(telemetry?.fault).toBe("teleop-inputs-unavailable");
    expect(telemetry?.rosHealth).toEqual({
      ros: false,
      controller: false,
      odometry: true,
      lidar: false,
      localization: false,
      amcl: false,
    });
  });

  it("reuses the prior map when unchanged snapshots omit its cells", () => {
    const map = {
      width: 1,
      height: 1,
      resolution: 0.1,
      origin: { x: 0, y: 0, yaw: 0 },
      data: [0],
    };
    const first = normalizeRosSnapshot({
      valid: true,
      map_revision: 9001,
      pose: { x: 0, y: 0, yaw: 0 },
      velocity: { vx: 0, vy: 0, wz: 0 },
      map,
    });
    const next = normalizeRosSnapshot({
      valid: true,
      map_revision: 9001,
      pose: { x: 0, y: 0, yaw: 0 },
      velocity: { vx: 0, vy: 0, wz: 0 },
    });

    expect(next?.occupancyGrid).toBe(first?.occupancyGrid);
  });

  it("rejects snapshots with missing or malformed occupancy grids", () => {
    const base = {
      valid: true,
      pose: { x: 0, y: 0, yaw: 0 },
      velocity: { vx: 0, vy: 0, wz: 0 },
    };
    expect(normalizeRosSnapshot(base)).toBeNull();
    expect(
      normalizeRosSnapshot({
        ...base,
        map: {
          width: 2,
          height: 2,
          resolution: 0.1,
          origin: { x: 0, y: 0, yaw: 0 },
          data: [0, 1, 2],
        },
      }),
    ).toBeNull();
    expect(
      normalizeRosSnapshot({
        ...base,
        map: {
          width: 2,
          height: 2,
          resolution: Number.NaN,
          origin: { x: 0, y: 0, yaw: 0 },
          data: [0, 0, 0, 0],
        },
      }),
    ).toBeNull();
  });

  it("keeps malformed or stale lidar out of the rendered overlay", () => {
    const map = {
      width: 1,
      height: 1,
      resolution: 0.1,
      origin: { x: 0, y: 0, yaw: 0 },
      data: [0],
    };
    const base = {
      valid: true,
      pose: { x: 0, y: 0, yaw: 0 },
      velocity: { vx: 0, vy: 0, wz: 0 },
      map,
      health: { lidar: false },
    };
    const stale = normalizeRosSnapshot({
      ...base,
      lidar: [{ x: 0.5, y: 0.5 }],
    });
    expect(stale?.lidarStatus).toBe("stale");
    const malformed = normalizeRosSnapshot({
      ...base,
      health: { lidar: true },
      lidar: [{ x: Number.POSITIVE_INFINITY, y: 0 }],
    });
    expect(malformed?.lidarPoints).toBeNull();
    expect(malformed?.lidarStatus).toBe("invalid");
  });
});

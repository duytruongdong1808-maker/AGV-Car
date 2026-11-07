import type {
  ActiveControlState,
  GestureDriveState,
  HardwareResources,
  MemoryPoolResourceUsage,
  OccupancyGrid,
  Point2D,
  Pose,
  RobotTelemetry,
  RosHealth,
  Velocity,
} from "../types/telemetry";

type JsonRecord = Record<string, unknown>;
let cachedOccupancyGrid: OccupancyGrid | null = null;
let cachedOccupancyMapRevision: number | null = null;

function record(value: unknown): JsonRecord | null {
  return typeof value === "object" && value !== null && !Array.isArray(value)
    ? (value as JsonRecord)
    : null;
}

function finite(value: unknown): number | null {
  return typeof value === "number" && Number.isFinite(value) ? value : null;
}

function nonNegativeInteger(value: unknown): number | null {
  const number = finite(value);
  return number !== null && Number.isInteger(number) && number >= 0
    ? number
    : null;
}

function percentage(value: unknown): number | null {
  const number = nonNegativeInteger(value);
  return number !== null && number <= 100 ? number : null;
}

function boolean(value: unknown): boolean | null {
  return typeof value === "boolean" ? value : null;
}

function string(value: unknown): string | null {
  return typeof value === "string" && value.length ? value : null;
}

function velocityFrom(value: unknown): Velocity | null {
  const source = record(value);
  if (!source) return null;
  const vx = finite(source.vx);
  const vy = finite(source.vy);
  const wz = finite(source.wz);
  return vx === null || vy === null || wz === null ? null : { vx, vy, wz };
}

function poseFrom(value: unknown): Pose | null {
  const source = record(value);
  if (!source) return null;
  const x = finite(source.x);
  const y = finite(source.y);
  const yaw = finite(source.yaw);
  return x === null || y === null || yaw === null ? null : { x, y, yaw };
}

function occupancyGridFrom(value: unknown): OccupancyGrid | null {
  const source = record(value);
  if (!source) return null;
  const width = finite(source.width);
  const height = finite(source.height);
  const resolution = finite(source.resolution);
  const origin = poseFrom(source.origin);
  const cells = source.data;
  if (
    width === null ||
    height === null ||
    !Number.isInteger(width) ||
    !Number.isInteger(height) ||
    width < 1 ||
    height < 1 ||
    width > 2048 ||
    height > 2048 ||
    width * height > 4_194_304 ||
    resolution === null ||
    resolution <= 0 ||
    !origin ||
    !Array.isArray(cells) ||
    cells.length !== width * height
  ) {
    return null;
  }

  let unchanged =
    cachedOccupancyGrid !== null &&
    cachedOccupancyGrid.width === width &&
    cachedOccupancyGrid.height === height &&
    cachedOccupancyGrid.resolution === resolution &&
    cachedOccupancyGrid.origin.x === origin.x &&
    cachedOccupancyGrid.origin.y === origin.y &&
    cachedOccupancyGrid.origin.yaw === origin.yaw;
  for (let index = 0; index < cells.length; index += 1) {
    const cell: unknown = cells[index];
    if (
      typeof cell !== "number" ||
      !Number.isInteger(cell) ||
      cell < -1 ||
      cell > 100
    ) {
      return null;
    }
    if (unchanged && cachedOccupancyGrid?.data[index] !== cell)
      unchanged = false;
  }
  if (unchanged && cachedOccupancyGrid) return cachedOccupancyGrid;
  const grid: OccupancyGrid = {
    width,
    height,
    resolution,
    origin,
    data: cells as number[],
  };
  cachedOccupancyGrid = grid;
  return grid;
}

function lidarFrom(value: unknown): Point2D[] | null {
  if (!Array.isArray(value) || value.length > 2000) return null;
  const points: Point2D[] = [];
  for (const item of value) {
    const point = record(item);
    const x = point ? finite(point.x) : null;
    const y = point ? finite(point.y) : null;
    if (x === null || y === null) return null;
    points.push({ x, y });
  }
  return points;
}

function gestureFrom(value: unknown): GestureDriveState | null {
  const source = record(value);
  if (!source) return null;
  const mode = string(source.mode);
  return {
    available: boolean(source.available),
    mode: mode === "ps4" || mode === "camera" ? mode : null,
    armed: boolean(source.armed),
    fingerCount: finite(source.finger_count),
    vx: finite(source.vx),
    speedLimitMps: finite(source.speed_limit_mps),
    leaseMs: finite(source.lease_ms),
  };
}

function activeControlFrom(value: unknown): ActiveControlState | null {
  const source = record(value);
  if (!source) return null;
  const name = string(source.source);
  return {
    source:
      name === "ps4" || name === "gesture" || name === "none" ? name : null,
    vx: finite(source.vx),
  };
}

function memoryPoolFrom(value: unknown): MemoryPoolResourceUsage | null {
  const source = record(value);
  if (!source) return null;
  return {
    staticBytes: nonNegativeInteger(source.static_bytes),
    heapTotalBytes: nonNegativeInteger(source.heap_total_bytes),
    heapFreeBytes: nonNegativeInteger(source.heap_free_bytes),
    minFreeBytes: nonNegativeInteger(source.min_free_bytes),
    largestFreeBlockBytes: nonNegativeInteger(source.largest_free_block_bytes),
    usedBytes: nonNegativeInteger(source.used_bytes),
    capacityBytes: nonNegativeInteger(source.capacity_bytes),
    usedPct: percentage(source.used_pct),
  };
}

function resourcesFrom(value: unknown): HardwareResources | null {
  const source = record(value);
  if (!source) return null;
  const cpu = record(source.cpu) ?? {};
  const memory = record(source.memory) ?? {};
  return {
    cpu: {
      windowMs: nonNegativeInteger(cpu.window_ms),
      core0Pct: percentage(cpu.core0_pct),
      core1Pct: percentage(cpu.core1_pct),
    },
    memory: {
      internal: memoryPoolFrom(memory.internal),
      psram: memoryPoolFrom(memory.psram),
    },
  };
}

function emptyRosHealth(): RosHealth {
  return {
    ros: null,
    controller: null,
    odometry: null,
    lidar: null,
    localization: null,
    amcl: null,
  };
}

export function normalizeFirmwareStatus(
  input: unknown,
  receivedAt = Date.now(),
): RobotTelemetry {
  const payload = record(input) ?? {};
  const hardwareSource = record(payload.hardware) ?? {};
  const calibration = record(payload.calibration) ?? {};
  const commandSource = record(payload.command) ?? {};
  const gestureSource = record(payload.gesture);
  const activeControlSource = record(payload.active_control);
  const odometry = record(payload.odometry) ?? {};
  const encoders = record(payload.encoders) ?? {};
  const imu = record(payload.imu) ?? {};
  const driverReady = boolean(hardwareSource.motor_driver);
  const odometryValid = odometry.valid === true;
  const ps4Connected = boolean(hardwareSource.ps4_connected);
  const state = string(payload.state);
  const command =
    ps4Connected && state !== "diagnostic" ? velocityFrom(commandSource) : null;
  const odomVelocity = odometryValid ? velocityFrom(odometry) : null;
  const pose = odometryValid ? poseFrom(odometry) : null;
  const duty = Array.isArray(payload.motor_duty) ? payload.motor_duty : [];
  const batteryVoltage = finite(payload.battery_v);

  return {
    source: "esp32",
    receivedAt,
    mode: null,
    state,
    fault: string(payload.fault),
    stopReason: string(payload.stop_reason),
    driveCalibrationReady: boolean(calibration.drive_ready),
    odometryCalibrationReady: boolean(calibration.odometry_ready),
    batteryV:
      driverReady === true && batteryVoltage !== null && batteryVoltage > 0
        ? batteryVoltage
        : null,
    velocity: odomVelocity,
    command,
    gesture: gestureFrom(gestureSource),
    activeControl: activeControlFrom(activeControlSource),
    resources: resourcesFrom(payload.resources),
    pose,
    occupancyGrid: null,
    lidarPoints: null,
    mapStatus: "unsupported",
    lidarStatus: "unsupported",
    odometryStatus: string(odometry.status),
    hardware: {
      motorDriver: driverReady,
      motorDriverIoOk: boolean(hardwareSource.motor_driver_io_ok),
      ps4ReceiverReady: boolean(hardwareSource.ps4_receiver_ready),
      ps4Connected,
      imuReady: boolean(hardwareSource.imu),
      gyroSampleValid: boolean(imu.sample_valid),
      heartbeatAlive: boolean(hardwareSource.heartbeat),
    },
    motorDuty: [0, 1, 2, 3].map((index) =>
      driverReady === true && Array.isArray(payload.motor_duty)
        ? finite(duty[index])
        : null,
    ),
    encoders: {
      e1Raw: driverReady === true ? finite(encoders.e1_raw) : null,
      e1Delta: driverReady === true ? finite(encoders.e1_delta) : null,
      e2Raw: driverReady === true ? finite(encoders.e2_raw) : null,
      e2Delta: driverReady === true ? finite(encoders.e2_delta) : null,
    },
    gyro: {
      rawRadps: imu.sample_valid === true ? finite(imu.gyro_z_raw_radps) : null,
      calibratedRadps:
        imu.sample_valid === true ? finite(imu.gyro_z_radps) : null,
    },
    rosHealth: emptyRosHealth(),
    navigationState: null,
  };
}

export function normalizeRosSnapshot(
  input: unknown,
  receivedAt = Date.now(),
): RobotTelemetry | null {
  const payload = record(input);
  if (!payload || payload.valid !== true) return null;

  const health = record(payload.health) ?? {};
  const navigation = record(payload.navigation) ?? {};
  const velocity = velocityFrom(payload.velocity);
  const pose = poseFrom(payload.pose);
  const mapIncluded = Object.prototype.hasOwnProperty.call(payload, "map");
  const mapRevision = finite(payload.map_revision);
  const occupancyGrid = mapIncluded
    ? occupancyGridFrom(payload.map)
    : Number.isInteger(mapRevision) &&
        mapRevision === cachedOccupancyMapRevision
      ? cachedOccupancyGrid
      : null;
  if (mapIncluded) {
    cachedOccupancyMapRevision =
      occupancyGrid &&
      mapRevision !== null &&
      Number.isInteger(mapRevision) &&
      mapRevision >= 0
        ? mapRevision
        : null;
  }
  const lidarPoints = lidarFrom(payload.lidar);
  if (!occupancyGrid) return null;
  return {
    source: "ros2",
    receivedAt,
    mode: string(payload.mode),
    state:
      !pose || !velocity
        ? "fault/disconnected"
        : Math.hypot(velocity.vx, velocity.vy, velocity.wz) > 0.01
          ? "driving"
          : "ready",
    fault: boolean(health.ros) === false ? "teleop-inputs-unavailable" : null,
    stopReason: null,
    driveCalibrationReady: null,
    odometryCalibrationReady: null,
    batteryV: null,
    velocity,
    command: null,
    gesture: null,
    activeControl: null,
    resources: null,
    pose,
    occupancyGrid,
    lidarPoints,
    mapStatus: "ready",
    lidarStatus:
      boolean(health.lidar) === false
        ? "stale"
        : lidarPoints === null
          ? payload.lidar === undefined
            ? "missing"
            : "invalid"
          : "ready",
    odometryStatus: null,
    hardware: {
      motorDriver: null,
      motorDriverIoOk: null,
      ps4ReceiverReady: null,
      ps4Connected: null,
      imuReady: null,
      gyroSampleValid: null,
      heartbeatAlive: null,
    },
    motorDuty: [null, null, null, null],
    encoders: { e1Raw: null, e1Delta: null, e2Raw: null, e2Delta: null },
    gyro: { rawRadps: null, calibratedRadps: null },
    rosHealth: {
      ros: boolean(health.ros),
      controller: boolean(health.controller),
      odometry: boolean(health.odometry),
      lidar: boolean(health.lidar),
      localization: boolean(health.localization),
      amcl: boolean(health.amcl),
    },
    navigationState: string(navigation.state),
  };
}

export async function fetchFirmwareStatus(
  signal: AbortSignal,
): Promise<RobotTelemetry> {
  const response = await fetch("/api/robot/status", {
    method: "GET",
    headers: { Accept: "application/json" },
    cache: "no-store",
    signal,
  });
  if (!response.ok) throw new Error(`Robot returned HTTP ${response.status}`);
  const payload: unknown = await response.json();
  if (!isFirmwareStatusEnvelope(payload))
    throw new Error("Robot response is not a firmware status document");
  return normalizeFirmwareStatus(payload);
}

/**
 * Minimum shape of a firmware `/status` document. Individual fields stay
 * optional, but an empty object, array, or another service's JSON must not
 * count as a fresh robot sample.
 */
export function isFirmwareStatusEnvelope(input: unknown): boolean {
  const payload = record(input);
  return (
    payload !== null &&
    string(payload.state) !== null &&
    string(payload.fault) !== null &&
    record(payload.hardware) !== null
  );
}

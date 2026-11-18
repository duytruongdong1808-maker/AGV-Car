import { describe, expect, it } from "vitest";
import type {
  ConnectionState,
  DataSource,
  HardwareState,
  RobotTelemetry,
  RosSessionMode,
} from "../types/telemetry";
import { buildHealthPanel } from "./healthPanel";
import type { LidarSummary } from "./lidarSummary";
import { buildOperatorStatus } from "./operatorStatus";

const NOW = 10_000;

const HEALTHY_HARDWARE: HardwareState = {
  motorDriver: true,
  motorDriverIoOk: true,
  ps4ReceiverReady: true,
  ps4Connected: false,
  imuReady: true,
  gyroSampleValid: true,
  heartbeatAlive: true,
};

function esp32(
  hardware: Partial<HardwareState> = {},
  overrides: Partial<RobotTelemetry> = {},
): RobotTelemetry {
  return {
    source: "esp32",
    receivedAt: NOW,
    state: "ready",
    fault: "none",
    stopReason: "none/driving",
    driveCalibrationReady: true,
    odometryCalibrationReady: true,
    batteryV: null,
    hardware: { ...HEALTHY_HARDWARE, ...hardware },
    ...overrides,
  } as RobotTelemetry;
}

function ros2AllHealthy(): RobotTelemetry {
  return {
    source: "ros2",
    receivedAt: NOW,
    batteryV: null,
    hardware: {},
    rosHealth: {
      ros: true,
      controller: true,
      odometry: true,
      lidar: true,
      localization: true,
      amcl: true,
    },
  } as RobotTelemetry;
}

function build({
  telemetry,
  hardware,
  mode,
  connection = "connected",
  source = "esp32",
  lidar,
}: {
  telemetry: RobotTelemetry | null;
  hardware?: RobotTelemetry | null;
  mode?: RosSessionMode;
  connection?: ConnectionState;
  source?: DataSource;
  lidar?: LidarSummary | null;
}) {
  const status = buildOperatorStatus({
    connection,
    source,
    endpoint: "orc-k2.local",
    telemetry,
    lastPacketAt: telemetry ? NOW : null,
    now: NOW,
  });
  return buildHealthPanel({
    status,
    telemetry,
    hardware,
    mode,
    connection,
    source,
    lidar,
  });
}

const checks = (model: ReturnType<typeof build>) =>
  model.rows.filter((row) => row.group === "check");

describe("health panel view-model", () => {
  it("reports waiting, never healthy, before the first snapshot", () => {
    const model = build({ telemetry: null, connection: "connecting" });
    expect(model.tone).toBe("neutral");
    expect(model.headline).toBe("Waiting for data");
    expect(model.pillLabel).toBe("Waiting for data");
    expect(checks(model)).toEqual([]);
  });

  it("puts failing checks first and counts them", () => {
    const model = build({
      telemetry: esp32({ imuReady: false, gyroSampleValid: false }),
    });
    expect(model.headline).toBe("2 of 10 need attention");
    expect(model.pillLabel).toBe("2 need attention");
    expect(model.tone).toBe("warn");
    expect(
      checks(model)
        .slice(0, 2)
        .map((row) => [row.label, row.value, row.tone]),
    ).toEqual([
      ["IMU", "Missing", "warn"],
      ["Gyro sample", "Invalid", "warn"],
    ]);
    expect(model.rows.slice(0, 2).map((row) => row.label)).toEqual([
      "Link",
      "Data",
    ]);
  });

  it("is bad when the heartbeat is lost", () => {
    const model = build({ telemetry: esp32({ heartbeatAlive: false }) });
    expect(model.tone).toBe("bad");
    expect(checks(model)[0]).toMatchObject({
      label: "Heartbeat",
      value: "Lost",
      tone: "bad",
    });
  });

  it("counts unreported checks and sorts them above passing ones", () => {
    const model = build({ telemetry: esp32({ imuReady: null }) });
    expect(model.headline).toBe("1 of 10 not reported");
    expect(model.pillLabel).toBe("1 not reported");
    expect(model.tone).toBe("warn");
    expect(checks(model)[0]).toMatchObject({
      label: "IMU",
      value: "-",
      tone: "neutral",
    });
  });

  it("reports all OK only when every check passes on a fresh link", () => {
    const model = build({ telemetry: esp32() });
    expect(model).toMatchObject({
      tone: "good",
      headline: "All systems OK",
      pillLabel: "All OK",
    });
    expect(checks(model).every((row) => row.tone === "good")).toBe(true);
  });

  it("lets a link problem override a healthy snapshot", () => {
    expect(
      build({ telemetry: esp32(), connection: "disconnected" }),
    ).toMatchObject({
      tone: "bad",
      headline: "Disconnected",
      pillLabel: "Disconnected",
    });
    expect(build({ telemetry: esp32(), connection: "stale" })).toMatchObject({
      tone: "warn",
      headline: "Data stale",
      pillLabel: "Data stale",
    });
  });

  it("keeps battery and PS4 controller for ESP32", () => {
    const model = build({
      telemetry: esp32({ ps4Connected: true }, { batteryV: 12.4 }),
    });
    const info = model.rows.filter((row) => row.group === "info");
    expect(info.map((row) => [row.label, row.value])).toEqual([
      ["Battery", "12.40 V"],
      ["PS4 controller", "Connected"],
    ]);
    expect(model.rows.at(-1)?.group).toBe("info");
  });

  it("shows five ROS checks and omits the PS4 row for ROS", () => {
    const model = build({ telemetry: ros2AllHealthy(), source: "ros2" });
    expect(checks(model).map((row) => [row.label, row.value])).toEqual([
      ["ROS inputs", "Ready"],
      ["Drive controller", "Active"],
      ["Odometry", "Live"],
      ["LiDAR", "Live"],
      ["Localization", "Live"],
    ]);
    expect(model.rows.some((row) => row.label === "PS4 controller")).toBe(
      false,
    );
    expect(model.rows.find((row) => row.label === "Battery")?.value).toBe("-");
    expect(model.pillLabel).toBe("All OK");
  });

  it("combines ROS checks with hardware checks", () => {
    const model = build({
      source: "ros2",
      telemetry: ros2AllHealthy(),
      hardware: esp32(
        { imuReady: false, ps4Connected: true },
        { batteryV: 12.4 },
      ),
    });
    expect(checks(model)).toEqual(
      expect.arrayContaining([
        expect.objectContaining({ label: "Localization", value: "Live" }),
        expect.objectContaining({ label: "IMU", value: "Missing", tone: "warn" }),
      ]),
    );
    expect(model.headline).toBe("1 of 15 need attention");
    expect(model.rows).toEqual(
      expect.arrayContaining([
        expect.objectContaining({ key: "battery", value: "12.40 V" }),
        expect.objectContaining({ key: "ps4", value: "Connected" }),
      ]),
    );
  });

  it("shows hardware checks before the first ROS map", () => {
    const model = build({
      source: "ros2",
      connection: "stale",
      telemetry: null,
      hardware: esp32({ imuReady: false }),
    });
    expect(model.headline).toBe("1 of 10 need attention");
    expect(checks(model)[0]).toMatchObject({ label: "IMU", value: "Missing" });
  });

  it("keeps cleared hardware distinct from healthy ROS checks", () => {
    const model = build({
      source: "ros2",
      mode: "robot",
      telemetry: ros2AllHealthy(),
      hardware: null,
    });
    expect(model.headline).toBe("Hardware status unavailable");
    expect(model.rows.map((row) => row.key)).toEqual([
      "link",
      "data",
      "ROS inputs",
      "Drive controller",
      "Odometry",
      "LiDAR",
      "Localization",
    ]);
  });

  it("adds the radar's LiDAR row on ESP32 without changing the robot headline", () => {
    const model = build({
      telemetry: esp32(),
      lidar: {
        connected: true,
        ready: true,
        status_fresh: true,
        link: "usb",
        motor: "RUN",
        scan_hz: 5,
        pwm_fault: true,
        capture_error: null,
        error: "",
      },
    });
    expect(model.rows.find((row) => row.key === "LiDAR")).toMatchObject({
      value: "PWM fault",
      tone: "bad",
      group: "check",
    });
    expect(model.headline).toBe("All systems OK");
  });

  it("omits the LiDAR row on ESP32 when the radar is not polled", () => {
    const model = build({ telemetry: esp32() });
    expect(model.rows.some((row) => row.key === "LiDAR")).toBe(false);
  });
});

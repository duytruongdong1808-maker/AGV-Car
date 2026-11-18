import { pretty, yesNo } from "../components/cards/format";
import type {
  ConnectionState,
  DataSource,
  RobotTelemetry,
} from "../types/telemetry";
import { formatValue } from "./format";
import { lidarHealthRow, type LidarSummary } from "./lidarSummary";
import type {
  OperatorStatusSnapshot,
  OperatorStatusTone,
} from "./operatorStatus";
import { evaluateRobotHealth, type HealthCheck } from "./robotHealth";

export interface HealthRow {
  key: string;
  label: string;
  value: string;
  tone: OperatorStatusTone;
  group: "link" | "check" | "info";
}

/** One model for the Overview health column and the header status pill. */
export interface HealthPanelModel {
  tone: OperatorStatusTone;
  headline: string;
  pillLabel: string;
  rows: HealthRow[];
}

export interface HealthPanelInput {
  status: OperatorStatusSnapshot;
  telemetry: RobotTelemetry | null;
  connection: ConnectionState;
  source: DataSource;
  /** ESP32 only: radar bridge summary; `undefined` when not polled. */
  lidar?: LidarSummary | null;
}

function checkValues(telemetry: RobotTelemetry): Record<string, string> {
  const { hardware, rosHealth } = telemetry;
  return telemetry.source === "ros2"
    ? {
        "ROS inputs": yesNo(rosHealth.ros, "Ready", "Waiting"),
        "Drive controller": yesNo(rosHealth.controller, "Active", "Inactive"),
        Odometry: yesNo(rosHealth.odometry, "Live", "Stale"),
        LiDAR: yesNo(rosHealth.lidar, "Live", "Stale"),
        Localization: yesNo(rosHealth.localization, "Live", "Stale"),
      }
    : {
        "Robot state": pretty(telemetry.state),
        "Fault state": pretty(telemetry.fault),
        "Stop reason": pretty(telemetry.stopReason),
        Heartbeat: yesNo(hardware.heartbeatAlive, "Alive", "Lost"),
        "Motor driver": yesNo(hardware.motorDriver, "Ready", "Missing"),
        "Driver I/O": yesNo(hardware.motorDriverIoOk, "OK", "Fault"),
        IMU: yesNo(hardware.imuReady, "Ready", "Missing"),
        "Gyro sample": yesNo(hardware.gyroSampleValid, "Valid", "Invalid"),
        "Drive calibration": yesNo(
          telemetry.driveCalibrationReady,
          "Ready",
          "Required",
        ),
        "Odometry calibration": yesNo(
          telemetry.odometryCalibrationReady,
          "Ready",
          "Required",
        ),
      };
}

function checkTone(check: HealthCheck): OperatorStatusTone {
  if (check.ok === true) return "good";
  if (check.ok === null) return "neutral";
  return check.label === "Heartbeat" ? "bad" : "warn";
}

/** Failing first, then unreported, then passing; order within a rank is kept. */
function rank(check: HealthCheck): number {
  return check.ok === false ? 0 : check.ok === null ? 1 : 2;
}

function controllerValue(telemetry: RobotTelemetry): string {
  const { ps4Connected, ps4ReceiverReady } = telemetry.hardware;
  if (ps4Connected === true) return "Connected";
  if (ps4ReceiverReady === true) return "No input";
  if (ps4ReceiverReady === false) return "Unavailable";
  return "-";
}

function infoRows(telemetry: RobotTelemetry, source: DataSource): HealthRow[] {
  const battery = telemetry.batteryV;
  const rows: HealthRow[] = [
    {
      key: "battery",
      label: "Battery",
      value:
        battery === null || battery === undefined
          ? "-"
          : `${formatValue(battery, { digits: 2 })} V`,
      tone: "neutral",
      group: "info",
    },
  ];
  if (source === "esp32")
    rows.push({
      key: "ps4",
      label: "PS4 controller",
      value: controllerValue(telemetry),
      tone: "neutral",
      group: "info",
    });
  return rows;
}

export function buildHealthPanel({
  status,
  telemetry,
  connection,
  source,
  lidar,
}: HealthPanelInput): HealthPanelModel {
  const linkRows: HealthRow[] = [
    {
      key: "link",
      label: "Link",
      value: status.connection.label,
      tone: status.connection.tone,
      group: "link",
    },
    {
      key: "data",
      label: "Data",
      value: status.freshness.label,
      tone: status.freshness.tone,
      group: "link",
    },
  ];

  if (connection === "connecting" || (!telemetry && connection === "connected"))
    return {
      tone: "neutral",
      headline: "Waiting for data",
      pillLabel: "Waiting for data",
      rows: linkRows,
    };

  const summary = telemetry ? evaluateRobotHealth(telemetry) : null;
  const values = telemetry ? checkValues(telemetry) : {};
  const checkRows: HealthRow[] = summary
    ? [...summary.checks]
        .sort((a, b) => rank(a) - rank(b))
        .map((check) => ({
          key: check.label,
          label: check.label,
          value: values[check.label] ?? "-",
          tone: checkTone(check),
          group: "check",
        }))
    : [];
  // The radar is an optional bench peripheral, so its row is shown on the
  // twin but kept out of the robot headline counts below.
  const lidarRows =
    source === "esp32" && lidar !== undefined ? [lidarHealthRow(lidar)] : [];
  const rows = [
    ...linkRows,
    ...checkRows,
    ...lidarRows,
    ...(telemetry ? infoRows(telemetry, source) : []),
  ];

  if (connection === "disconnected")
    return {
      tone: "bad",
      headline: "Disconnected",
      pillLabel: "Disconnected",
      rows,
    };
  if (connection === "stale" || status.freshness.tone !== "good" || !summary)
    return {
      tone: "warn",
      headline: "Data stale",
      pillLabel: "Data stale",
      rows,
    };

  const total = summary.checks.length;
  const failing = summary.failing.length;
  const unknown = summary.unknown.length;
  if (failing > 0)
    return {
      tone: checkRows.some((row) => row.tone === "bad") ? "bad" : "warn",
      headline: `${failing} of ${total} need attention`,
      pillLabel: `${failing} need attention`,
      rows,
    };
  if (unknown > 0)
    return {
      tone: "warn",
      headline: `${unknown} of ${total} not reported`,
      pillLabel: `${unknown} not reported`,
      rows,
    };
  return {
    tone: "good",
    headline: "All systems OK",
    pillLabel: "All OK",
    rows,
  };
}

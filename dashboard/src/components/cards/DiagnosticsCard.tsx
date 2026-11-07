import type {
  ConnectionState,
  DataSource,
  RobotTelemetry,
} from "../../types/telemetry";
import { evaluateRobotHealth, type HealthSummary } from "../../lib/robotHealth";
import { Icon } from "../Icon";
import { DataList, DataRow, Panel } from "../ui";
import { pretty, yesNo } from "./format";

function checkTone(summary: HealthSummary, label: string) {
  const ok = summary.checks.find((check) => check.label === label)?.ok;
  return ok === true ? "good" : ok === false ? "warn" : "neutral";
}

function DiagnosticsRows({
  telemetry,
  summary,
}: {
  telemetry: RobotTelemetry;
  summary: HealthSummary;
}) {
  if (telemetry.source === "ros2") {
    const health = telemetry.rosHealth;
    const liveTone = (value: boolean | null | undefined) =>
      value === true ? "good" : value === false ? "warn" : "neutral";
    return (
      <DataList>
        <DataRow
          label="ROS inputs"
          value={yesNo(health.ros, "Ready", "Waiting")}
          tone={liveTone(health.ros)}
        />
        <DataRow
          label="Drive controller"
          value={yesNo(health.controller, "Active", "Inactive")}
          tone={liveTone(health.controller)}
        />
        <DataRow
          label="Odometry"
          value={yesNo(health.odometry, "Live", "Stale")}
          tone={liveTone(health.odometry)}
        />
        <DataRow
          label="LiDAR"
          value={yesNo(health.lidar, "Live", "Stale")}
          tone={liveTone(health.lidar)}
        />
        <DataRow
          label="Localization"
          value={yesNo(health.localization, "Live", "Stale")}
          tone={liveTone(health.localization)}
        />
      </DataList>
    );
  }
  return (
    <DataList>
      <DataRow
        label="Fault state"
        value={pretty(telemetry.fault)}
        tone={
          telemetry.fault === "none"
            ? "good"
            : telemetry.fault
              ? "warn"
              : "neutral"
        }
      />
      <DataRow
        label="Stop reason"
        value={pretty(telemetry.stopReason)}
        tone={checkTone(summary, "Stop reason")}
      />
      <DataRow
        label="Heartbeat"
        value={yesNo(telemetry.hardware.heartbeatAlive, "Alive", "Lost")}
        tone={
          telemetry.hardware.heartbeatAlive === true
            ? "good"
            : telemetry.hardware.heartbeatAlive === false
              ? "bad"
              : "neutral"
        }
      />
      <DataRow
        label="Motor driver"
        value={yesNo(telemetry.hardware.motorDriver, "Ready", "Missing")}
        tone={checkTone(summary, "Motor driver")}
      />
      <DataRow
        label="Driver I/O"
        value={yesNo(telemetry.hardware.motorDriverIoOk, "OK", "Fault")}
        tone={checkTone(summary, "Driver I/O")}
      />
      <DataRow
        label="IMU"
        value={yesNo(telemetry.hardware.imuReady, "Ready", "Missing")}
        tone={checkTone(summary, "IMU")}
      />
      <DataRow
        label="Gyro sample"
        value={yesNo(telemetry.hardware.gyroSampleValid, "Valid", "Invalid")}
        tone={checkTone(summary, "Gyro sample")}
      />
      <DataRow
        label="Drive calibration"
        value={yesNo(telemetry.driveCalibrationReady, "Ready", "Required")}
        tone={telemetry.driveCalibrationReady === false ? "warn" : "neutral"}
      />
      <DataRow
        label="Odometry calibration"
        value={yesNo(telemetry.odometryCalibrationReady, "Ready", "Required")}
        tone={telemetry.odometryCalibrationReady === false ? "warn" : "neutral"}
      />
    </DataList>
  );
}

export function DiagnosticsCard({
  source,
  telemetry,
  connection,
}: {
  source: DataSource;
  telemetry: RobotTelemetry | null;
  connection: ConnectionState;
}) {
  const summary = telemetry ? evaluateRobotHealth(telemetry) : null;
  const waiting = !summary || connection !== "connected";
  const verdict = summary?.verdict ?? "incomplete";
  const nominal = verdict === "nominal";
  const tone = waiting ? "neutral" : nominal ? "good" : "warn";
  return (
    <Panel
      title="Diagnostics / Alerts"
      subtitle={
        source === "ros2"
          ? "ROS gateway health"
          : "Robot safety and hardware state"
      }
      icon="diagnostics"
      className="diagnostics-panel"
    >
      <div className={`diagnostics-summary tone-${tone}`} role="status">
        <Icon
          name={waiting ? "clock" : nominal ? "check" : "alert"}
          size={16}
        />
        <div>
          <strong>
            {waiting
              ? "Waiting for data"
              : nominal
                ? "All systems nominal"
                : verdict === "attention"
                  ? "Attention required"
                  : "Checks incomplete"}
          </strong>
          <span>
            {waiting
              ? "No current robot status received."
              : nominal
                ? `All ${summary!.checks.length} checks report a healthy state.`
                : verdict === "attention"
                  ? `Needs attention: ${summary!.failing.join(", ")}.`
                  : `Not reported: ${summary!.unknown.join(", ")}.`}
          </span>
        </div>
      </div>
      {telemetry && summary ? (
        <DiagnosticsRows telemetry={telemetry} summary={summary} />
      ) : (
        <div className="empty-state">
          <span className="pulse-dot" />
          {connection === "connecting"
            ? "Connecting to telemetry…"
            : "Waiting for robot telemetry"}
        </div>
      )}
    </Panel>
  );
}

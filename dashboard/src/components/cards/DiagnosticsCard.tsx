import type {
  ConnectionState,
  DataSource,
  RobotTelemetry,
} from "../../types/telemetry";
import { Icon } from "../Icon";
import { DataList, DataRow, Panel } from "../ui";
import { pretty, yesNo } from "./format";

function DiagnosticsRows({ telemetry }: { telemetry: RobotTelemetry }) {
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
      <DataRow label="Stop reason" value={pretty(telemetry.stopReason)} />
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

function isNominal(telemetry: RobotTelemetry): boolean {
  if (telemetry.source === "ros2") {
    return (
      telemetry.rosHealth.ros === true &&
      telemetry.rosHealth.controller === true &&
      telemetry.rosHealth.lidar === true &&
      telemetry.rosHealth.localization === true
    );
  }
  return (
    (telemetry.state === "ready" || telemetry.state === "driving") &&
    telemetry.fault === "none" &&
    telemetry.hardware.heartbeatAlive === true &&
    telemetry.hardware.motorDriver === true &&
    telemetry.hardware.imuReady === true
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
  const nominal = telemetry ? isNominal(telemetry) : false;
  const waiting = !telemetry || connection !== "connected";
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
                : "Attention required"}
          </strong>
          <span>
            {waiting
              ? "No current robot status received."
              : nominal
                ? "Available checks report a healthy state."
                : "One or more checks are missing or need attention."}
          </span>
        </div>
      </div>
      {telemetry ? (
        <DiagnosticsRows telemetry={telemetry} />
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

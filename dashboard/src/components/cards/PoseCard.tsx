import { formatValue } from "../../lib/format";
import type { DataSource, RobotTelemetry } from "../../types/telemetry";
import { PosePlot } from "../RobotVisuals";
import { Metric, MetricGrid, Panel } from "../ui";
import { pretty } from "./format";

function yawDegrees(yaw: number | undefined): number | null {
  return yaw === undefined ? null : (yaw * 180) / Math.PI;
}

/** Compact pose readout with a small plot. */
export function OdometryCard({
  source,
  telemetry,
}: {
  source: DataSource;
  telemetry: RobotTelemetry | null;
}) {
  const pose = telemetry?.pose ?? null;
  return (
    <Panel
      title="Odometry position"
      subtitle={
        source === "ros2"
          ? "Estimated pose · ROS map frame"
          : "Estimated pose · ESP32 odometry frame"
      }
      icon="odometry"
      className="odometry-panel"
      action={
        source === "esp32" ? (
          <span className={`tag ${pose ? "tone-good" : ""}`}>
            {pose ? "Valid" : pretty(telemetry?.odometryStatus ?? null)}
          </span>
        ) : undefined
      }
    >
      <div className="odometry-content">
        <MetricGrid columns={3}>
          <Metric
            label="X"
            value={formatValue(pose?.x, { digits: 2 })}
            unit="m"
          />
          <Metric
            label="Y"
            value={formatValue(pose?.y, { digits: 2 })}
            unit="m"
          />
          <Metric
            label="Yaw"
            value={formatValue(yawDegrees(pose?.yaw), { digits: 1 })}
            unit="°"
          />
        </MetricGrid>
        <PosePlot pose={pose} />
      </div>
    </Panel>
  );
}

/** Full-size pose view used on the Telemetry page. */
export function PoseDetailCard({
  source,
  telemetry,
}: {
  source: DataSource;
  telemetry: RobotTelemetry | null;
}) {
  const pose = telemetry?.pose ?? null;
  return (
    <Panel
      title="Odometry position"
      subtitle={
        source === "ros2"
          ? "ROS map-frame pose, when the gateway reports a valid sample."
          : "ESP32 odometry pose, when firmware reports a valid sample."
      }
      icon="odometry"
      className="pose-detail-panel"
      action={
        <span className={`tag ${pose ? "tone-good" : ""}`}>
          {pose
            ? "Valid"
            : telemetry?.odometryStatus
              ? telemetry.odometryStatus.replace(/[-_]+/g, " ")
              : "No sample"}
        </span>
      }
    >
      <div className="pose-detail-layout">
        <PosePlot pose={pose} large />
        <MetricGrid columns={2}>
          <Metric
            label="Position X"
            value={formatValue(pose?.x, { digits: 3 })}
            unit="m"
          />
          <Metric
            label="Position Y"
            value={formatValue(pose?.y, { digits: 3 })}
            unit="m"
          />
          <Metric
            label="Yaw"
            value={formatValue(yawDegrees(pose?.yaw), { digits: 2 })}
            unit="deg"
          />
          <Metric
            label="Frame"
            value={source === "ros2" ? "map" : "odom"}
            unit={source === "ros2" ? "ROS transform" : "ESP32 sample"}
          />
        </MetricGrid>
      </div>
    </Panel>
  );
}

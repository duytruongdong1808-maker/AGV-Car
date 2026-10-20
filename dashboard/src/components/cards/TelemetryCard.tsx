import { formatValue } from "../../lib/format";
import type { DataSource, RobotTelemetry } from "../../types/telemetry";
import { Metric, MetricGrid, Panel } from "../ui";

export function TelemetryCard({
  source,
  telemetry,
}: {
  source: DataSource;
  telemetry: RobotTelemetry | null;
}) {
  const velocity = telemetry?.velocity ?? null;
  return (
    <Panel
      title="Body velocity"
      subtitle={
        source === "ros2"
          ? "ROS odometry · body velocity"
          : "Measured body velocity"
      }
      icon="activity"
      className="telemetry-panel"
    >
      <MetricGrid columns={3}>
        <Metric
          label="vx"
          value={formatValue(velocity?.vx, { digits: 3 })}
          unit="m/s"
          series={1}
        />
        <Metric
          label="vy"
          value={formatValue(velocity?.vy, { digits: 3 })}
          unit="m/s"
          series={2}
        />
        <Metric
          label="wz"
          value={formatValue(velocity?.wz, { digits: 3 })}
          unit="rad/s"
          series={3}
        />
      </MetricGrid>
      {!velocity && (
        <p className="panel-footnote">
          Values appear after a valid odometry sample.
        </p>
      )}
    </Panel>
  );
}

export function CommandCard({
  source,
  telemetry,
}: {
  source: DataSource;
  telemetry: RobotTelemetry | null;
}) {
  const command = telemetry?.command;
  return (
    <Panel
      title={source === "ros2" ? "Control command" : "PS4 command"}
      subtitle={
        source === "ros2"
          ? "The ROS gateway reports measured odometry, not input commands"
          : "Requested velocity · only when the receiver is live"
      }
      icon="gamepad"
      className="command-panel"
    >
      <MetricGrid columns={3}>
        <Metric
          label="vx cmd"
          value={formatValue(command?.vx, { digits: 3 })}
          unit="m/s"
        />
        <Metric
          label="vy cmd"
          value={formatValue(command?.vy, { digits: 3 })}
          unit="m/s"
        />
        <Metric
          label="wz cmd"
          value={formatValue(command?.wz, { digits: 3 })}
          unit="rad/s"
        />
      </MetricGrid>
    </Panel>
  );
}

import { motionDisplayState } from "../../lib/format";
import type { DataSource, RobotTelemetry } from "../../types/telemetry";
import { RobotModel3D } from "../RobotModel3D";
import { Panel } from "../ui";

export function MotionCard({
  source,
  telemetry,
}: {
  source: DataSource;
  telemetry: RobotTelemetry | null;
}) {
  const motion = telemetry?.command ?? telemetry?.velocity ?? null;
  const motionType = telemetry?.command ? "commanded" : "measured";
  const motionState = motionDisplayState(motion, source, motionType);
  const motionSource = telemetry?.command
    ? "Commanded · PS4 input"
    : telemetry?.velocity
      ? source === "ros2"
        ? "Measured · ROS odometry"
        : "Measured · ESP32 odometry"
      : source === "ros2"
        ? "Waiting for valid ROS motion data"
        : "Waiting for valid motion data";

  return (
    <Panel
      title="Motion direction"
      subtitle="Robot frame · 0.01 display threshold"
      icon="robot"
      className="motion-panel"
      action={motion ? <span className="tag">{motionType}</span> : undefined}
    >
      <RobotModel3D motionState={motionState} motionSource={motionSource} />
      <div className="motion-summary">
        <span className="metric-label">Current motion</span>
        <strong>{motionState.label}</strong>
        <span className="motion-summary-source">{motionSource}</span>
      </div>
    </Panel>
  );
}

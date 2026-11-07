import { formatValue } from "../../lib/format";
import type { RobotTelemetry } from "../../types/telemetry";
import { Metric, MetricGrid, Panel } from "../ui";

export function ImuCard({ telemetry }: { telemetry: RobotTelemetry | null }) {
  const gyro = telemetry?.gyro;
  const valid = telemetry?.hardware.gyroSampleValid;
  return (
    <Panel
      title="Inertial measurement unit"
      subtitle="Gyroscope Z axis"
      icon="imu"
      className="imu-panel"
    >
      <MetricGrid columns={3}>
        <Metric
          label="Raw gyro Z"
          value={formatValue(gyro?.rawRadps, { digits: 5 })}
          unit="rad/s"
        />
        <Metric
          label="Calibrated gyro Z"
          value={formatValue(gyro?.calibratedRadps, { digits: 5 })}
          unit="rad/s"
        />
        <Metric
          label="Sample validity"
          value={valid === true ? "Valid" : valid === false ? "Invalid" : "-"}
          unit="latest sample"
          tone={valid === true ? "good" : valid === false ? "bad" : undefined}
        />
      </MetricGrid>
    </Panel>
  );
}

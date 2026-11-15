import { formatValue } from "../lib/format";
import { buildMotionStrip } from "../lib/motionStrip";
import type { DataSource, RobotTelemetry } from "../types/telemetry";

function Reading({
  label,
  value,
  unit,
}: {
  label: string;
  value: string;
  unit: string;
}) {
  return (
    <div className="motion-strip-reading">
      <span className="metric-label">{label}</span>
      <strong>
        {value}
        <small>{unit}</small>
      </strong>
    </div>
  );
}

/** Second answer on Overview: how the robot is driving right now. */
export function MotionStrip({
  source,
  telemetry,
}: {
  source: DataSource;
  telemetry: RobotTelemetry | null;
}) {
  const motion = buildMotionStrip(telemetry, source);
  return (
    <section className="motion-strip glass" aria-label="Current motion">
      <div className="motion-strip-state">
        <span className="metric-label">
          Motion
          {motion.motionType && (
            <span className="tag">{motion.motionType}</span>
          )}
        </span>
        <strong>{motion.label}</strong>
      </div>
      <Reading
        label="Speed"
        value={formatValue(motion.speedMps, { digits: 2 })}
        unit="m/s"
      />
      <Reading
        label="Heading"
        value={formatValue(motion.headingDeg, { digits: 0 })}
        unit="°"
      />
      <Reading
        label="Turn"
        value={formatValue(motion.turnRadS, { digits: 2 })}
        unit="rad/s"
      />
    </section>
  );
}

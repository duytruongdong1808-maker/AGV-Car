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
        label="Turn"
        value={formatValue(motion.turnRadS, { digits: 2 })}
        unit="rad/s"
      />
      <div className="motion-strip-heading">
        <Reading
          label="Heading"
          value={formatValue(motion.headingDeg, { digits: 0 })}
          unit="° from +X"
        />
        <svg viewBox="0 0 56 56" aria-hidden="true" className="heading-dial">
          <circle cx="28" cy="28" r="24" className="heading-dial-ring" />
          <path
            d="M28 6v5M50 28h-5M28 50v-5M6 28h5"
            className="heading-dial-ticks"
          />
          {motion.headingDeg !== null && (
            // Map frame: +X points right and +Y up, so 90° points up.
            <g transform={`rotate(${90 - motion.headingDeg} 28 28)`}>
              <path d="M28 10l6 18-6-3-6 3z" className="heading-dial-needle" />
            </g>
          )}
        </svg>
      </div>
    </section>
  );
}

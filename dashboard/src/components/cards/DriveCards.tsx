import type { CSSProperties } from "react";
import { formatInteger, formatValue } from "../../lib/format";
import type { RobotTelemetry } from "../../types/telemetry";
import { DataList, DataRow, Panel } from "../ui";

const WHEELS = ["FL", "FR", "RL", "RR"] as const;

export function MotorDutyCard({
  telemetry,
}: {
  telemetry: RobotTelemetry | null;
}) {
  return (
    <Panel
      title="Motor duty"
      subtitle="Normalized commanded output"
      icon="motor"
      className="duty-panel"
    >
      <div className="duty-list">
        {WHEELS.map((wheel, index) => {
          const duty = telemetry?.motorDuty[index] ?? null;
          const width = duty === null ? 0 : Math.min(100, Math.abs(duty) * 100);
          return (
            <div className={`duty-row series-${index + 1}`} key={wheel}>
              <span className="duty-wheel">{wheel}</span>
              <div className={`duty-track ${duty === null ? "is-empty" : ""}`}>
                {duty !== null && (
                  <span
                    style={{ "--duty-width": `${width}%` } as CSSProperties}
                  />
                )}
              </div>
              <strong>
                {formatValue(duty === null ? null : duty * 100, {
                  digits: 0,
                  suffix: "%",
                })}
              </strong>
            </div>
          );
        })}
      </div>
      <p className="panel-footnote">
        Values are controller output, not measured wheel speed.
      </p>
    </Panel>
  );
}

const ENCODER_ROWS = [
  { key: "e1Raw", label: "E1 raw", delta: false },
  { key: "e1Delta", label: "E1 delta", delta: true },
  { key: "e2Raw", label: "E2 raw", delta: false },
  { key: "e2Delta", label: "E2 delta", delta: true },
] as const;

export function EncoderCard({
  telemetry,
}: {
  telemetry: RobotTelemetry | null;
}) {
  return (
    <Panel
      title="Encoders"
      subtitle="Motor driver tick readings"
      icon="encoder"
      className="encoder-panel"
    >
      <DataList>
        {ENCODER_ROWS.map((row) => (
          <DataRow
            key={row.key}
            label={row.label}
            value={formatInteger(telemetry?.encoders[row.key])}
            suffix={row.delta ? "Δ ticks" : "ticks"}
          />
        ))}
      </DataList>
    </Panel>
  );
}

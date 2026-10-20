import type { ReactNode } from "react";

export type Tone = "good" | "warn" | "bad" | "neutral" | "info";

/** Label / value / unit readout. Values render in the mono numeric face. */
export function Metric({
  label,
  value,
  unit,
  tone,
  series,
}: {
  label: ReactNode;
  value: ReactNode;
  unit?: ReactNode;
  tone?: Tone;
  series?: 1 | 2 | 3 | 4;
}) {
  return (
    <div
      className={`metric${tone ? ` tone-${tone}` : ""}${series ? ` series-${series}` : ""}`}
    >
      <span className="metric-label">{label}</span>
      <strong className="metric-value">{value}</strong>
      {unit !== undefined && <span className="metric-unit">{unit}</span>}
    </div>
  );
}

export function MetricGrid({
  children,
  columns,
}: {
  children: ReactNode;
  columns?: 2 | 3 | 4;
}) {
  return (
    <div className={`metric-grid${columns ? ` cols-${columns}` : ""}`}>
      {children}
    </div>
  );
}

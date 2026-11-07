import type { ReactNode } from "react";
import type { Tone } from "./Metric";

export function DataList({ children }: { children: ReactNode }) {
  return <dl className="data-list">{children}</dl>;
}

export function DataRow({
  label,
  value,
  tone = "neutral",
  suffix,
}: {
  label: ReactNode;
  value: ReactNode;
  tone?: Tone;
  suffix?: ReactNode;
}) {
  return (
    <div className="data-row">
      <dt>{label}</dt>
      <dd className={`tone-${tone}`}>
        {value}
        {suffix && <small>{suffix}</small>}
      </dd>
    </div>
  );
}

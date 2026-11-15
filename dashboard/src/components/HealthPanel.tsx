import type { HealthPanelModel, HealthRow } from "../lib/healthPanel";
import { Icon } from "./Icon";
import { Panel } from "./ui";

function Row({ row }: { row: HealthRow }) {
  const state = row.tone === "good" ? "is-ok" : `tone-${row.tone}`;
  return (
    <div className={`health-row ${state}`}>
      <dt>
        <i aria-hidden="true" />
        {row.label}
      </dt>
      <dd>{row.value}</dd>
    </div>
  );
}

/** First answer on Overview: is the robot OK, and what is not. */
export function HealthPanel({ health }: { health: HealthPanelModel }) {
  const status = health.rows.filter((row) => row.group !== "info");
  const info = health.rows.filter((row) => row.group === "info");
  return (
    <Panel title="System health" icon="diagnostics" className="health-panel">
      <div className={`health-headline tone-${health.tone}`} role="status">
        <Icon
          name={
            health.tone === "good"
              ? "check"
              : health.tone === "neutral"
                ? "clock"
                : "alert"
          }
          size={18}
        />
        <strong>{health.headline}</strong>
      </div>
      <dl className="health-list">
        {status.map((row) => (
          <Row key={row.key} row={row} />
        ))}
      </dl>
      {info.length > 0 && (
        <dl className="health-list health-info">
          {info.map((row) => (
            <Row key={row.key} row={row} />
          ))}
        </dl>
      )}
    </Panel>
  );
}

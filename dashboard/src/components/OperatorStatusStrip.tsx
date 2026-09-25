import {
  buildOperatorStatus,
  type OperatorReadout,
  type OperatorStatusInput,
} from "../lib/operatorStatus";
import { Icon, type IconName } from "./Icon";

type OperatorStatusStripProps = Omit<OperatorStatusInput, "now"> & {
  now?: number;
};

const STATUS_ITEMS: Array<{
  key: "connection" | "freshness" | "robot" | "fault" | "motion";
  title: string;
  icon: IconName;
}> = [
  { key: "connection", title: "Connection", icon: "wifi" },
  { key: "freshness", title: "Data freshness", icon: "clock" },
  { key: "robot", title: "Robot state", icon: "robot" },
  { key: "fault", title: "Fault / stop", icon: "diagnostics" },
  { key: "motion", title: "Motion", icon: "activity" },
];

function StatusItem({
  title,
  icon,
  readout,
}: {
  title: string;
  icon: IconName;
  readout: OperatorReadout;
}) {
  return (
    <div className={`operator-status-item tone-${readout.tone}`}>
      <span className="operator-status-label">
        <Icon name={icon} size={16} />
        {title}
      </span>
      <strong>{readout.label}</strong>
      <span className="operator-status-detail">{readout.detail}</span>
    </div>
  );
}

export function OperatorStatusStrip({
  now = Date.now(),
  ...input
}: OperatorStatusStripProps) {
  const status = buildOperatorStatus({ ...input, now });

  return (
    <section
      className="operator-status-strip"
      aria-label="Robot operating status"
    >
      {STATUS_ITEMS.map((item) => (
        <StatusItem
          key={item.key}
          title={item.title}
          icon={item.icon}
          readout={status[item.key]}
        />
      ))}
    </section>
  );
}

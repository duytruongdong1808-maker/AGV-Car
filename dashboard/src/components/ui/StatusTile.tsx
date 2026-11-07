import { Icon, type IconName } from "../Icon";
import type { Tone } from "./Metric";

export function StatusTile({
  title,
  value,
  detail,
  icon,
  tone = "neutral",
}: {
  title: string;
  value: string;
  detail: string;
  icon: IconName;
  tone?: Tone;
}) {
  return (
    <article className={`status-tile tone-${tone}`}>
      <span className="status-tile-head">
        <Icon name={icon} size={14} />
        {title}
      </span>
      <strong className="status-tile-value">{value}</strong>
      <span className="status-tile-detail">{detail}</span>
    </article>
  );
}

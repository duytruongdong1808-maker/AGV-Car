import type { ReactNode } from "react";
import { Icon, type IconName } from "../Icon";

interface PanelProps {
  title: string;
  subtitle?: string;
  icon?: IconName;
  className?: string;
  children: ReactNode;
  action?: ReactNode;
}

export function Panel({
  title,
  subtitle,
  icon,
  className = "",
  children,
  action,
}: PanelProps) {
  return (
    <section className={`panel ${className}`.trim()}>
      <header className="panel-heading">
        <div className="panel-title-wrap">
          {icon && (
            <span className="panel-icon" aria-hidden="true">
              <Icon name={icon} size={16} />
            </span>
          )}
          <div>
            <h2>{title}</h2>
            {subtitle && <p>{subtitle}</p>}
          </div>
        </div>
        {action && <div className="panel-action">{action}</div>}
      </header>
      <div className="panel-body">{children}</div>
    </section>
  );
}

import type { NavItem } from "../app/navigation";
import type { ThemePreference } from "../app/useTheme";
import { Icon, type IconName } from "../components/Icon";
import type {
  OperatorReadout,
  OperatorStatusSnapshot,
} from "../lib/operatorStatus";

const READOUTS: Array<{
  key: keyof OperatorStatusSnapshot;
  title: string;
  icon: IconName;
}> = [
  { key: "connection", title: "Link", icon: "wifi" },
  { key: "freshness", title: "Data", icon: "clock" },
  { key: "robot", title: "Robot", icon: "robot" },
  { key: "fault", title: "Fault / stop", icon: "diagnostics" },
  { key: "motion", title: "Motion", icon: "activity" },
];

const THEME_LABEL: Record<ThemePreference, string> = {
  dark: "Dark",
  light: "Light",
  system: "Auto",
};

function Readout({
  title,
  icon,
  readout,
}: {
  title: string;
  icon: IconName;
  readout: OperatorReadout;
}) {
  return (
    <div
      className={`readout tone-${readout.tone}`}
      title={`${title}: ${readout.label} — ${readout.detail}`}
    >
      <span className="readout-label">
        <Icon name={icon} size={12} />
        {title}
      </span>
      <strong className="readout-value">
        <i aria-hidden="true" />
        {readout.label}
      </strong>
      <span className="sr-only">{readout.detail}</span>
    </div>
  );
}

export function StatusBar({
  page,
  status,
  lidarPage,
  theme,
  menuOpen,
  onMenu,
  onThemeCycle,
}: {
  page: NavItem;
  status: OperatorStatusSnapshot;
  lidarPage: boolean;
  theme: ThemePreference;
  menuOpen: boolean;
  onMenu: () => void;
  onThemeCycle: () => void;
}) {
  return (
    <header className="statusbar">
      <div className="statusbar-title">
        <button
          type="button"
          className="icon-button mobile-menu"
          onClick={onMenu}
          aria-label="Open navigation"
          aria-expanded={menuOpen}
          aria-controls="main-navigation"
        >
          <Icon name="menu" size={18} />
        </button>
        <div>
          <h1>{page.label}</h1>
          <p>{page.description}</p>
        </div>
      </div>
      <section
        className="statusbar-readouts"
        aria-label="Robot operating status"
      >
        {lidarPage ? (
          <div className="readout readout-wide tone-neutral">
            <span className="readout-label">
              <Icon name="lidar" size={12} />
              LiDAR USB
            </span>
            <strong className="readout-value">
              <i aria-hidden="true" />
              Status shown in radar
            </strong>
          </div>
        ) : (
          READOUTS.map((item) => (
            <Readout
              key={item.key}
              title={item.title}
              icon={item.icon}
              readout={status[item.key]}
            />
          ))
        )}
      </section>
      <button
        type="button"
        className="theme-toggle"
        onClick={onThemeCycle}
        aria-label={`Color theme is ${theme}. Activate to change theme.`}
        title={`Theme: ${THEME_LABEL[theme]}`}
      >
        <span aria-hidden="true">◐</span>
        <span>{THEME_LABEL[theme]}</span>
      </button>
    </header>
  );
}

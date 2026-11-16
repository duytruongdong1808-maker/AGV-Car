import type { NavItem } from "../app/navigation";
import type { ThemePreference } from "../app/useTheme";
import { Icon } from "../components/Icon";
import type { HealthPanelModel } from "../lib/healthPanel";

const THEME_LABEL: Record<ThemePreference, string> = {
  dark: "Dark",
  light: "Light",
  system: "Auto",
};

export function StatusBar({
  page,
  health,
  lidarPage,
  theme,
  menuOpen,
  onMenu,
  onThemeCycle,
  onShowOverview,
}: {
  page: NavItem;
  health: HealthPanelModel;
  lidarPage: boolean;
  theme: ThemePreference;
  menuOpen: boolean;
  onMenu: () => void;
  onThemeCycle: () => void;
  onShowOverview: () => void;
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
      <section className="statusbar-status" aria-label="Robot operating status">
        {lidarPage ? (
          <div className="status-pill tone-neutral">
            <Icon name="lidar" size={13} />
            <span>LiDAR USB · Status shown in radar</span>
          </div>
        ) : (
          <button
            type="button"
            className={`status-pill tone-${health.tone}`}
            onClick={onShowOverview}
            title={`${health.headline} — open Overview`}
          >
            <i aria-hidden="true" />
            <span>{health.pillLabel}</span>
            <span className="sr-only">{health.headline}. Open Overview.</span>
          </button>
        )}
      </section>
      <button
        type="button"
        className="theme-toggle"
        onClick={onThemeCycle}
        aria-label={`Color theme is ${theme}. Activate to change theme.`}
        title={`Theme: ${THEME_LABEL[theme]}`}
      >
        <svg aria-hidden="true" width="14" height="14" viewBox="0 0 16 16">
          <circle cx="8" cy="8" r="6.5" fill="none" stroke="currentColor" strokeWidth="1.5" />
          <path d="M8 1.5a6.5 6.5 0 0 1 0 13Z" fill="currentColor" />
        </svg>
        <span>{THEME_LABEL[theme]}</span>
      </button>
    </header>
  );
}

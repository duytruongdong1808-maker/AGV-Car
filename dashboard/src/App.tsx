import { useEffect, useLayoutEffect, useState } from "react";
import {
  DiagnosticsCard,
  EncoderCard,
  HardwareResourcesCard,
  MapLocationCard,
  MotionCard,
  MotorDutyCard,
  Panel,
  SpeedTrendCard,
  StatusCards,
  TelemetryCard,
} from "./components/Cards";
import { Icon, type IconName } from "./components/Icon";
import { PosePlot } from "./components/RobotVisuals";
import { formatValue } from "./lib/format";
import { useRobotTelemetry } from "./hooks/useRobotTelemetry";
import { GestureControlPanel } from "./components/GestureControlPanel";
import { LidarPage } from "./components/LidarPage";
import { OperatorStatusStrip } from "./components/OperatorStatusStrip";
import { buildOperatorStatus } from "./lib/operatorStatus";
import type { ConnectionState, DataSource } from "./types/telemetry";

type PageKey =
  | "overview"
  | "control"
  | "telemetry"
  | "sensors"
  | "lidar"
  | "odometry"
  | "diagnostics"
  | "settings";

const NAV_ITEMS: Array<{ key: PageKey; label: string; icon: IconName }> = [
  { key: "overview", label: "Overview", icon: "overview" },
  { key: "control", label: "Manual Control", icon: "control" },
  { key: "telemetry", label: "Telemetry", icon: "telemetry" },
  { key: "sensors", label: "Sensors", icon: "sensors" },
  { key: "lidar", label: "LiDAR", icon: "lidar" },
  { key: "odometry", label: "Odometry", icon: "odometry" },
  { key: "diagnostics", label: "Diagnostics", icon: "diagnostics" },
  { key: "settings", label: "Settings", icon: "settings" },
];

const PAGE_COPY: Record<PageKey, { title: string; description: string }> = {
  overview: {
    title: "Overview",
    description: "Robot status and recent motion telemetry.",
  },
  control: {
    title: "Manual Control",
    description:
      "Check each safety interlock, select Camera when ready, monitor the drive lease, or return to PS4.",
  },
  telemetry: {
    title: "Telemetry",
    description:
      "Measured velocity and command values received from the robot.",
  },
  sensors: {
    title: "Sensors",
    description: "Hardware readiness and the latest valid sensor readings.",
  },
  lidar: {
    title: "LiDAR",
    description: "Radar LDS02RR · USB riêng · Motor M4, TX vào A1 / GPIO2.",
  },
  odometry: {
    title: "Odometry",
    description:
      "Robot pose in the world frame, when odometry reports a valid sample.",
  },
  diagnostics: {
    title: "Diagnostics",
    description: "Fault, stop, heartbeat and source health signals.",
  },
  settings: {
    title: "Settings",
    description: "Local robot endpoint and polling configuration.",
  },
};

function endpointHost(): string {
  if (window.location.port === "8765") return "ROS 2 gateway · 127.0.0.1";
  try {
    const hostname = new URL(__ROBOT_BASE_URL__).hostname;
    return /^\d{1,3}(\.\d{1,3}){3}$/.test(hostname)
      ? `IP ${hostname}`
      : hostname;
  } catch {
    return "-";
  }
}

function connectionLabel(state: ConnectionState): string {
  if (state === "connected") return "Connected";
  if (state === "connecting") return "Connecting";
  if (state === "stale") return "Data stale";
  return "Disconnected";
}

type ThemePreference = "system" | "light" | "dark";
const THEME_STORAGE_KEY = "mecanum-dashboard-theme";

function storedTheme(): ThemePreference {
  try {
    const saved = window.localStorage.getItem(THEME_STORAGE_KEY);
    return saved === "light" || saved === "dark" ? saved : "system";
  } catch {
    return "system";
  }
}

function Sidebar({
  active,
  source,
  onSelect,
  open,
  onClose,
}: {
  active: PageKey;
  source: DataSource;
  onSelect: (page: PageKey) => void;
  open: boolean;
  onClose: () => void;
}) {
  return (
    <>
      <div
        className={`sidebar-scrim ${open ? "is-visible" : ""}`}
        onClick={onClose}
        aria-hidden="true"
      />
      <aside
        className={`sidebar ${open ? "is-open" : ""}`}
        aria-label="Main navigation"
        id="main-navigation"
      >
        <div className="brand-lockup">
          <span className="brand-mark">
            <Icon name="robot" size={23} />
          </span>
          <span className="brand-copy">
            <strong>MECANUM</strong>
            <small>ROBOT SYSTEMS</small>
          </span>
          <button
            className="sidebar-close"
            onClick={onClose}
            aria-label="Close navigation"
          >
            <Icon name="close" size={19} />
          </button>
        </div>
        <div className="sidebar-section-label">Workspace</div>
        <nav className="side-nav">
          {NAV_ITEMS.map((item) => (
            <button
              key={item.key}
              className={`nav-item ${active === item.key ? "is-active" : ""}`}
              onClick={() => {
                onSelect(item.key);
                onClose();
              }}
              aria-current={active === item.key ? "page" : undefined}
            >
              <Icon name={item.icon} size={19} />
              <span>{item.label}</span>
              {active === item.key && <span className="nav-active-dot" />}
            </button>
          ))}
        </nav>
        <div className="sidebar-bottom">
          <div className="sidebar-bot-card">
            <div className="sidebar-bot-heading">
              <span className="sidebar-bot-avatar">
                <Icon name="robot" size={18} />
              </span>
              <strong>AGV car</strong>
              <span className="local-tag">LOCAL</span>
            </div>
            <p>
              Mecanum autonomous
              <br />
              mobile robot
            </p>
            <div className="sidebar-rule" />
            <span className="sidebar-caption">
              Monitor · Diagnose · Explore
            </span>
          </div>
          <p className="sidebar-privacy">
            <span className="privacy-dot" />
            {active === "lidar"
              ? "Local session · LiDAR USB"
              : source === "ros2"
                ? "ROS session · Read-only"
                : active === "control"
                  ? "Local session · Gesture control"
                  : "Local session · Telemetry"}
          </p>
        </div>
      </aside>
    </>
  );
}

function Header({
  page,
  connection,
  source,
  theme,
  menuOpen,
  onMenu,
  onThemeCycle,
}: {
  page: PageKey;
  connection: ConnectionState;
  source: "esp32" | "ros2";
  theme: ThemePreference;
  menuOpen: boolean;
  onMenu: () => void;
  onThemeCycle: () => void;
}) {
  const copy = PAGE_COPY[page];

  return (
    <header className="topbar">
      <div className="topbar-title">
        <button
          className="mobile-menu"
          onClick={onMenu}
          aria-label="Open navigation"
          aria-expanded={menuOpen}
          aria-controls="main-navigation"
        >
          <Icon name="menu" size={21} />
        </button>
        <div>
          <div className="breadcrumb">
            <span>CONTROL ROOM</span>
            <span className="breadcrumb-separator">/</span>
            <span>{copy.title.toUpperCase()}</span>
          </div>
          <h1>AGV car control room</h1>
          <p>
            Mecanum mobile robot ·{" "}
            <span className="topbar-project">University Robotics Project</span>
          </p>
        </div>
      </div>
      <div className="topbar-meta">
        <div
          className={
            page === "lidar"
              ? "connection-pill"
              : `connection-pill connection-${connection}`
          }
        >
          <span className="connection-dot" />
          <span>
            <strong>
              {page === "lidar" ? "LiDAR USB" : connectionLabel(connection)}
            </strong>
            <small>
              {page === "lidar"
                ? "Status tại radar"
                : source === "ros2"
                  ? "ROS 2 gateway"
                  : endpointHost()}
            </small>
          </span>
        </div>
        <button
          type="button"
          className="theme-toggle"
          onClick={onThemeCycle}
          aria-label={`Color theme is ${theme}. Activate to change theme.`}
          title={`Theme: ${theme}`}
        >
          <span aria-hidden="true">◐</span>
          <span>Theme · {theme}</span>
        </button>
      </div>
    </header>
  );
}

function TelemetryPage({
  source,
  telemetry,
  history,
  connection,
}: {
  source: DataSource;
  telemetry: ReturnType<typeof useRobotTelemetry>["telemetry"];
  history: ReturnType<typeof useRobotTelemetry>["history"];
  connection: ConnectionState;
}) {
  const command = telemetry?.command;
  return (
    <div className="single-page-grid telemetry-page-grid">
      <TelemetryCard source={source} telemetry={telemetry} />
      <Panel
        title={source === "ros2" ? "Control command" : "PS4 command"}
        subtitle={
          source === "ros2"
            ? "The ROS gateway reports measured odometry, not input commands"
            : "Requested velocity · only when the receiver is live"
        }
        icon="gamepad"
      >
        <div className="command-readings">
          <div>
            <span>vx</span>
            <strong>{formatValue(command?.vx, { digits: 3 })}</strong>
            <small>m/s</small>
          </div>
          <div>
            <span>vy</span>
            <strong>{formatValue(command?.vy, { digits: 3 })}</strong>
            <small>m/s</small>
          </div>
          <div>
            <span>wz</span>
            <strong>{formatValue(command?.wz, { digits: 3 })}</strong>
            <small>rad/s</small>
          </div>
        </div>
      </Panel>
      <SpeedTrendCard
        source={source}
        history={history}
        stale={connection !== "connected" && history.length > 0}
      />
    </div>
  );
}

function SensorsPage({
  source,
  telemetry,
  connection,
  endpoint,
}: {
  source: DataSource;
  telemetry: ReturnType<typeof useRobotTelemetry>["telemetry"];
  connection: ConnectionState;
  endpoint: string;
}) {
  const gyro = telemetry?.gyro;
  return (
    <div className="single-page-grid sensor-page-grid">
      <StatusCards
        source={source}
        telemetry={telemetry}
        connection={connection}
        endpoint={endpoint}
      />
      <Panel
        title="Inertial measurement unit"
        subtitle="Gyroscope Z axis"
        icon="imu"
      >
        <div className="sensor-measurements">
          <div>
            <span>Raw gyro Z</span>
            <strong>{formatValue(gyro?.rawRadps, { digits: 5 })}</strong>
            <small>rad/s</small>
          </div>
          <div>
            <span>Calibrated gyro Z</span>
            <strong>{formatValue(gyro?.calibratedRadps, { digits: 5 })}</strong>
            <small>rad/s</small>
          </div>
          <div>
            <span>Sample validity</span>
            <strong>
              {telemetry?.hardware.gyroSampleValid === true
                ? "Valid"
                : telemetry?.hardware.gyroSampleValid === false
                  ? "Invalid"
                  : "-"}
            </strong>
            <small>latest sample</small>
          </div>
        </div>
      </Panel>
      <EncoderCard telemetry={telemetry} />
      <MotorDutyCard telemetry={telemetry} />
    </div>
  );
}

function OdometryPage({
  source,
  telemetry,
}: {
  source: DataSource;
  telemetry: ReturnType<typeof useRobotTelemetry>["telemetry"];
}) {
  const pose = telemetry?.pose ?? null;
  return (
    <div className="single-page-grid odometry-page-grid">
      <Panel
        title="Odometry position"
        subtitle={
          source === "ros2"
            ? "ROS map-frame pose, when the gateway reports a valid sample."
            : "ESP32 odometry pose, when firmware reports a valid sample."
        }
        icon="odometry"
        className="large-pose-panel"
      >
        <div className="large-pose-layout">
          <PosePlot pose={pose} large />
          <div className="large-pose-readings">
            <div>
              <span>Position X</span>
              <strong>{formatValue(pose?.x, { digits: 3 })}</strong>
              <small>metres</small>
            </div>
            <div>
              <span>Position Y</span>
              <strong>{formatValue(pose?.y, { digits: 3 })}</strong>
              <small>metres</small>
            </div>
            <div>
              <span>Yaw</span>
              <strong>
                {formatValue(pose ? (pose.yaw * 180) / Math.PI : null, {
                  digits: 2,
                })}
              </strong>
              <small>degrees</small>
            </div>
            <div>
              <span>Odometry state</span>
              <strong>
                {pose
                  ? "Valid"
                  : telemetry?.odometryStatus
                    ? telemetry.odometryStatus.replace(/[-_]+/g, " ")
                    : "-"}
              </strong>
              <small>
                {source === "ros2" ? "ROS transform" : "ESP32 sample"}
              </small>
            </div>
          </div>
        </div>
      </Panel>
      <TelemetryCard source={source} telemetry={telemetry} />
    </div>
  );
}

function SettingsPage({ source }: { source: "esp32" | "ros2" }) {
  const endpoint =
    source === "ros2"
      ? "127.0.0.1:8765 · private ROS gateway session"
      : __ROBOT_BASE_URL__;
  return (
    <div className="single-page-grid settings-page-grid">
      <Panel
        title="Robot endpoint"
        subtitle="Local development connection"
        icon="server"
      >
        <div className="setting-field">
          <span>Configured target</span>
          <code>{endpoint}</code>
          <p>
            {source === "ros2"
              ? "The session token is supplied by the gateway in this page's URL."
              : "The Vite development server proxies /api/robot/status to this target."}
          </p>
        </div>
        <div className="settings-code">
          <span>dashboard/.env.local</span>
          <code>VITE_ROBOT_BASE_URL=http://192.168.x.x</code>
        </div>
        <p className="panel-footnote">
          Change the hostname or address, then restart the local dashboard. The
          default is http://orc-k2.local.
        </p>
      </Panel>
      <Panel title="Polling" subtitle="Telemetry service limits" icon="clock">
        <div className="settings-specs">
          <div>
            <span>Polling interval</span>
            <strong>400 ms</strong>
          </div>
          <div>
            <span>Request timeout</span>
            <strong>1,200 ms</strong>
          </div>
          <div>
            <span>Stale data policy</span>
            <strong>Clear current values</strong>
          </div>
          <div>
            <span>Trend history</span>
            <strong>90 valid samples</strong>
          </div>
        </div>
        <p className="panel-footnote">
          Only completed, valid odometry samples enter the trend history.
        </p>
      </Panel>
    </div>
  );
}

function PageContent({
  page,
  source,
  telemetry,
  connection,
  lastPacketAt,
  endpoint,
  history,
  theme,
}: {
  page: PageKey;
  source: DataSource;
  telemetry: ReturnType<typeof useRobotTelemetry>["telemetry"];
  connection: ConnectionState;
  lastPacketAt: number | null;
  endpoint: string;
  history: ReturnType<typeof useRobotTelemetry>["history"];
  theme: ThemePreference;
}) {
  switch (page) {
    case "overview":
      return (
        <>
          <OperatorStatusStrip
            connection={connection}
            source={source}
            endpoint={endpoint}
            telemetry={telemetry}
            lastPacketAt={lastPacketAt}
          />
          <div className="overview-operations">
            <MapLocationCard
              source={source}
              telemetry={telemetry}
              connection={connection}
              theme={theme}
            />
            <div className="overview-rail">
              <MotionCard source={source} telemetry={telemetry} />
            </div>
          </div>
          <div className="overview-grid overview-secondary">
            <TelemetryCard source={source} telemetry={telemetry} />
            <SpeedTrendCard
              source={source}
              history={history}
              stale={connection !== "connected" && history.length > 0}
            />
            <DiagnosticsCard
              source={source}
              telemetry={telemetry}
              connection={connection}
            />
          </div>
        </>
      );
    case "control":
      return (
        <GestureControlPanel
          source={source}
          telemetry={telemetry}
          connection={connection}
        />
      );
    case "telemetry":
      return (
        <TelemetryPage
          source={source}
          telemetry={telemetry}
          history={history}
          connection={connection}
        />
      );
    case "sensors":
      return (
        <SensorsPage
          source={source}
          telemetry={telemetry}
          connection={connection}
          endpoint={endpoint}
        />
      );
    case "odometry":
      return <OdometryPage source={source} telemetry={telemetry} />;
    case "lidar":
      return null;
    case "diagnostics":
      return (
        <>
          <DiagnosticsCard
            source={source}
            telemetry={telemetry}
            connection={connection}
          />
          <HardwareResourcesCard source={source} telemetry={telemetry} />
        </>
      );
    case "settings":
      return <SettingsPage source={source} />;
  }
}

export default function App() {
  const telemetryState = useRobotTelemetry();
  const [page, setPage] = useState<PageKey>("overview");
  const [lidarVisited, setLidarVisited] = useState(false);
  const [menuOpen, setMenuOpen] = useState(false);
  const [theme, setTheme] = useState<ThemePreference>(storedTheme);
  const [systemPrefersDark, setSystemPrefersDark] = useState(
    () => window.matchMedia?.("(prefers-color-scheme: dark)").matches ?? false,
  );
  const effectiveTheme =
    theme === "system" ? (systemPrefersDark ? "dark" : "light") : theme;
  const copy = PAGE_COPY[page];
  const endpoint = endpointHost();
  const operatorStatus = buildOperatorStatus({
    connection: telemetryState.connection,
    source: telemetryState.source,
    endpoint,
    telemetry: telemetryState.telemetry,
    lastPacketAt: telemetryState.lastPacketAt,
    now: Date.now(),
  });

  useEffect(() => {
    const media = window.matchMedia("(prefers-color-scheme: dark)");
    const update = (event: MediaQueryListEvent) =>
      setSystemPrefersDark(event.matches);
    setSystemPrefersDark(media.matches);
    media.addEventListener("change", update);
    try {
      window.localStorage.setItem(THEME_STORAGE_KEY, theme);
    } catch {
      // Theme selection still applies for this page when storage is unavailable.
    }
    return () => media.removeEventListener("change", update);
  }, [theme]);

  useLayoutEffect(() => {
    document.documentElement.dataset.theme = effectiveTheme;
  }, [effectiveTheme]);

  const cycleTheme = () => {
    setTheme((current) =>
      current === "system" ? "light" : current === "light" ? "dark" : "system",
    );
  };

  const selectPage = (next: PageKey) => {
    if (next === "lidar") setLidarVisited(true);
    setPage(next);
  };

  return (
    <div className="app-shell" data-theme={effectiveTheme}>
      <a className="skip-link" href="#page-content">
        Skip to main content
      </a>
      <Sidebar
        active={page}
        source={telemetryState.source}
        onSelect={selectPage}
        open={menuOpen}
        onClose={() => setMenuOpen(false)}
      />
      <main className="main-column">
        <Header
          page={page}
          connection={telemetryState.connection}
          source={telemetryState.source}
          onMenu={() => setMenuOpen(true)}
          theme={theme}
          menuOpen={menuOpen}
          onThemeCycle={cycleTheme}
        />
        <div className="content-area" id="page-content">
          <div className="content-intro">
            <div>
              <span className="page-eyebrow">
                MECANUM AGV ·{" "}
                {page === "lidar"
                  ? "LOCAL LIDAR USB"
                  : telemetryState.source === "ros2"
                    ? "ROS 2 SESSION"
                    : "LOCAL TELEMETRY"}
              </span>
              <h2>{copy.title}</h2>
              <p>{copy.description}</p>
            </div>
            {page !== "lidar" && (
              <div
                className={`snapshot-badge ${operatorStatus.freshness.tone === "good" ? "is-live" : ""}`}
              >
                <span className="snapshot-light" />
                <span>
                  {operatorStatus.freshness.tone === "good"
                    ? "Live snapshot"
                    : operatorStatus.freshness.label}
                </span>
              </div>
            )}
          </div>
          {page !== "lidar" &&
            telemetryState.error &&
            telemetryState.connection !== "connecting" && (
              <div
                className={`connection-notice ${telemetryState.connection === "disconnected" ? "is-error" : ""}`}
                role="status"
              >
                <Icon
                  name={
                    telemetryState.connection === "connected" ? "info" : "alert"
                  }
                  size={17}
                />
                <span>
                  {telemetryState.connection === "stale"
                    ? `${telemetryState.error ?? "Robot data is stale"}. Live values are cleared until a valid snapshot arrives.`
                    : telemetryState.error}
                </span>
              </div>
            )}
          {lidarVisited && page !== "lidar" && (
            <div className="lidar-background-notice" role="status">
              <Icon name="lidar" size={18} />
              <span>Phiên LiDAR vẫn mở khi chuyển tab.</span>
              <button type="button" onClick={() => selectPage("lidar")}>
                Trở về radar / Dừng motor
              </button>
            </div>
          )}
          <LidarPage active={page === "lidar"} visited={lidarVisited} />
          <PageContent
            page={page}
            source={telemetryState.source}
            telemetry={telemetryState.telemetry}
            connection={telemetryState.connection}
            lastPacketAt={telemetryState.lastPacketAt}
            endpoint={endpoint}
            history={telemetryState.history}
            theme={effectiveTheme}
          />
          <footer className="app-footer">
            <span>AGV car · Mecanum mobile platform</span>
            <span>
              <i />
              {page === "lidar"
                ? "LiDAR USB · Start / Stop trong radar"
                : page === "control" && telemetryState.source === "esp32"
                  ? "Gesture lease · PS4 priority"
                  : "Read-only telemetry · Local connection"}
            </span>
          </footer>
        </div>
      </main>
    </div>
  );
}

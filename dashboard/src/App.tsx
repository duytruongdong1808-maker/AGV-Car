import { useEffect, useState } from "react";
import {
  DiagnosticsCard,
  EncoderCard,
  MotionCard,
  MotorDutyCard,
  OdometryCard,
  Panel,
  SpeedTrendCard,
  StatusCards,
  TelemetryCard,
} from "./components/Cards";
import { Icon, type IconName } from "./components/Icon";
import { PosePlot } from "./components/RobotVisuals";
import { formatAge, formatValue } from "./lib/format";
import { useRobotTelemetry } from "./hooks/useRobotTelemetry";
import type { ConnectionState } from "./types/telemetry";

type PageKey =
  | "overview"
  | "control"
  | "telemetry"
  | "sensors"
  | "odometry"
  | "diagnostics"
  | "settings";

const NAV_ITEMS: Array<{ key: PageKey; label: string; icon: IconName }> = [
  { key: "overview", label: "Overview", icon: "overview" },
  { key: "control", label: "Manual Control", icon: "control" },
  { key: "telemetry", label: "Telemetry", icon: "telemetry" },
  { key: "sensors", label: "Sensors", icon: "sensors" },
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
      "Controller status and the current read-only control boundary.",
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
  if (state === "stale") return "Waiting for data";
  return "Disconnected";
}

function Sidebar({
  active,
  onSelect,
  open,
  onClose,
}: {
  active: PageKey;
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
              <strong>ORC K2</strong>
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
            <span className="privacy-dot" /> Local session · Read-only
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
  lastPacketAt,
  onMenu,
}: {
  page: PageKey;
  connection: ConnectionState;
  source: "esp32" | "ros2";
  lastPacketAt: number | null;
  onMenu: () => void;
}) {
  const [now, setNow] = useState(() => new Date());
  useEffect(() => {
    const timer = setInterval(() => setNow(new Date()), 1000);
    return () => clearInterval(timer);
  }, []);
  const copy = PAGE_COPY[page];

  return (
    <header className="topbar">
      <div className="topbar-title">
        <button
          className="mobile-menu"
          onClick={onMenu}
          aria-label="Open navigation"
        >
          <Icon name="menu" size={21} />
        </button>
        <div>
          <div className="breadcrumb">
            <span>CONTROL ROOM</span>
            <span className="breadcrumb-separator">/</span>
            <span>{copy.title.toUpperCase()}</span>
          </div>
          <h1>Mecanum Robot Control Dashboard</h1>
          <p>
            Monitor <i /> Control <i /> Explore{" "}
            <span className="topbar-project">University Robotics Project</span>
          </p>
        </div>
      </div>
      <div className="topbar-meta">
        <div className={`connection-pill connection-${connection}`}>
          <span className="connection-dot" />
          <span>
            <strong>{connectionLabel(connection)}</strong>
            <small>
              {source === "ros2" ? "ROS 2 gateway" : endpointHost()}
            </small>
          </span>
        </div>
        <div className="header-stat">
          <span>ROBOT UPTIME</span>
          <strong>-</strong>
        </div>
        <div className="header-stat header-clock">
          <span>
            {now.toLocaleDateString(undefined, {
              weekday: "short",
              month: "short",
              day: "2-digit",
              year: "numeric",
            })}
          </span>
          <strong>
            {now.toLocaleTimeString(undefined, {
              hour: "2-digit",
              minute: "2-digit",
              second: "2-digit",
              hour12: false,
            })}
          </strong>
        </div>
        <div className="last-packet">
          <span>LAST PACKET</span>
          <strong>{formatAge(lastPacketAt, now.getTime())}</strong>
        </div>
      </div>
    </header>
  );
}

function ManualControlPage({
  telemetry,
}: {
  telemetry: ReturnType<typeof useRobotTelemetry>["telemetry"];
}) {
  const connected = telemetry?.hardware.ps4Connected;
  return (
    <div className="single-page-grid">
      <Panel
        title="Controller input"
        subtitle="PS4 receiver status from firmware telemetry"
        icon="gamepad"
        className="control-notice-panel"
      >
        <div className="control-status-row">
          <span className="control-status-icon">
            <Icon name="gamepad" size={28} />
          </span>
          <div>
            <span>PS4 controller</span>
            <strong>
              {connected === true
                ? "Connected"
                : connected === false
                  ? "Disconnected"
                  : "-"}
            </strong>
          </div>
        </div>
        <div className="readonly-banner">
          <span className="readonly-lock">◎</span>
          <div>
            <strong>This dashboard is read-only</strong>
            <p>
              Drive commands remain on the physical controller. No motor control
              endpoint is exposed here.
            </p>
          </div>
        </div>
        <div
          className="read-only-controls"
          aria-label="Controls are unavailable in this dashboard"
        >
          <span>FORWARD</span>
          <div className="control-pad">
            <i />
            <i />
            <i />
            <i />
            <b />
          </div>
          <span>LEFT · RIGHT · REVERSE</span>
        </div>
      </Panel>
      <MotionCard telemetry={telemetry} />
    </div>
  );
}

function TelemetryPage({
  telemetry,
  history,
  connection,
}: {
  telemetry: ReturnType<typeof useRobotTelemetry>["telemetry"];
  history: ReturnType<typeof useRobotTelemetry>["history"];
  connection: ConnectionState;
}) {
  const command = telemetry?.command;
  return (
    <div className="single-page-grid telemetry-page-grid">
      <TelemetryCard telemetry={telemetry} />
      <Panel
        title="PS4 command"
        subtitle="Requested velocity · only when the receiver is live"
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
        telemetry={telemetry}
        history={history}
        stale={connection !== "connected" && history.length > 0}
      />
    </div>
  );
}

function SensorsPage({
  telemetry,
  connection,
  endpoint,
}: {
  telemetry: ReturnType<typeof useRobotTelemetry>["telemetry"];
  connection: ConnectionState;
  endpoint: string;
}) {
  const gyro = telemetry?.gyro;
  return (
    <div className="single-page-grid sensor-page-grid">
      <StatusCards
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
    </div>
  );
}

function OdometryPage({
  telemetry,
}: {
  telemetry: ReturnType<typeof useRobotTelemetry>["telemetry"];
}) {
  const pose = telemetry?.pose ?? null;
  return (
    <div className="single-page-grid odometry-page-grid">
      <Panel
        title="World pose"
        subtitle="The plot stays empty until odometry reports a valid pose."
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
                {telemetry?.source === "ros2"
                  ? "ROS transform"
                  : "firmware sample"}
              </small>
            </div>
          </div>
        </div>
      </Panel>
      <TelemetryCard telemetry={telemetry} />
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
  telemetry,
  connection,
  endpoint,
  history,
}: {
  page: PageKey;
  telemetry: ReturnType<typeof useRobotTelemetry>["telemetry"];
  connection: ConnectionState;
  endpoint: string;
  history: ReturnType<typeof useRobotTelemetry>["history"];
}) {
  switch (page) {
    case "overview":
      return (
        <>
          <StatusCards
            telemetry={telemetry}
            connection={connection}
            endpoint={endpoint}
          />
          <div className="overview-grid">
            <MotionCard telemetry={telemetry} />
            <TelemetryCard telemetry={telemetry} />
            <OdometryCard telemetry={telemetry} />
            <MotorDutyCard telemetry={telemetry} />
            <EncoderCard telemetry={telemetry} />
            <SpeedTrendCard
              telemetry={telemetry}
              history={history}
              stale={connection !== "connected" && history.length > 0}
            />
            <DiagnosticsCard telemetry={telemetry} connection={connection} />
          </div>
        </>
      );
    case "control":
      return <ManualControlPage telemetry={telemetry} />;
    case "telemetry":
      return (
        <TelemetryPage
          telemetry={telemetry}
          history={history}
          connection={connection}
        />
      );
    case "sensors":
      return (
        <SensorsPage
          telemetry={telemetry}
          connection={connection}
          endpoint={endpoint}
        />
      );
    case "odometry":
      return <OdometryPage telemetry={telemetry} />;
    case "diagnostics":
      return <DiagnosticsCard telemetry={telemetry} connection={connection} />;
    case "settings":
      return <SettingsPage source={telemetry?.source ?? "esp32"} />;
  }
}

export default function App() {
  const telemetryState = useRobotTelemetry();
  const [page, setPage] = useState<PageKey>("overview");
  const [menuOpen, setMenuOpen] = useState(false);
  const copy = PAGE_COPY[page];
  const endpoint = endpointHost();

  return (
    <div className="app-shell">
      <Sidebar
        active={page}
        onSelect={setPage}
        open={menuOpen}
        onClose={() => setMenuOpen(false)}
      />
      <main className="main-column">
        <Header
          page={page}
          connection={telemetryState.connection}
          source={telemetryState.source}
          lastPacketAt={telemetryState.lastPacketAt}
          onMenu={() => setMenuOpen(true)}
        />
        <div className="content-area">
          <div className="content-intro">
            <div>
              <span className="page-eyebrow">
                MECANUM AGV ·{" "}
                {telemetryState.source === "ros2"
                  ? "ROS 2 SESSION"
                  : "LOCAL TELEMETRY"}
              </span>
              <h2>{copy.title}</h2>
              <p>{copy.description}</p>
            </div>
            <div
              className={`snapshot-badge ${telemetryState.connection === "connected" ? "is-live" : ""}`}
            >
              <span className="snapshot-light" />
              <span>
                {telemetryState.connection === "connected"
                  ? "Live snapshot"
                  : connectionLabel(telemetryState.connection)}
              </span>
            </div>
          </div>
          {telemetryState.error &&
            telemetryState.connection !== "connecting" && (
              <div className="connection-notice" role="status">
                <Icon
                  name={
                    telemetryState.connection === "connected" ? "info" : "alert"
                  }
                  size={17}
                />
                <span>
                  {telemetryState.connection === "stale"
                    ? "Robot data is stale. Current values are cleared until a fresh packet arrives."
                    : telemetryState.error}
                </span>
              </div>
            )}
          <PageContent
            page={page}
            telemetry={telemetryState.telemetry}
            connection={telemetryState.connection}
            endpoint={endpoint}
            history={telemetryState.history}
          />
          <footer className="app-footer">
            <span>ORC K2 · Mecanum mobile platform</span>
            <span>
              <i /> Read-only telemetry · Local connection
            </span>
          </footer>
        </div>
      </main>
    </div>
  );
}

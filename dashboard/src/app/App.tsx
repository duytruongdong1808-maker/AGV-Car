import { useState } from "react";
import { GestureControlPanel } from "../components/GestureControlPanel";
import { useRobotTelemetry } from "../hooks/useRobotTelemetry";
import { NoticeStack } from "../layout/NoticeStack";
import { Sidebar } from "../layout/Sidebar";
import { StatusBar } from "../layout/StatusBar";
import { buildHealthPanel } from "../lib/healthPanel";
import { buildOperatorStatus } from "../lib/operatorStatus";
import { HardwarePage } from "../pages/HardwarePage";
import { LidarPage } from "../pages/LidarPage";
import { OverviewPage } from "../pages/OverviewPage";
import { SettingsPage } from "../pages/SettingsPage";
import { TelemetryPage } from "../pages/TelemetryPage";
import type { PageProps } from "../pages/types";
import { navItem, type PageKey } from "./navigation";
import { useTheme } from "./useTheme";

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

function PageContent({ page, ...props }: PageProps & { page: PageKey }) {
  switch (page) {
    case "overview":
      return <OverviewPage {...props} />;
    case "control":
      return (
        <GestureControlPanel
          source={props.source}
          telemetry={props.telemetry}
          connection={props.connection}
        />
      );
    case "telemetry":
      return <TelemetryPage {...props} />;
    case "hardware":
      return <HardwarePage {...props} />;
    case "settings":
      return <SettingsPage source={props.source} />;
    case "lidar":
      // The LiDAR workspace is mounted separately so it survives tab changes.
      return null;
  }
}

export default function App() {
  const telemetryState = useRobotTelemetry();
  const { theme, effectiveTheme, cycleTheme } = useTheme();
  const [page, setPage] = useState<PageKey>("overview");
  const [lidarVisited, setLidarVisited] = useState(false);
  const [menuOpen, setMenuOpen] = useState(false);
  const endpoint = endpointHost();
  const lidarPage = page === "lidar";
  const operatorStatus = buildOperatorStatus({
    connection: telemetryState.connection,
    source: telemetryState.source,
    endpoint,
    telemetry: telemetryState.telemetry,
    lastPacketAt: telemetryState.lastPacketAt,
    now: Date.now(),
  });
  const health = buildHealthPanel({
    status: operatorStatus,
    telemetry: telemetryState.telemetry,
    connection: telemetryState.connection,
    source: telemetryState.source,
  });

  const selectPage = (next: PageKey) => {
    if (next === "lidar") setLidarVisited(true);
    setPage(next);
  };

  return (
    <div className="app-shell">
      <a className="skip-link" href="#page-content">
        Skip to main content
      </a>
      <Sidebar
        active={page}
        source={telemetryState.source}
        endpoint={endpoint}
        onSelect={selectPage}
        open={menuOpen}
        onClose={() => setMenuOpen(false)}
      />
      <main className="main-column">
        <StatusBar
          page={navItem(page)}
          health={health}
          lidarPage={lidarPage}
          theme={theme}
          menuOpen={menuOpen}
          onMenu={() => setMenuOpen(true)}
          onThemeCycle={cycleTheme}
          onShowOverview={() => selectPage("overview")}
        />
        <div className="content-area" id="page-content">
          <NoticeStack
            lidarPage={lidarPage}
            lidarVisited={lidarVisited}
            connection={telemetryState.connection}
            error={telemetryState.error}
            onReturnToLidar={() => selectPage("lidar")}
          />
          <LidarPage active={lidarPage} visited={lidarVisited} />
          <PageContent
            page={page}
            source={telemetryState.source}
            telemetry={telemetryState.telemetry}
            connection={telemetryState.connection}
            endpoint={endpoint}
            history={telemetryState.history}
            health={health}
            theme={effectiveTheme}
          />
        </div>
      </main>
    </div>
  );
}

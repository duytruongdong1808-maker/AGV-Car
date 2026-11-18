import { useState } from "react";
import { useLidarSummary } from "../hooks/useLidarSummary";
import { useRobotTelemetry } from "../hooks/useRobotTelemetry";
import { NoticeStack } from "../layout/NoticeStack";
import { Sidebar } from "../layout/Sidebar";
import { StatusBar } from "../layout/StatusBar";
import { buildHealthPanel } from "../lib/healthPanel";
import { buildOperatorStatus } from "../lib/operatorStatus";
import { DetailsPage } from "../pages/DetailsPage";
import { LidarPage } from "../pages/LidarPage";
import { OverviewPage } from "../pages/OverviewPage";
import { RosLidarPage } from "../pages/RosLidarPage";
import { SettingsPage } from "../pages/SettingsPage";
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
    case "details":
      return <DetailsPage {...props} />;
    case "settings":
      return <SettingsPage source={props.source} />;
    case "lidar":
      // The USB radar workspace is mounted separately so it survives tab
      // changes; a ROS session shows its own scans instead.
      return props.source === "ros2" ? <RosLidarPage {...props} /> : null;
  }
}

export default function App() {
  const telemetryState = useRobotTelemetry();
  const lidar = useLidarSummary(telemetryState.source === "esp32");
  const { theme, effectiveTheme, cycleTheme } = useTheme();
  const [page, setPage] = useState<PageKey>("overview");
  const [lidarVisited, setLidarVisited] = useState(false);
  const [menuOpen, setMenuOpen] = useState(false);
  const endpoint = endpointHost();
  // Only a bench (ESP32) session may open the USB radar; in ROS the radar
  // bridge in WSL owns the firmware scan stream.
  const usbRadar = telemetryState.source === "esp32";
  const lidarPage = page === "lidar" && usbRadar;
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
    hardware: telemetryState.hardware,
    mode: telemetryState.mode,
    connection: telemetryState.connection,
    source: telemetryState.source,
    lidar,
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
            lidarVisited={lidarVisited && usbRadar}
            connection={telemetryState.connection}
            error={telemetryState.error}
            onReturnToLidar={() => selectPage("lidar")}
          />
          <LidarPage active={lidarPage} visited={lidarVisited && usbRadar} />
          <PageContent
            page={page}
            source={telemetryState.source}
            telemetry={telemetryState.telemetry}
            hardware={telemetryState.hardware}
            mode={telemetryState.mode}
            connection={telemetryState.connection}
            endpoint={endpoint}
            history={telemetryState.history}
            health={health}
            theme={effectiveTheme}
            lidarMotor={telemetryState.lidarMotor}
            onLidarMotor={telemetryState.sendLidarMotor}
            onSaveMap={telemetryState.saveMap}
          />
        </div>
      </main>
    </div>
  );
}

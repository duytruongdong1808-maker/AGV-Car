import { useLayoutEffect, useRef, useState } from "react";
import { MISSING_GATEWAY_URL, useRobotTelemetry } from "../hooks/useRobotTelemetry";
import { NoticeStack } from "../layout/NoticeStack";
import { Sidebar } from "../layout/Sidebar";
import { StatusBar } from "../layout/StatusBar";
import { buildHealthPanel } from "../lib/healthPanel";
import { buildOperatorStatus } from "../lib/operatorStatus";
import { DetailsPage } from "../pages/DetailsPage";
import { MapPage } from "../pages/MapPage";
import { OverviewPage } from "../pages/OverviewPage";
import { RosLidarPage } from "../pages/RosLidarPage";
import { SettingsPage } from "../pages/SettingsPage";
import type { PageProps } from "../pages/types";
import { navItem, type PageKey } from "./navigation";
import { useTheme } from "./useTheme";

function PageContent({ page, ...props }: PageProps & { page: PageKey }) {
  switch (page) {
    case "overview":
      return <OverviewPage {...props} />;
    case "map":
      return <MapPage {...props} />;
    case "details":
      return <DetailsPage {...props} />;
    case "settings":
      return <SettingsPage />;
    case "lidar":
      return <RosLidarPage {...props} />;
  }
}

export default function App() {
  const telemetryState = useRobotTelemetry();
  const { theme, effectiveTheme, cycleTheme } = useTheme();
  const [page, setPage] = useState<PageKey>("overview");
  const [menuOpen, setMenuOpen] = useState(false);
  const shell = useRef<HTMLDivElement>(null);
  const hasDriveWorkspace =
    page === "map" &&
    telemetryState.source === "ros2" &&
    telemetryState.mode === "robot";

  useLayoutEffect(() => {
    const app = shell.current;
    if (!app || !hasDriveWorkspace) return;
    const workspace = app.querySelector(".map-workspace");
    const safety = workspace?.querySelector(".drive-safety");
    if (!workspace || !safety) return;

    const dockDrawer = () => {
      const bottom = Math.ceil(safety.getBoundingClientRect().bottom);
      app.style.setProperty("--map-drawer-top", bottom + "px");
    };
    dockDrawer();

    // The workspace resizes when the notice stack above it changes.
    const observer = new ResizeObserver(dockDrawer);
    observer.observe(workspace);
    observer.observe(safety);
    window.addEventListener("scroll", dockDrawer, { passive: true });
    return () => {
      observer.disconnect();
      window.removeEventListener("scroll", dockDrawer);
      app.style.removeProperty("--map-drawer-top");
    };
  }, [hasDriveWorkspace]);
  const endpoint = "ROS 2 gateway - 127.0.0.1";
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
  });

  const selectPage = (next: PageKey) => {
    setPage(next);
  };

  if (telemetryState.error === MISSING_GATEWAY_URL) {
    return <div role="status">{MISSING_GATEWAY_URL}</div>;
  }

  return (
    <div className="app-shell" ref={shell}>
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
          lidarPage={false}
          theme={theme}
          menuOpen={menuOpen}
          onMenu={() => setMenuOpen(true)}
          onThemeCycle={cycleTheme}
          onShowOverview={() => selectPage("overview")}
        />
        <div className="content-area" id="page-content">
          <NoticeStack
            connection={telemetryState.connection}
            error={telemetryState.error}
          />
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
            mapManager={telemetryState.mapManager}
            onLoadMap={telemetryState.loadMap}
            onPreviewMap={telemetryState.previewMap}
            onExtendMap={telemetryState.extendMap}
            onSetInitialPose={telemetryState.setInitialPose}
            driveState={telemetryState.driveState}
            explorationState={telemetryState.explorationState}
            operatorSession={telemetryState.operatorSession ?? null}
            onDriveCommand={telemetryState.sendDriveCommand}
            onOpenMap={() => selectPage("map")}
          />
        </div>
      </main>
    </div>
  );
}

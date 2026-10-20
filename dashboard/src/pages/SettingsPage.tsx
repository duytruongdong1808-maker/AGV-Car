import { DataList, DataRow, Panel } from "../components/ui";
import type { DataSource } from "../types/telemetry";

export function SettingsPage({ source }: { source: DataSource }) {
  const endpoint =
    source === "ros2"
      ? "127.0.0.1:8765 · private ROS gateway session"
      : __ROBOT_BASE_URL__;
  return (
    <div className="page settings-page">
      <Panel
        title="Robot endpoint"
        subtitle="Local development connection"
        icon="server"
      >
        <div className="setting-field">
          <span className="section-label">Configured target</span>
          <code>{endpoint}</code>
          <p className="panel-footnote">
            {source === "ros2"
              ? "The session token is supplied by the gateway in this page's URL."
              : "The Vite development server proxies /api/robot/status to this target."}
          </p>
        </div>
        <div className="setting-field">
          <span className="section-label">dashboard/.env.local</span>
          <code>VITE_ROBOT_BASE_URL=http://192.168.x.x</code>
          <p className="panel-footnote">
            Change the hostname or address, then restart the local dashboard.
            The default is http://orc-k2.local.
          </p>
        </div>
      </Panel>
      <Panel title="Polling" subtitle="Telemetry service limits" icon="clock">
        <DataList>
          <DataRow label="Polling interval" value="400 ms" />
          <DataRow label="Request timeout" value="1,200 ms" />
          <DataRow label="Stale data policy" value="Clear current values" />
          <DataRow label="Trend history" value="90 valid samples" />
        </DataList>
        <p className="panel-footnote">
          Only completed, valid odometry samples enter the trend history.
        </p>
      </Panel>
    </div>
  );
}

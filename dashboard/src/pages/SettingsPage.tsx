import { DataList, DataRow, Panel } from "../components/ui";

export function SettingsPage() {
  return (
    <div className="page settings-page">
      <Panel title="Robot endpoint" subtitle="Private ROS gateway session" icon="server">
        <div className="setting-field">
          <span className="section-label">Configured target</span>
          <code>127.0.0.1:8765 - private ROS gateway session</code>
          <p className="panel-footnote">The session token is supplied by the gateway in this page's URL.</p>
        </div>
      </Panel>
      <Panel title="Telemetry" subtitle="Gateway session" icon="clock">
        <DataList>
          <DataRow label="Stale data policy" value="Clear current values" />
          <DataRow label="Trend history" value="90 valid samples" />
        </DataList>
      </Panel>
    </div>
  );
}

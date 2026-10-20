import type { DataSource, TrendSample } from "../../types/telemetry";
import { SpeedTrend } from "../RobotVisuals";
import { Panel } from "../ui";

export function SpeedTrendCard({
  source,
  history,
  stale,
}: {
  source: DataSource;
  history: TrendSample[];
  stale: boolean;
}) {
  return (
    <Panel
      title="Speed trend"
      subtitle={
        source === "ros2"
          ? "Recent ROS odometry samples"
          : "Recent valid odometry samples"
      }
      icon="telemetry"
      className="trend-panel"
      action={<span className="tag">90-sample window</span>}
    >
      <div className="legend">
        <span className="series-1">
          <i />
          vx <small>m/s</small>
        </span>
        <span className="series-2">
          <i />
          vy <small>m/s</small>
        </span>
        <span className="series-3">
          <i />
          wz <small>rad/s</small>
        </span>
      </div>
      <SpeedTrend history={history} stale={stale} />
      {stale && (
        <p className="panel-footnote">
          Showing the last valid samples received before the connection changed.
        </p>
      )}
    </Panel>
  );
}

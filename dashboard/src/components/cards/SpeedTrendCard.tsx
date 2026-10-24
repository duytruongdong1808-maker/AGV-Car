import { formatAge } from "../../lib/format";
import { trendStaleReason } from "../../lib/telemetryFreshness";
import type {
  ConnectionState,
  DataSource,
  RobotTelemetry,
  TrendSample,
} from "../../types/telemetry";
import { SpeedTrend } from "../RobotVisuals";
import { Panel } from "../ui";

export function SpeedTrendCard({
  source,
  history,
  connection,
  telemetry,
  now = Date.now(),
}: {
  source: DataSource;
  history: TrendSample[];
  connection: ConnectionState;
  telemetry: RobotTelemetry | null;
  now?: number;
}) {
  const staleReason = trendStaleReason(connection, telemetry, history);
  const lastSampleAt = history.at(-1)?.time ?? null;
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
      <SpeedTrend history={history} stale={staleReason !== null} />
      {staleReason && (
        <p className="panel-footnote" role="status">
          Not live: {staleReason}. Last valid sample{" "}
          {formatAge(lastSampleAt, now).toLowerCase()}.
        </p>
      )}
    </Panel>
  );
}

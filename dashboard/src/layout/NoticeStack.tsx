import { Icon } from "../components/Icon";
import type { ConnectionState } from "../types/telemetry";

export function NoticeStack({
  lidarPage,
  lidarVisited,
  connection,
  error,
  onReturnToLidar,
}: {
  lidarPage: boolean;
  lidarVisited: boolean;
  connection: ConnectionState;
  error: string | null;
  onReturnToLidar: () => void;
}) {
  const showError = !lidarPage && error && connection !== "connecting";
  const showLidar = lidarVisited && !lidarPage;
  if (!showError && !showLidar) return null;

  return (
    <div className="notice-stack">
      {showError && (
        <div
          className={`notice ${connection === "disconnected" ? "tone-bad" : connection === "stale" ? "tone-warn" : "tone-info"}`}
          role="status"
        >
          <Icon
            name={connection === "connected" ? "info" : "alert"}
            size={15}
          />
          <span>
            {connection === "stale"
              ? `${error ?? "Robot data is stale"}. Live values are cleared until a valid snapshot arrives.`
              : error}
          </span>
        </div>
      )}
      {showLidar && (
        <div className="notice tone-warn lidar-background-notice" role="status">
          <Icon name="lidar" size={15} />
          <span>The LiDAR session stays open while you switch tabs.</span>
          <button type="button" onClick={onReturnToLidar}>
            Return to radar / Stop motor
          </button>
        </div>
      )}
    </div>
  );
}

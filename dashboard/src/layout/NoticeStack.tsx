import { Icon } from "../components/Icon";
import type { ConnectionState } from "../types/telemetry";

export function NoticeStack({ connection, error }: {
  connection: ConnectionState;
  error: string | null;
}) {
  if (!error || connection === "connecting") return null;
  return (
    <div className="notice-stack">
      <div className={`notice ${connection === "disconnected" ? "tone-bad" : connection === "stale" ? "tone-warn" : "tone-info"}`} role="status">
        <Icon name={connection === "connected" ? "info" : "alert"} size={15} />
        <span>{connection === "stale" ? `${error}. Live values are cleared until a valid snapshot arrives.` : error}</span>
      </div>
    </div>
  );
}

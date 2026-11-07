import {
  CommandCard,
  PoseDetailCard,
  SpeedTrendCard,
  TelemetryCard,
} from "../components/cards";
import type { PageProps } from "./types";

export function TelemetryPage({
  source,
  telemetry,
  connection,
  history,
}: PageProps) {
  return (
    <div className="page telemetry-page">
      <div className="telemetry-readings">
        <TelemetryCard source={source} telemetry={telemetry} />
        <CommandCard source={source} telemetry={telemetry} />
      </div>
      <SpeedTrendCard
        source={source}
        history={history}
        connection={connection}
        telemetry={telemetry}
      />
      <PoseDetailCard source={source} telemetry={telemetry} />
    </div>
  );
}

import {
  DiagnosticsCard,
  MapLocationCard,
  MotionCard,
  SpeedTrendCard,
  StatusCards,
  TelemetryCard,
} from "../components/cards";
import type { PageProps } from "./types";

export function OverviewPage({
  source,
  telemetry,
  connection,
  endpoint,
  history,
  theme,
}: PageProps) {
  return (
    <div className="page overview-page">
      <StatusCards
        source={source}
        telemetry={telemetry}
        connection={connection}
        endpoint={endpoint}
      />
      <div className="overview-main">
        <MapLocationCard
          source={source}
          telemetry={telemetry}
          connection={connection}
          theme={theme}
        />
        <MotionCard source={source} telemetry={telemetry} />
      </div>
      <div className="overview-secondary">
        <TelemetryCard source={source} telemetry={telemetry} />
        <SpeedTrendCard
          source={source}
          history={history}
          stale={connection !== "connected" && history.length > 0}
        />
        <DiagnosticsCard
          source={source}
          telemetry={telemetry}
          connection={connection}
        />
      </div>
    </div>
  );
}

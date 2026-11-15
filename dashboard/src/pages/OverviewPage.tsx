import { MapLocationCard } from "../components/cards";
import { HealthPanel } from "../components/HealthPanel";
import { MotionStrip } from "../components/MotionStrip";
import type { PageProps } from "./types";

export function OverviewPage({
  source,
  telemetry,
  connection,
  theme,
  health,
}: PageProps) {
  return (
    <div className="page overview-page">
      <HealthPanel health={health} />
      <div className="overview-drive">
        <MapLocationCard
          source={source}
          telemetry={telemetry}
          connection={connection}
          theme={theme}
        />
        <MotionStrip source={source} telemetry={telemetry} />
      </div>
    </div>
  );
}

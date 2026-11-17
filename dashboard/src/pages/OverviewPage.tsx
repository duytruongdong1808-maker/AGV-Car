import { MapLocationCard } from "../components/cards";
import { MotionStrip } from "../components/MotionStrip";
import { RobotTwinPanel } from "../components/RobotTwinPanel";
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
      <RobotTwinPanel health={health} source={source} />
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

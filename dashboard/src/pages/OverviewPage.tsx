import { DriveStatusLine } from "../components/DriveStatusLine";
import { MotionStrip } from "../components/MotionStrip";
import { RobotTwinPanel } from "../components/RobotTwinPanel";
import type { PageProps } from "./types";

export function OverviewPage({
  source,
  telemetry,
  mode,
  health,
  driveState,
  onOpenMap,
}: PageProps) {
  return (
    <div className="page overview-page">
      <RobotTwinPanel health={health} source={source} />
      <div className="overview-summary">
        {source === "ros2" && mode === "robot" && (
          <DriveStatusLine
            driveState={driveState ?? null}
            onOpenMap={onOpenMap}
          />
        )}
        <MotionStrip source={source} telemetry={telemetry} />
      </div>
    </div>
  );
}

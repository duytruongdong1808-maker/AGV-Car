import { MapLocationCard } from "../components/cards";
import { LidarMotorControl } from "../components/LidarMotorControl";
import { MotionStrip } from "../components/MotionStrip";
import { RobotTwinPanel } from "../components/RobotTwinPanel";
import { SaveMapButton } from "../components/SaveMapButton";
import type { PageProps } from "./types";

export function OverviewPage({
  source,
  telemetry,
  mode,
  connection,
  theme,
  health,
  lidarMotor,
  onLidarMotor,
  onSaveMap,
}: PageProps) {
  return (
    <div className="page overview-page">
      <RobotTwinPanel health={health} source={source} />
      <div className="overview-drive">
        {source === "ros2" && lidarMotor && onLidarMotor && (
          <LidarMotorControl state={lidarMotor} onCommand={onLidarMotor} />
        )}
        {source === "ros2" && mode === "robot" && onSaveMap && (
          <SaveMapButton onSaveMap={onSaveMap} />
        )}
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

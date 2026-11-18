import { MapLocationCard } from "../components/cards";
import { DrivePanel } from "../components/DrivePanel";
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
  driveState,
  onDriveCommand,
}: PageProps) {
  const mapProps = { source, telemetry, connection, theme };
  const robotMode = source === "ros2" && mode === "robot";
  return (
    <div className={`page overview-page${robotMode ? " has-robot-drive" : ""}`}>
      <RobotTwinPanel health={health} source={source} />
      <div className="overview-drive">
        {source === "ros2" && lidarMotor && onLidarMotor && (
          <LidarMotorControl state={lidarMotor} onCommand={onLidarMotor} />
        )}
        {robotMode && onSaveMap && (
          <SaveMapButton onSaveMap={onSaveMap} />
        )}
        {robotMode && onDriveCommand ? (
          <DrivePanel
            driveState={driveState ?? null}
            onCommand={onDriveCommand}
            mapProps={mapProps}
          />
        ) : (
          <MapLocationCard {...mapProps} />
        )}
        <MotionStrip source={source} telemetry={telemetry} />
      </div>
    </div>
  );
}

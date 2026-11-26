import { DrivePanel } from "../components/DrivePanel";
import { LidarMotorControl } from "../components/LidarMotorControl";
import { SaveMapButton } from "../components/SaveMapButton";
import { MapLocationCard } from "../components/cards/MapLocationCard";
import type { PageProps } from "./types";

export function MapPage({
  source,
  telemetry,
  connection,
  theme,
  mode,
  driveState,
  onDriveCommand,
  lidarMotor,
  onLidarMotor,
  onSaveMap,
  explorationState,
}: PageProps) {
  const mapProps = { source, telemetry, connection, theme };

  return (
    <div className="page map-page">
      {source === "ros2" && onDriveCommand ? (
        <DrivePanel
          driveState={driveState ?? null}
          onCommand={onDriveCommand}
          mapProps={mapProps}
          sessionMode={mode}
          driveMode={telemetry?.driveMode ?? "manual"}
          explorationState={explorationState}
          tools={
            <>
              {mode === "robot" && lidarMotor && onLidarMotor && (
                <LidarMotorControl
                  state={lidarMotor}
                  onCommand={onLidarMotor}
                />
              )}
              {onSaveMap && (
                <SaveMapButton onSaveMap={onSaveMap} />
              )}
            </>
          }
        />
      ) : (
        <MapLocationCard {...mapProps} />
      )}
    </div>
  );
}

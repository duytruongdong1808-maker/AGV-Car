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
}: PageProps) {
  const mapProps = { source, telemetry, connection, theme };

  return (
    <div className="page map-page">
      {source === "ros2" && mode === "robot" && onDriveCommand ? (
        <DrivePanel
          driveState={driveState ?? null}
          onCommand={onDriveCommand}
          mapProps={mapProps}
          tools={
            <>
              {lidarMotor && onLidarMotor && (
                <LidarMotorControl
                  state={lidarMotor}
                  onCommand={onLidarMotor}
                />
              )}
              {onSaveMap && <SaveMapButton onSaveMap={onSaveMap} />}
            </>
          }
        />
      ) : (
        <MapLocationCard {...mapProps} />
      )}
    </div>
  );
}

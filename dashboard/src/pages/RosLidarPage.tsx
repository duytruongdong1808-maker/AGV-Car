import { MapLocationCard } from "../components/cards";
import { LidarMotorControl } from "../components/LidarMotorControl";
import type { PageProps } from "./types";

/**
 * In a ROS session the scan belongs to the ROS radar bridge, so this page
 * never opens the USB radar: doing so would take the firmware stream from ROS.
 */
export function RosLidarPage({
  source,
  telemetry,
  connection,
  theme,
  lidarMotor,
  onLidarMotor,
}: PageProps) {
  return (
    <div className="page">
      <p className="lidar-session-note">
        LiDAR scans come from ROS in this session and are drawn on the map
        below.
      </p>
      {lidarMotor && onLidarMotor && (
        <LidarMotorControl state={lidarMotor} onCommand={onLidarMotor} />
      )}
      <MapLocationCard
        source={source}
        telemetry={telemetry}
        connection={connection}
        theme={theme}
      />
    </div>
  );
}

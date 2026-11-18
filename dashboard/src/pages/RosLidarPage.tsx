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
        below. The USB radar is for bench sessions without ROS: open the
        dashboard at 127.0.0.1:5173 after stopping the ROS launch.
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

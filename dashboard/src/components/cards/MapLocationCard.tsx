import type { ReactNode } from "react";
import type {
  ConnectionState,
  DataSource,
  Pose,
  RobotTelemetry,
} from "../../types/telemetry";
import { PosePlot } from "../RobotVisuals";
import { RosMapCanvas } from "../RosMapCanvas";
import { Panel } from "../ui";

export function MapLocationCard({
  source,
  telemetry,
  connection,
  theme,
  home,
  goal,
  onPickGoal,
  goalControls,
}: {
  source: DataSource;
  telemetry: RobotTelemetry | null;
  connection: ConnectionState;
  theme: string;
  home?: Pose | null;
  goal?: Pose | null;
  onPickGoal?: (goal: Pose) => void;
  goalControls?: ReactNode;
}) {
  const live = connection === "connected";
  const pose = live ? (telemetry?.pose ?? null) : null;
  const ros = source === "ros2";
  return (
    <Panel
      title={ros ? "ROS occupancy map" : "Odometry position"}
      subtitle={
        ros
          ? "Occupied cells, map-frame LiDAR and robot pose"
          : "ESP32 odometry only · no ROS occupancy map is available"
      }
      icon={ros ? "sensors" : "odometry"}
      className="map-panel"
      action={
        <span className={`tag ${ros ? "tone-info" : ""}`}>
          {ros ? "ROS 2 · map frame" : "ESP32 · odom frame"}
        </span>
      }
    >
      {ros ? (
        <>
          {goalControls}
          <RosMapCanvas
            map={live ? (telemetry?.occupancyGrid ?? null) : null}
            pose={pose}
            lidarPoints={live ? (telemetry?.lidarPoints ?? null) : null}
            lidarStatus={live ? (telemetry?.lidarStatus ?? "missing") : "stale"}
            stale={!live}
            theme={theme}
            home={home}
            goal={goal}
            onPickGoal={onPickGoal}
          />
        </>
      ) : (
        <div className="odom-map-viewer">
          <PosePlot pose={pose} large />
          <p className="panel-footnote">
            {pose
              ? "Odometry position · X right, Y up · zero yaw points along +X"
              : "Live odometry position appears after a valid sample arrives."}
          </p>
        </div>
      )}
    </Panel>
  );
}

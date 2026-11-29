import type { EffectiveTheme } from "../app/useTheme";
import type { HealthPanelModel } from "../lib/healthPanel";
import type { DriveCommand, DriveState } from "../lib/robotDrive";
import type { ExplorationState } from "../lib/exploration";
import type {
  InitialPoseEstimate,
  MapAlignmentPose,
  MapManagerState,
} from "../lib/mapManager";
import type { LidarMotorAction, LidarMotorState } from "../lib/lidarMotor";
import type {
  ConnectionState,
  DataSource,
  RobotTelemetry,
  RosSessionMode,
  OperatorSessionState,
  TrendSample,
} from "../types/telemetry";

/** Shared live inputs every telemetry-driven page receives. */
export interface PageProps {
  source: DataSource;
  telemetry: RobotTelemetry | null;
  hardware?: RobotTelemetry | null;
  mode?: RosSessionMode;
  connection: ConnectionState;
  endpoint: string;
  history: TrendSample[];
  theme: EffectiveTheme;
  health: HealthPanelModel;
  /** ROS sessions only: LiDAR motor state and its start/stop command. */
  lidarMotor?: LidarMotorState | null;
  onLidarMotor?: (action: LidarMotorAction) => Promise<string | null>;
  onSaveMap?: () => Promise<string | null>;
  mapManager?: MapManagerState | null;
  onLoadMap?: (name: string) => Promise<string | null>;
  onPreviewMap?: (name: string) => Promise<string | null>;
  onExtendMap?: (
    name: string,
    mapId: string,
    pose: MapAlignmentPose,
  ) => Promise<string | null>;
  onSetInitialPose?: (pose: InitialPoseEstimate) => Promise<string | null>;
  driveState?: DriveState | null;
  explorationState?: ExplorationState | null;
  operatorSession?: OperatorSessionState | null;
  onOpenMap?: () => void;
  onDriveCommand?: (command: DriveCommand) => Promise<string | null>;
}

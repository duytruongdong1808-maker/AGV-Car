export type DataSource = "esp32" | "ros2";

export interface Velocity {
  vx: number;
  vy: number;
  wz: number;
}

export interface Pose {
  x: number;
  y: number;
  yaw: number;
}

export interface Point2D {
  x: number;
  y: number;
}

export interface OccupancyGrid {
  width: number;
  height: number;
  resolution: number;
  origin: Pose;
  data: number[];
}

export type RosDataStatus =
  "ready" | "missing" | "invalid" | "stale" | "unsupported";

export interface HardwareState {
  motorDriver: boolean | null;
  motorDriverIoOk: boolean | null;
  ps4ReceiverReady: boolean | null;
  ps4Connected: boolean | null;
  imuReady: boolean | null;
  gyroSampleValid: boolean | null;
  heartbeatAlive: boolean | null;
}

export interface GestureDriveState {
  available: boolean | null;
  mode: "ps4" | "camera" | null;
  armed: boolean | null;
  fingerCount: number | null;
  vx: number | null;
  speedLimitMps: number | null;
  leaseMs: number | null;
}

export interface ActiveControlState {
  source: "ps4" | "gesture" | "none" | null;
  vx: number | null;
}

export interface RosHealth {
  ros: boolean | null;
  controller: boolean | null;
  odometry: boolean | null;
  lidar: boolean | null;
  localization: boolean | null;
  amcl: boolean | null;
}

export interface RobotTelemetry {
  source: DataSource;
  receivedAt: number;
  mode: string | null;
  state: string | null;
  fault: string | null;
  stopReason: string | null;
  driveCalibrationReady: boolean | null;
  odometryCalibrationReady: boolean | null;
  batteryV: number | null;
  velocity: Velocity | null;
  command: Velocity | null;
  pose: Pose | null;
  occupancyGrid: OccupancyGrid | null;
  lidarPoints: Point2D[] | null;
  mapStatus: RosDataStatus;
  lidarStatus: RosDataStatus;
  odometryStatus: string | null;
  hardware: HardwareState;
  gesture: GestureDriveState | null;
  activeControl: ActiveControlState | null;
  motorDuty: Array<number | null>;
  encoders: {
    e1Raw: number | null;
    e1Delta: number | null;
    e2Raw: number | null;
    e2Delta: number | null;
  };
  gyro: {
    rawRadps: number | null;
    calibratedRadps: number | null;
  };
  rosHealth: RosHealth;
  navigationState: string | null;
}

export interface TrendSample extends Velocity {
  time: number;
}

export type ConnectionState =
  "connecting" | "connected" | "disconnected" | "stale";

export interface TelemetryState {
  connection: ConnectionState;
  source: DataSource;
  telemetry: RobotTelemetry | null;
  history: TrendSample[];
  lastPacketAt: number | null;
  error: string | null;
}

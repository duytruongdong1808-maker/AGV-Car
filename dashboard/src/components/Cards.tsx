import type { CSSProperties, ReactNode } from "react";
import {
  describeMotionForSource as motionDescriptionForSource,
  formatInteger,
  formatValue,
  motionDisplayState,
} from "../lib/format";
import type {
  ConnectionState,
  DataSource,
  MemoryPoolResourceUsage,
  RobotTelemetry,
} from "../types/telemetry";
import { Icon, type IconName } from "./Icon";
import { RobotModel3D } from "./RobotModel3D";
import { PosePlot, SpeedTrend } from "./RobotVisuals";
import { RosMapCanvas } from "./RosMapCanvas";

interface PanelProps {
  title: string;
  subtitle?: string;
  icon?: IconName;
  className?: string;
  children: ReactNode;
  action?: ReactNode;
}

export function Panel({
  title,
  subtitle,
  icon,
  className = "",
  children,
  action,
}: PanelProps) {
  return (
    <section className={`panel ${className}`}>
      <div className="panel-heading">
        <div className="panel-title-wrap">
          {icon && (
            <span className="panel-icon">
              <Icon name={icon} size={19} />
            </span>
          )}
          <div>
            <h2>{title}</h2>
            {subtitle && <p>{subtitle}</p>}
          </div>
        </div>
        {action}
      </div>
      {children}
    </section>
  );
}

interface StatusCardProps {
  title: string;
  value: string;
  detail: string;
  icon: IconName;
  tint: string;
  tone?: "good" | "warn" | "bad" | "neutral";
}

function StatusCard({
  title,
  value,
  detail,
  icon,
  tint,
  tone = "neutral",
}: StatusCardProps) {
  return (
    <article className="status-card">
      <span className={`status-card-icon tint-${tint}`}>
        <Icon name={icon} size={21} />
      </span>
      <div className="status-card-copy">
        <span className="status-card-title">{title}</span>
        <strong className={`status-card-value tone-${tone}`}>{value}</strong>
        <span className="status-card-detail">{detail}</span>
      </div>
    </article>
  );
}

function pretty(value: string | null): string {
  if (!value) return "-";
  return value
    .replace(/[-_/]+/g, " ")
    .replace(/\b\w/g, (letter) => letter.toUpperCase());
}

function stateTone(telemetry: RobotTelemetry | null): StatusCardProps["tone"] {
  if (!telemetry?.state) return "neutral";
  if (telemetry.state === "driving" || telemetry.state === "ready")
    return "good";
  if (telemetry.state === "fault/disconnected") return "bad";
  return "warn";
}

export function StatusCards({
  source,
  telemetry,
  connection,
  endpoint,
}: {
  source: DataSource;
  telemetry: RobotTelemetry | null;
  connection: ConnectionState;
  endpoint: string;
}) {
  const connected = connection === "connected";
  const hardware = telemetry?.hardware;
  const controllerValue =
    source === "esp32"
      ? hardware?.ps4Connected === true
        ? "Connected"
        : hardware?.ps4ReceiverReady === true
          ? "No input"
          : hardware?.ps4ReceiverReady === false
            ? "Unavailable"
            : "-"
      : "-";
  const controllerDetail =
    source === "esp32"
      ? hardware?.ps4ReceiverReady === true
        ? "Receiver ready"
        : hardware?.ps4ReceiverReady === false
          ? "Receiver unavailable"
          : "-"
      : source === "ros2"
        ? "Not in ROS telemetry"
        : "-";
  const imuValue =
    hardware?.imuReady === true
      ? "Ready"
      : hardware?.imuReady === false
        ? "Unavailable"
        : "-";
  const imuDetail =
    hardware?.gyroSampleValid === true
      ? "Gyro sample valid"
      : hardware?.gyroSampleValid === false
        ? "No valid sample"
        : "-";
  const driverValue =
    hardware?.motorDriver === true
      ? "Online"
      : hardware?.motorDriver === false
        ? "Offline"
        : "-";
  const driverDetail =
    telemetry?.fault === "none"
      ? "No driver fault"
      : telemetry?.fault
        ? `Fault · ${pretty(telemetry.fault)}`
        : driverValue === "Online"
          ? "Driver ready"
          : "-";
  const motion = telemetry?.command ?? telemetry?.velocity ?? null;
  const motionType = telemetry?.command ? "commanded" : "measured";
  const motionLabel = motionDescriptionForSource(motion, source, motionType);
  const robotDetail =
    source === "ros2"
      ? telemetry?.mode
        ? `ROS 2 · ${pretty(telemetry.mode)}`
        : "ROS 2 telemetry"
      : telemetry?.command
        ? `PS4 command · ${motionDescriptionForSource(telemetry.command, source, "commanded")}`
        : telemetry?.velocity
          ? `Measured · ${motionDescriptionForSource(telemetry.velocity, source, "measured")}`
          : telemetry?.stopReason
            ? pretty(telemetry.stopReason)
            : "-";

  return (
    <div className="status-grid">
      <StatusCard
        title="Robot state"
        value={telemetry?.state ? pretty(telemetry.state) : "-"}
        detail={robotDetail}
        icon="robot"
        tint="mint"
        tone={stateTone(telemetry)}
      />
      <StatusCard
        title="Battery"
        value={
          telemetry?.batteryV === null || telemetry?.batteryV === undefined
            ? "-"
            : `${formatValue(telemetry.batteryV, { digits: 2 })} V`
        }
        detail={
          telemetry?.batteryV === null || telemetry?.batteryV === undefined
            ? "Voltage unavailable"
            : "Measured voltage"
        }
        icon="battery"
        tint="mint"
        tone={
          telemetry?.batteryV === null || telemetry?.batteryV === undefined
            ? "neutral"
            : "good"
        }
      />
      <StatusCard
        title={source === "ros2" ? "ROS gateway" : "Wi-Fi link"}
        value={
          connected
            ? "Connected"
            : connection === "connecting"
              ? "Connecting"
              : "Disconnected"
        }
        detail={source === "ros2" ? "Loopback session" : endpoint}
        icon={source === "ros2" ? "server" : "wifi"}
        tint="blue"
        tone={connected ? "good" : connection === "connecting" ? "warn" : "bad"}
      />
      <StatusCard
        title="PS4 controller"
        value={controllerValue}
        detail={controllerDetail}
        icon="gamepad"
        tint="blue"
        tone={
          controllerValue === "Connected"
            ? "good"
            : controllerValue === "Unavailable"
              ? "warn"
              : "neutral"
        }
      />
      <StatusCard
        title="IMU"
        value={imuValue}
        detail={imuDetail}
        icon="imu"
        tint="violet"
        tone={
          imuValue === "Ready"
            ? "good"
            : imuValue === "Unavailable"
              ? "warn"
              : "neutral"
        }
      />
      <StatusCard
        title="Motor driver"
        value={driverValue}
        detail={driverDetail}
        icon="motor"
        tint="slate"
        tone={
          driverValue === "Online"
            ? "good"
            : driverValue === "Offline"
              ? "bad"
              : "neutral"
        }
      />
      {motion && <span className="sr-only">Current motion: {motionLabel}</span>}
    </div>
  );
}

function ValueMetric({
  label,
  value,
  unit,
  color,
}: {
  label: string;
  value: number | null | undefined;
  unit: string;
  color: string;
}) {
  return (
    <div className={`value-metric metric-${color}`}>
      <span className="metric-label">{label}</span>
      <strong>{formatValue(value, { digits: 3 })}</strong>
      <span className="metric-unit">{unit}</span>
    </div>
  );
}

export function MotionCard({
  source,
  telemetry,
}: {
  source: DataSource;
  telemetry: RobotTelemetry | null;
}) {
  const motion = telemetry?.command ?? telemetry?.velocity ?? null;
  const motionType = telemetry?.command ? "commanded" : "measured";
  const motionState = motionDisplayState(motion, source, motionType);
  const label = motionState.label;
  const motionSource = telemetry?.command
    ? "Commanded · PS4 input"
    : telemetry?.velocity
      ? source === "ros2"
        ? "Measured · ROS odometry"
        : "Measured · ESP32 odometry"
      : source === "ros2"
        ? "Waiting for valid ROS motion data"
        : "Waiting for valid motion data";

  return (
    <Panel
      title="Motion direction"
      subtitle="Robot-frame axes · 0.01 display threshold"
      icon="robot"
      className="motion-panel"
    >
      <RobotModel3D motionState={motionState} motionSource={motionSource} />
      <div className="motion-summary">
        <span className="motion-summary-icon">
          <Icon name="activity" size={21} />
        </span>
        <div>
          <span className="motion-summary-label">Current motion</span>
          <strong>{label}</strong>
          <span className="motion-summary-source">{motionSource}</span>
        </div>
      </div>
    </Panel>
  );
}

export function MapLocationCard({
  source,
  telemetry,
  connection,
  theme,
}: {
  source: DataSource;
  telemetry: RobotTelemetry | null;
  connection: ConnectionState;
  theme: string;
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
        <span className={`map-source-tag ${ros ? "is-ros" : "is-esp32"}`}>
          {ros ? "ROS 2 · MAP FRAME" : "ESP32 · ODOMETRY"}
        </span>
      }
    >
      {ros ? (
        <RosMapCanvas
          map={live ? (telemetry?.occupancyGrid ?? null) : null}
          pose={pose}
          lidarPoints={live ? (telemetry?.lidarPoints ?? null) : null}
          lidarStatus={live ? (telemetry?.lidarStatus ?? "missing") : "stale"}
          stale={!live}
          theme={theme}
        />
      ) : (
        <div className="odom-map-viewer">
          <PosePlot pose={pose} large />
          <p>
            {pose
              ? "Odometry position · X right, Y up · zero yaw points along +X"
              : "Live odometry position appears after a valid sample arrives."}
          </p>
        </div>
      )}
    </Panel>
  );
}

export function TelemetryCard({
  source,
  telemetry,
}: {
  source: DataSource;
  telemetry: RobotTelemetry | null;
}) {
  const velocity = telemetry?.velocity ?? null;
  return (
    <Panel
      title="Telemetry"
      subtitle={
        source === "ros2"
          ? "ROS odometry · body velocity"
          : "Measured body velocity"
      }
      icon="activity"
      className="telemetry-panel"
    >
      <div className="metric-grid">
        <ValueMetric label="vx" value={velocity?.vx} unit="m/s" color="mint" />
        <ValueMetric label="vy" value={velocity?.vy} unit="m/s" color="blue" />
        <ValueMetric
          label="wz"
          value={velocity?.wz}
          unit="rad/s"
          color="violet"
        />
      </div>
      {!velocity && (
        <p className="panel-footnote">
          Values appear after a valid odometry sample.
        </p>
      )}
    </Panel>
  );
}

export function OdometryCard({
  source,
  telemetry,
}: {
  source: DataSource;
  telemetry: RobotTelemetry | null;
}) {
  const pose = telemetry?.pose ?? null;
  return (
    <Panel
      title="Odometry position"
      subtitle={
        source === "ros2"
          ? "Estimated pose · ROS map frame"
          : "Estimated pose · ESP32 odometry frame"
      }
      icon="odometry"
      className="odometry-panel"
    >
      <div className="odometry-content">
        <div className="pose-readings">
          <div>
            <span>X</span>
            <strong>{formatValue(pose?.x, { digits: 2 })}</strong>
            <small>m</small>
          </div>
          <div>
            <span>Y</span>
            <strong>{formatValue(pose?.y, { digits: 2 })}</strong>
            <small>m</small>
          </div>
          <div>
            <span>Yaw</span>
            <strong>
              {formatValue(pose ? (pose.yaw * 180) / Math.PI : null, {
                digits: 1,
              })}
            </strong>
            <small>°</small>
          </div>
          {source === "esp32" && (
            <span className="pose-validity">
              {pose ? "Valid" : pretty(telemetry?.odometryStatus ?? null)}
            </span>
          )}
        </div>
        <PosePlot pose={pose} />
      </div>
    </Panel>
  );
}

const WHEELS = ["FL", "FR", "RL", "RR"] as const;
const DUTY_COLORS = ["#3278eb", "#159a69", "#ef8b26", "#9256dd"];

export function MotorDutyCard({
  telemetry,
}: {
  telemetry: RobotTelemetry | null;
}) {
  return (
    <Panel
      title="Motor Duty"
      subtitle="Normalized commanded output"
      icon="motor"
      className="duty-panel"
    >
      <div className="duty-list">
        {WHEELS.map((wheel, index) => {
          const duty = telemetry?.motorDuty[index] ?? null;
          const width = duty === null ? 0 : Math.min(100, Math.abs(duty) * 100);
          const color = DUTY_COLORS[index] ?? DUTY_COLORS[0];
          return (
            <div className="duty-row" key={wheel}>
              <span className="duty-wheel">{wheel}</span>
              <div className={`duty-track ${duty === null ? "is-empty" : ""}`}>
                {duty !== null && (
                  <span
                    style={
                      {
                        "--duty-width": `${width}%`,
                        "--duty-color": color,
                      } as CSSProperties
                    }
                  />
                )}
              </div>
              <strong>
                {formatValue(duty === null ? null : duty * 100, {
                  digits: 0,
                  suffix: "%",
                })}
              </strong>
            </div>
          );
        })}
      </div>
      <p className="panel-footnote">
        Values are controller output, not measured wheel speed.
      </p>
    </Panel>
  );
}

const ENCODER_ROWS = [
  { key: "e1Raw", label: "E1 raw", delta: false },
  { key: "e1Delta", label: "E1 delta", delta: true },
  { key: "e2Raw", label: "E2 raw", delta: false },
  { key: "e2Delta", label: "E2 delta", delta: true },
] as const;

export function EncoderCard({
  telemetry,
}: {
  telemetry: RobotTelemetry | null;
}) {
  return (
    <Panel
      title="Encoders"
      subtitle="Motor driver tick readings"
      icon="encoder"
      className="encoder-panel"
    >
      <div className="encoder-list">
        {ENCODER_ROWS.map((row) => (
          <div className="encoder-row" key={row.key}>
            <span>{row.label}</span>
            <strong>{formatInteger(telemetry?.encoders[row.key])}</strong>
            {row.delta && <small>Δ</small>}
          </div>
        ))}
      </div>
    </Panel>
  );
}

function yesNo(
  value: boolean | null | undefined,
  yes: string,
  no: string,
): string {
  return value === true ? yes : value === false ? no : "-";
}

function DiagnosticsRows({ telemetry }: { telemetry: RobotTelemetry }) {
  if (telemetry.source === "ros2") {
    return (
      <div className="diagnostic-list">
        <DiagnosticRow
          label="ROS inputs"
          value={yesNo(telemetry.rosHealth.ros, "Ready", "Waiting")}
        />
        <DiagnosticRow
          label="Drive controller"
          value={yesNo(telemetry.rosHealth.controller, "Active", "Inactive")}
        />
        <DiagnosticRow
          label="Odometry"
          value={yesNo(telemetry.rosHealth.odometry, "Live", "Stale")}
        />
        <DiagnosticRow
          label="LiDAR"
          value={yesNo(telemetry.rosHealth.lidar, "Live", "Stale")}
        />
        <DiagnosticRow
          label="Localization"
          value={yesNo(telemetry.rosHealth.localization, "Live", "Stale")}
        />
      </div>
    );
  }
  return (
    <div className="diagnostic-list">
      <DiagnosticRow
        label="Fault state"
        value={pretty(telemetry.fault)}
        tone={
          telemetry.fault === "none"
            ? "good"
            : telemetry.fault
              ? "warn"
              : "neutral"
        }
      />
      <DiagnosticRow label="Stop reason" value={pretty(telemetry.stopReason)} />
      <DiagnosticRow
        label="Heartbeat"
        value={yesNo(telemetry.hardware.heartbeatAlive, "Alive", "Lost")}
        tone={
          telemetry.hardware.heartbeatAlive === true
            ? "good"
            : telemetry.hardware.heartbeatAlive === false
              ? "bad"
              : "neutral"
        }
      />
      <DiagnosticRow
        label="Drive calibration"
        value={yesNo(telemetry.driveCalibrationReady, "Ready", "Required")}
      />
      <DiagnosticRow
        label="Odometry calibration"
        value={yesNo(telemetry.odometryCalibrationReady, "Ready", "Required")}
      />
    </div>
  );
}

function DiagnosticRow({
  label,
  value,
  tone = "neutral",
}: {
  label: string;
  value: string;
  tone?: string;
}) {
  return (
    <div className="diagnostic-row">
      <span>{label}</span>
      <strong className={`diagnostic-value tone-${tone}`}>{value}</strong>
    </div>
  );
}

function isNominal(telemetry: RobotTelemetry): boolean {
  if (telemetry.source === "ros2") {
    return (
      telemetry.rosHealth.ros === true &&
      telemetry.rosHealth.controller === true &&
      telemetry.rosHealth.lidar === true &&
      telemetry.rosHealth.localization === true
    );
  }
  return (
    (telemetry.state === "ready" || telemetry.state === "driving") &&
    telemetry.fault === "none" &&
    telemetry.hardware.heartbeatAlive === true &&
    telemetry.hardware.motorDriver === true &&
    telemetry.hardware.imuReady === true
  );
}

export function DiagnosticsCard({
  source,
  telemetry,
  connection,
}: {
  source: DataSource;
  telemetry: RobotTelemetry | null;
  connection: ConnectionState;
}) {
  const nominal = telemetry ? isNominal(telemetry) : false;
  const waiting = !telemetry || connection !== "connected";
  return (
    <Panel
      title="Diagnostics / Alerts"
      subtitle={
        source === "ros2"
          ? "ROS gateway health"
          : "Robot safety and hardware state"
      }
      icon="diagnostics"
      className="diagnostics-panel"
    >
      <div className="diagnostics-layout">
        <div className="diagnostics-data">
          {telemetry ? (
            <DiagnosticsRows telemetry={telemetry} />
          ) : (
            <div className="diagnostics-empty">
              <span className="mini-pulse" />
              <span>
                {connection === "connecting"
                  ? "Connecting to telemetry…"
                  : "Waiting for robot telemetry"}
              </span>
            </div>
          )}
        </div>
        <div
          className={`diagnostics-summary ${waiting ? "is-waiting" : nominal ? "is-nominal" : "needs-attention"}`}
        >
          <span className="diagnostics-summary-icon">
            <Icon
              name={waiting ? "clock" : nominal ? "check" : "alert"}
              size={21}
            />
          </span>
          <strong>
            {waiting
              ? "Waiting for data"
              : nominal
                ? "All systems nominal"
                : "Attention required"}
          </strong>
          <span>
            {waiting
              ? "No current robot status received."
              : nominal
                ? "Available checks report a healthy state."
                : "One or more checks are missing or need attention."}
          </span>
        </div>
      </div>
    </Panel>
  );
}

function resourceBytes(value: number | null | undefined): string {
  return value === null || value === undefined
    ? "N/A"
    : `${value.toLocaleString()} B`;
}

function MemoryUsageCard({
  label,
  memory,
}: {
  label: string;
  memory: MemoryPoolResourceUsage | null;
}) {
  const percent = memory?.usedPct ?? null;
  const percentLabel = percent === null ? "N/A" : `${percent}%`;
  return (
    <article className="resource-memory-card">
      <div className="resource-meter-heading">
        <strong>{label}</strong>
        <strong>{percentLabel}</strong>
      </div>
      <div
        className="resource-meter-track"
        role="progressbar"
        aria-label={`${label} memory used`}
        aria-valuemin={0}
        aria-valuemax={100}
        aria-valuenow={percent ?? undefined}
        aria-valuetext={percentLabel}
      >
        <span
          className={percent === null ? "is-unknown" : ""}
          style={percent === null ? undefined : { width: `${percent}%` }}
        />
      </div>
      {memory ? (
        <div className="resource-memory-details">
          <div>
            <span>Used / app capacity</span>
            <strong>
              {resourceBytes(memory.usedBytes)} /{" "}
              {resourceBytes(memory.capacityBytes)}
            </strong>
          </div>
          <div>
            <span>Static data / BSS</span>
            <strong>{resourceBytes(memory.staticBytes)}</strong>
          </div>
          <div>
            <span>Runtime heap free / total</span>
            <strong>
              {resourceBytes(memory.heapFreeBytes)} /{" "}
              {resourceBytes(memory.heapTotalBytes)}
            </strong>
          </div>
          <div>
            <span>Heap low-water mark</span>
            <strong>{resourceBytes(memory.minFreeBytes)}</strong>
          </div>
          <div>
            <span>Largest allocatable block</span>
            <strong>{resourceBytes(memory.largestFreeBlockBytes)}</strong>
          </div>
        </div>
      ) : (
        <p className="resource-memory-unavailable">Memory pool unavailable</p>
      )}
    </article>
  );
}

export function HardwareResourcesCard({
  source,
  telemetry,
}: {
  source: DataSource;
  telemetry: RobotTelemetry | null;
}) {
  if (source !== "esp32") return null;
  const resources = telemetry?.resources ?? null;
  const cpuWindowLabel = !telemetry
    ? "Waiting for telemetry"
    : !resources
      ? "Firmware resource fields unavailable"
      : resources.cpu.windowMs
        ? `${resources.cpu.windowMs} ms window`
        : "Waiting for first CPU sample";
  const cores = [
    { label: "Core 0", value: resources?.cpu.core0Pct ?? null },
    { label: "Core 1", value: resources?.cpu.core1Pct ?? null },
  ];

  return (
    <Panel
      title="Hardware Resources"
      subtitle="ESP32-S3 per-core CPU load and application RAM"
      icon="diagnostics"
      className="hardware-resources-panel"
    >
      <div className="hardware-resources-content">
        <section aria-label="CPU utilization">
          <h3 className="resource-section-title">
            CPU
            <span>{cpuWindowLabel}</span>
          </h3>
          <div className="resource-cpu-grid">
            {cores.map((core) => (
              <div className="resource-cpu-card" key={core.label}>
                <span>{core.label}</span>
                <strong>{core.value === null ? "N/A" : `${core.value}%`}</strong>
                <small>Busy estimate</small>
              </div>
            ))}
          </div>
        </section>
        <section aria-label="RAM utilization">
          <h3 className="resource-section-title">RAM utilization</h3>
          <div className="resource-memory-grid">
            <MemoryUsageCard
              label="Internal RAM"
              memory={resources?.memory.internal ?? null}
            />
            <MemoryUsageCard
              label="PSRAM"
              memory={resources?.memory.psram ?? null}
            />
          </div>
          <p className="resource-footnote">
            Capacity includes linker static data/BSS and heap regions available
            to the application. System-reserved and instruction-only memory are
            excluded.
          </p>
        </section>
      </div>
    </Panel>
  );
}

export function SpeedTrendCard({
  source,
  history,
  stale,
}: {
  source: DataSource;
  history: import("../types/telemetry").TrendSample[];
  stale: boolean;
}) {
  return (
    <Panel
      title="Speed Trend"
      subtitle={
        source === "ros2"
          ? "Recent ROS odometry samples"
          : "Recent valid odometry samples"
      }
      icon="telemetry"
      className="trend-panel"
      action={<span className="trend-window">90-sample window</span>}
    >
      <div className="trend-legend">
        <span>
          <i className="legend-dot dot-mint" />
          vx <small>m/s</small>
        </span>
        <span>
          <i className="legend-dot dot-blue" />
          vy <small>m/s</small>
        </span>
        <span>
          <i className="legend-dot dot-violet" />
          wz <small>rad/s</small>
        </span>
      </div>
      <SpeedTrend history={history} stale={stale} />
      {stale && (
        <p className="panel-footnote">
          Showing the last valid samples received before the connection changed.
        </p>
      )}
    </Panel>
  );
}

export function PageHeading({
  eyebrow,
  title,
  description,
}: {
  eyebrow: string;
  title: string;
  description: string;
}) {
  return (
    <div className="page-heading">
      <span className="page-eyebrow">{eyebrow}</span>
      <h2>{title}</h2>
      <p>{description}</p>
    </div>
  );
}

export function OverviewContent({
  source,
  telemetry,
  connection,
  endpoint,
  history,
}: {
  source: DataSource;
  telemetry: RobotTelemetry | null;
  connection: ConnectionState;
  endpoint: string;
  history: import("../types/telemetry").TrendSample[];
}) {
  const stale = connection !== "connected" && history.length > 0;
  return (
    <>
      <StatusCards
        source={source}
        telemetry={telemetry}
        connection={connection}
        endpoint={endpoint}
      />
      <div className="overview-grid">
        <MotionCard source={source} telemetry={telemetry} />
        <TelemetryCard source={source} telemetry={telemetry} />
        <OdometryCard source={source} telemetry={telemetry} />
        <MotorDutyCard telemetry={telemetry} />
        <EncoderCard telemetry={telemetry} />
        <SpeedTrendCard source={source} history={history} stale={stale} />
        <DiagnosticsCard
          source={source}
          telemetry={telemetry}
          connection={connection}
        />
      </div>
    </>
  );
}

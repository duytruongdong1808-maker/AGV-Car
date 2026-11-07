import {
  describeMotionForSource as motionDescriptionForSource,
  formatValue,
} from "../../lib/format";
import type {
  ConnectionState,
  DataSource,
  RobotTelemetry,
} from "../../types/telemetry";
import { StatusTile, type Tone } from "../ui";
import { pretty } from "./format";

function stateTone(telemetry: RobotTelemetry | null): Tone {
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
  const battery = telemetry?.batteryV;
  const hasBattery = battery !== null && battery !== undefined;

  return (
    <div className="status-grid">
      <StatusTile
        title="Robot state"
        value={telemetry?.state ? pretty(telemetry.state) : "-"}
        detail={robotDetail}
        icon="robot"
        tone={stateTone(telemetry)}
      />
      <StatusTile
        title="Battery"
        value={hasBattery ? `${formatValue(battery, { digits: 2 })} V` : "-"}
        detail={hasBattery ? "Measured voltage" : "Voltage unavailable"}
        icon="battery"
        tone={hasBattery ? "good" : "neutral"}
      />
      <StatusTile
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
        tone={connected ? "good" : connection === "connecting" ? "warn" : "bad"}
      />
      <StatusTile
        title="PS4 controller"
        value={controllerValue}
        detail={controllerDetail}
        icon="gamepad"
        tone={
          controllerValue === "Connected"
            ? "good"
            : controllerValue === "Unavailable"
              ? "warn"
              : "neutral"
        }
      />
      <StatusTile
        title="IMU"
        value={imuValue}
        detail={imuDetail}
        icon="imu"
        tone={
          imuValue === "Ready"
            ? "good"
            : imuValue === "Unavailable"
              ? "warn"
              : "neutral"
        }
      />
      <StatusTile
        title="Motor driver"
        value={driverValue}
        detail={driverDetail}
        icon="motor"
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

import type { DataSource, RosSessionMode } from "../types/telemetry";
import type { HealthPanelModel, HealthRow } from "./healthPanel";
import type { OperatorStatusTone } from "./operatorStatus";

export type TwinPartKey =
  | "lidar"
  | "imu"
  | "localization"
  | "battery"
  | "controller"
  | "wheels"
  | "driver"
  | "link";

export interface TwinPart {
  key: TwinPartKey;
  label: string;
  /** Where the part sits on the robot, shown under the value. */
  hint: string;
  tone: OperatorStatusTone;
  value: string;
  /** False when the source has no check for this part or none arrived yet. */
  available: boolean;
  rows: HealthRow[];
}

export interface RobotTwinModel {
  parts: TwinPart[];
  passing: number;
}

/** Health row keys per part and source; a row key is its check label. */
const PARTS: {
  key: TwinPartKey;
  label: string;
  hint: string;
  rows: Record<DataSource, string[]>;
}[] = [
  {
    key: "lidar",
    label: "LiDAR",
    hint: "Front sensor",
    rows: { ros2: ["LiDAR"], esp32: ["LiDAR"] },
  },
  {
    key: "imu",
    label: "IMU",
    hint: "Centre of chassis",
    rows: { ros2: [], esp32: ["IMU", "Gyro sample"] },
  },
  {
    key: "localization",
    label: "Localization",
    hint: "Pose on the map",
    rows: { ros2: ["Localization"], esp32: [] },
  },
  {
    key: "battery",
    label: "Battery",
    hint: "Rear pack",
    rows: { ros2: [], esp32: ["battery"] },
  },
  {
    key: "controller",
    label: "Controller",
    hint: "Main board",
    rows: {
      ros2: ["ROS inputs"],
      esp32: ["Robot state", "Fault state", "Stop reason"],
    },
  },
  {
    key: "wheels",
    label: "Wheels & encoders",
    hint: "Mecanum drive",
    rows: {
      ros2: ["Odometry"],
      esp32: ["Drive calibration", "Odometry calibration"],
    },
  },
  {
    key: "driver",
    label: "Motor driver",
    hint: "Driver board",
    rows: { ros2: ["Drive controller"], esp32: ["Motor driver", "Driver I/O"] },
  },
  {
    key: "link",
    label: "Link",
    hint: "Dashboard connection",
    rows: {
      ros2: ["link", "data"],
      esp32: ["link", "data", "Heartbeat", "ps4"],
    },
  },
];

const SEVERITY: Record<OperatorStatusTone, number> = {
  bad: 3,
  warn: 2,
  neutral: 1,
  info: 1,
  good: 0,
};

function summarise(
  rows: HealthRow[],
  label: string,
): Pick<TwinPart, "tone" | "value"> {
  const status = rows.filter((row) => row.group !== "info");
  if (status.length === 0)
    return { tone: "neutral", value: rows[0]?.value ?? "-" };
  const worst = status.reduce((a, b) =>
    SEVERITY[b.tone] > SEVERITY[a.tone] ? b : a,
  );
  if (worst.tone === "good")
    return {
      tone: "good",
      value: status.length === 1 ? worst.value : `${status.length} checks OK`,
    };
  return {
    tone: worst.tone,
    value:
      status.length === 1 || worst.label === label
        ? worst.value
        : `${worst.label}: ${worst.value}`,
  };
}

/** Groups the health rows by the physical part of the robot they describe. */
export function buildRobotTwin(
  health: HealthPanelModel,
  source: DataSource,
  mode: RosSessionMode | undefined = health.mode,
): RobotTwinModel {
  const byKey = new Map(health.rows.map((row) => [row.key, row]));
  const parts = PARTS.map(({ key, label, hint, rows }): TwinPart => {
    const simulation = source === "ros2" && mode === "simulation";
    const mapped =
      source === "ros2" && !simulation
        ? [...new Set([...rows.ros2, ...rows.esp32])]
        : rows[source];
    const found = mapped.flatMap((k) => byKey.get(k) ?? []);
    if (found.length === 0)
      return {
        key,
        label,
        hint,
        tone: "neutral",
        value:
          mapped.length > 0
            ? "No data"
            : simulation
              ? "Not in simulation"
              : "Not on this source",
        available: false,
        rows: [],
      };
    return {
      key,
      label,
      hint,
      ...summarise(found, label),
      available: true,
      rows: found,
    };
  });
  return {
    parts,
    passing: health.rows.filter(
      (row) => row.group === "check" && row.tone === "good",
    ).length,
  };
}

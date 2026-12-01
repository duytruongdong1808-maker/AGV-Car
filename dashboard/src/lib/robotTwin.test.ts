import { describe, expect, it } from "vitest";
import type { HealthPanelModel, HealthRow } from "./healthPanel";
import { buildRobotTwin } from "./robotTwin";

function row(
  key: string,
  value: string,
  tone: HealthRow["tone"],
  group: HealthRow["group"] = "check",
): HealthRow {
  return { key, label: key, value, tone, group };
}

const ROS_ROWS: HealthRow[] = [
  row("link", "Connected", "good", "link"),
  row("data", "Fresh", "good", "link"),
  row("LiDAR", "Stale", "warn"),
  row("ROS inputs", "Ready", "good"),
  row("Drive controller", "Active", "good"),
  row("Odometry", "Live", "good"),
  row("Localization", "Live", "good"),
  row("battery", "11.80 V", "neutral", "info"),
];

function model(rows: HealthRow[]): HealthPanelModel {
  return {
    tone: "warn",
    headline: "1 of 5 need attention",
    pillLabel: "",
    rows,
  };
}

function part(twin: ReturnType<typeof buildRobotTwin>, key: string) {
  const found = twin.parts.find((p) => p.key === key);
  if (!found) throw new Error(`missing part ${key}`);
  return found;
}

describe("robot twin", () => {
  it("places every health row on exactly one robot part", () => {
    const twin = buildRobotTwin(model(ROS_ROWS), "ros2");
    const placed = twin.parts.flatMap((p) => p.rows.map((r) => r.key));
    expect(placed.sort()).toEqual(ROS_ROWS.map((r) => r.key).sort());
    expect(twin.parts).toHaveLength(8);
  });

  it("shows a failing check on its part with the check's own value", () => {
    const lidar = part(buildRobotTwin(model(ROS_ROWS), "ros2"), "lidar");
    expect(lidar).toMatchObject({
      tone: "warn",
      value: "Stale",
      available: true,
    });
  });

  it("takes the worst tone of a part and names the failing check", () => {
    const rows = [
      row("IMU", "Ready", "good"),
      row("Gyro sample", "Invalid", "warn"),
      row("Heartbeat", "Lost", "bad"),
      row("link", "Connected", "good", "link"),
    ];
    const twin = buildRobotTwin(model(rows), "esp32");
    expect(part(twin, "imu")).toMatchObject({
      tone: "warn",
      value: "Gyro sample: Invalid",
    });
    expect(part(twin, "link")).toMatchObject({
      tone: "bad",
      value: "Heartbeat: Lost",
    });
  });

  it("does not repeat the part name when its own row is the failing one", () => {
    const rows = [
      {
        key: "link",
        label: "Link",
        value: "Disconnected",
        tone: "bad" as const,
        group: "link" as const,
      },
      row("data", "Stale", "warn", "link"),
    ];
    expect(part(buildRobotTwin(model(rows), "ros2"), "link")).toMatchObject({
      value: "Disconnected",
    });
  });

  it("summarises a passing part with several checks", () => {
    const rows = [
      row("Motor driver", "Ready", "good"),
      row("Driver I/O", "OK", "good"),
    ];
    expect(part(buildRobotTwin(model(rows), "esp32"), "driver")).toMatchObject({
      tone: "good",
      value: "2 checks OK",
    });
  });

  it("shows the radar's LiDAR row on the ESP32 source", () => {
    const rows = [row("LiDAR", "Scanning 5.0 Hz", "good")];
    expect(part(buildRobotTwin(model(rows), "esp32"), "lidar")).toMatchObject({
      tone: "good",
      available: true,
      value: "Scanning 5.0 Hz",
    });
  });

  it("shows no data for hardware parts before hardware status arrives", () => {
    const twin = buildRobotTwin(model(ROS_ROWS), "ros2");
    expect(part(twin, "imu")).toMatchObject({
      tone: "neutral",
      available: false,
      value: "No data",
    });
  });

  it("places hardware rows on ROS parts", () => {
    const rows = [
      ...ROS_ROWS,
      row("IMU", "Missing", "warn"),
      row("Motor driver", "Ready", "good"),
      row("Odometry calibration", "Required", "warn"),
      row("Fault state", "None", "good"),
      row("ps4", "Connected", "neutral", "info"),
    ];
    const twin = buildRobotTwin(model(rows), "ros2", "robot");
    expect(part(twin, "imu").value).toBe("Missing");
    expect(part(twin, "driver").rows.map((r) => r.key)).toContain("Motor driver");
    expect(part(twin, "battery").value).toBe("11.80 V");
    expect(part(twin, "wheels").rows.map((r) => r.key)).toContain(
      "Odometry calibration",
    );
    expect(part(twin, "controller").rows.map((r) => r.key)).toContain(
      "Fault state",
    );
    expect(part(twin, "link").rows.map((r) => r.key)).toContain("ps4");
    expect(twin.parts.flatMap((p) => p.rows.map((r) => r.key)).sort()).toEqual(
      rows.map((r) => r.key).sort(),
    );
  });

  it("marks hardware parts inapplicable in simulation", () => {
    const twin = buildRobotTwin(model(ROS_ROWS), "ros2", "simulation");
    for (const key of ["imu", "battery"]) {
      expect(part(twin, key)).toMatchObject({
        tone: "neutral",
        available: false,
        value: "Not in simulation",
        rows: [],
      });
    }
    expect(part(twin, "localization").value).toBe("Live");
  });

  it("marks parts without data yet as waiting, not passing", () => {
    const twin = buildRobotTwin(
      model([row("link", "Connecting", "warn", "link")]),
      "ros2",
    );
    expect(part(twin, "lidar")).toMatchObject({
      tone: "neutral",
      available: false,
      value: "No data",
    });
  });

  it("keeps info-only parts neutral and counts passing checks", () => {
    const twin = buildRobotTwin(model(ROS_ROWS), "ros2");
    expect(part(twin, "battery")).toMatchObject({
      tone: "neutral",
      value: "11.80 V",
    });
    expect(twin.passing).toBe(4);
  });
});

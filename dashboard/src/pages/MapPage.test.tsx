import { renderToStaticMarkup } from "react-dom/server";
import { expect, it } from "vitest";
import { normalizeRosSnapshot } from "../services/robotTelemetry";
import { MapPage } from "./MapPage";
import type { PageProps } from "./types";

const command = () => Promise.resolve(null);
const snapshot = {
  valid: true,
  pose: { x: 0, y: 0, yaw: 0 },
  velocity: { vx: 0.12, vy: 0.16, wz: 0 },
  map: {
    width: 1,
    height: 1,
    resolution: 1,
    origin: { x: 0, y: 0, yaw: 0 },
    data: [0],
  },
};
const props: PageProps = {
  source: "ros2",
  mode: "robot",
  telemetry: normalizeRosSnapshot(snapshot),
  connection: "connected",
  endpoint: "ROS 2 gateway",
  history: [],
  theme: "dark",
  health: { tone: "neutral", headline: "", pillLabel: "", rows: [] },
  lidarMotor: {
    available: true,
    connected: true,
    ready: true,
    motor: "STOP",
    controlSource: "none",
    pending: null,
    error: "",
  },
  onLidarMotor: command,
  onSaveMap: command,
  onDriveCommand: command,
};

it("shows measured speed and puts Save map and the LiDAR control after Stop in a robot session", () => {
  const markup = renderToStaticMarkup(<MapPage {...props} />);
  expect(markup).toContain("map-workspace");
  expect(markup).toContain("0.20 m/s");
  expect(markup).toMatch(/<button[^>]*>Save map<\/button>/);
  expect(markup).toContain("Start LiDAR");
  expect(markup.indexOf("drive-stop")).toBeLessThan(markup.indexOf("Save map"));
  expect(markup.indexOf("drive-stop")).toBeLessThan(
    markup.indexOf("Start LiDAR"),
  );
});

it.each([
  { onDriveCommand: undefined },
  { source: "esp32" },
] satisfies Partial<PageProps>[])(
  "shows only the map without robot drive (%j)",
  (override) => {
    const markup = renderToStaticMarkup(<MapPage {...props} {...override} />);
    expect(markup).toContain("map-panel");
    expect(markup).not.toContain("drive-stop");
    expect(markup).not.toContain("Save map");
    expect(markup).not.toContain("Start LiDAR");
  },
);

it("shows simulation Manual/Auto controls without robot-only arm or LiDAR controls", () => {
  const markup = renderToStaticMarkup(
    <MapPage {...props} mode="simulation" />,
  );
  expect(markup).toContain("drive-stop");
  expect(markup).toContain(">Manual</button>");
  expect(markup).toContain(">Auto</button>");
  expect(markup).not.toContain(">Arm</button>");
  expect(markup).not.toContain("Start LiDAR");
  expect(markup).toContain("Save map");
});

it("labels the live LiDAR scan with a dot swatch", () => {
  const markup = renderToStaticMarkup(<MapPage {...props} mode="simulation" />);
  expect(markup).toContain(
    '<i class="legend-lidar legend-dot"></i>LiDAR scan (live)',
  );
});

it.each([
  ["missing", {}],
  ["invalid", { lidar: [{ x: "bad", y: 0 }], health: { lidar: true } }],
  ["stale", { lidar: [{ x: 1, y: 0 }], health: { lidar: false } }],
] as const)(
  "reports no LiDAR signal when scan data is %s and the map and motor are live",
  (_, scan) => {
    const markup = renderToStaticMarkup(
      <MapPage
        {...props}
        telemetry={normalizeRosSnapshot({ ...snapshot, ...scan })}
        lidarMotor={{
          available: true,
          connected: true,
          ready: true,
          motor: "RUN",
          controlSource: "wifi",
          pending: null,
          error: "",
        }}
      />,
    );
    expect(markup).toContain("No LiDAR signal");
    expect(markup).toContain("Map live");
    expect(markup).toContain("map-canvas-layer");
    expect(markup).toContain("Stop LiDAR");
    expect(markup).not.toContain("data-map-lidar-toggle");
  },
);

it("treats a fresh scan with no returns as a signal", () => {
  const telemetry = normalizeRosSnapshot({
    ...snapshot,
    lidar: [],
    health: { lidar: true },
  });
  const markup = renderToStaticMarkup(
    <MapPage {...props} telemetry={telemetry} />,
  );
  expect(markup).toContain("LiDAR on");
  expect(markup).not.toContain("No LiDAR signal");
});

it("reports no LiDAR signal when the gateway snapshot itself is stale", () => {
  const markup = renderToStaticMarkup(
    <MapPage {...props} connection="stale" telemetry={null} />,
  );
  expect(markup).toContain("No LiDAR signal");
  expect(markup).toContain("ROS map data is stale");
});

import { renderToStaticMarkup } from "react-dom/server";
import { expect, it } from "vitest";
import { normalizeRosSnapshot } from "../services/robotTelemetry";
import { MapPage } from "./MapPage";
import type { PageProps } from "./types";

const command = () => Promise.resolve(null);
const props: PageProps = {
  source: "ros2",
  mode: "robot",
  telemetry: normalizeRosSnapshot({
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
  }),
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
  { mode: "simulation" },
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

it("labels the live LiDAR scan with a dot swatch", () => {
  const markup = renderToStaticMarkup(<MapPage {...props} mode="simulation" />);
  expect(markup).toContain(
    '<i class="legend-lidar legend-dot"></i>LiDAR scan (live)',
  );
});

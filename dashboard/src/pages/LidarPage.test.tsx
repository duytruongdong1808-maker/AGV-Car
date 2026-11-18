import { renderToStaticMarkup } from "react-dom/server";
import { describe, expect, it } from "vitest";
import { LidarPage, LIDAR_RADAR_URL } from "./LidarPage";
import { isRadarReadyMessage } from "./lidarHandshake";
import { RosLidarPage } from "./RosLidarPage";

describe("LiDAR workspace", () => {
  it("does not open the local radar until the operator visits its tab", () => {
    expect(
      renderToStaticMarkup(<LidarPage active={false} visited={false} />),
    ).toBe("");
  });

  it("embeds the original radar directly so it owns its origin and session token", () => {
    const markup = renderToStaticMarkup(<LidarPage active visited />);
    expect(markup).toContain(`src="${LIDAR_RADAR_URL}"`);
    expect(markup).toContain("<iframe");
    expect(markup).not.toContain("srcDoc");
    expect(markup).not.toContain("sandbox=");
    expect(markup).toContain("Open in new tab");
    expect(markup).toContain("Start Radar.ps1");
    expect(markup).toContain("PYTHONPATH=ros2_ws/src/vehicle_lidar");
    expect(markup).not.toContain("ros2 run vehicle_lidar radar");
    expect(markup).toContain("restart it once");
    expect(markup).toContain("Opening LiDAR radar");
    expect(markup).toContain("Waits up to 8 seconds");
    expect(markup).toContain('class="lidar-radar-shell is-pending"');
    expect(markup).toContain('aria-hidden="true"');
    expect(markup).toContain('tabindex="-1"');
  });

  it("keeps the visited radar mounted while another dashboard tab is selected", () => {
    const markup = renderToStaticMarkup(<LidarPage active={false} visited />);
    expect(markup).toContain('hidden=""');
    expect(markup).toContain(`src="${LIDAR_RADAR_URL}"`);
    expect(markup).toContain("Stop motor");
  });
});

describe("radar readiness handshake", () => {
  const origin = new URL(LIDAR_RADAR_URL).origin;
  const currentFrame = {} as Window;
  const readyEvent = {
    origin,
    source: currentFrame,
    data: { type: "lds02rr-radar:ready" },
  };

  it("accepts readiness only from the configured radar frame", () => {
    expect(isRadarReadyMessage(readyEvent, origin, currentFrame)).toBe(true);
  });

  it("rejects an event from a different origin even with the current frame source", () => {
    expect(
      isRadarReadyMessage(
        { ...readyEvent, origin: "https://example.com" },
        origin,
        currentFrame,
      ),
    ).toBe(false);
    expect(
      isRadarReadyMessage(
        { ...readyEvent, origin: "null" },
        origin,
        currentFrame,
      ),
    ).toBe(false);
  });

  it("rejects another window, a replaced iframe or an unmounted frame", () => {
    expect(isRadarReadyMessage(readyEvent, origin, {} as Window)).toBe(false);
    expect(
      isRadarReadyMessage(
        { ...readyEvent, source: null },
        origin,
        currentFrame,
      ),
    ).toBe(false);
    expect(isRadarReadyMessage(readyEvent, origin, null)).toBe(false);
  });

  it.each([null, "lds02rr-radar:ready", {}, { type: "lds02rr-radar:probe" }])(
    "rejects malformed or unrelated messages: %s",
    (data) => {
      expect(
        isRadarReadyMessage({ ...readyEvent, data }, origin, currentFrame),
      ).toBe(false);
    },
  );
});

describe("LiDAR page in a ROS session", () => {
  it("shows the ROS map instead of opening the USB radar", () => {
    const markup = renderToStaticMarkup(
      <RosLidarPage
        source="ros2"
        telemetry={null}
        connection="connected"
        endpoint="ROS 2 gateway"
        history={[]}
        theme="dark"
        health={{ tone: "neutral", headline: "", pillLabel: "", rows: [] }}
      />,
    );
    expect(markup).toContain("map-panel");
    expect(markup).toContain("from ROS");
    expect(markup).not.toContain("<iframe");
  });
});

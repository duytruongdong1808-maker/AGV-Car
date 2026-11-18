import { renderToStaticMarkup } from "react-dom/server";
import { describe, expect, it } from "vitest";
import { RosLidarPage } from "./RosLidarPage";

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

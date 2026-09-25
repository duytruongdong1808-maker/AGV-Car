import { renderToStaticMarkup } from "react-dom/server";
import { describe, expect, it } from "vitest";
import { MotionCard } from "./Cards";
import type { RobotTelemetry } from "../types/telemetry";

function renderMotionCard(
  source: "esp32" | "ros2",
  motion: Partial<RobotTelemetry>,
) {
  return renderToStaticMarkup(
    <MotionCard source={source} telemetry={motion as RobotTelemetry} />,
  );
}

describe("AGV car 3D motion view", () => {
  it("marks forward and left turning from positive vx and wz", () => {
    const markup = renderMotionCard("ros2", {
      command: null,
      velocity: { vx: 0.3, vy: 0, wz: 0.2 },
    });

    expect(markup).toContain('data-forward="true"');
    expect(markup).toContain('data-turn-left="true"');
    expect(markup).toContain('data-turn-right="false"');
    expect(markup).toContain("Current motion");
    expect(markup).toContain("<strong>Forward · Turn left</strong>");
    expect(markup).toContain("Active directions: Forward, Turn left");
    expect(markup).toContain('aria-label="Orbit model left"');
    expect(markup).toContain('aria-label="Zoom in"');
    expect(markup).toContain('aria-label="Reset model view"');
  });

  it("maps ROS signed vy to strafing along the robot frame", () => {
    const left = renderMotionCard("ros2", {
      command: null,
      velocity: { vx: 0, vy: 0.2, wz: 0 },
    });
    const right = renderMotionCard("ros2", {
      command: null,
      velocity: { vx: 0, vy: -0.2, wz: 0 },
    });

    expect(left).toContain('data-left="true" data-right="false"');
    expect(left).toContain('data-lateral-label="strafe"');
    expect(left).toContain("Strafe left");
    expect(right).toContain('data-left="false" data-right="true"');
    expect(right).toContain("Strafe right");
  });

  it("labels ESP32 measured vy as lateral drift", () => {
    const markup = renderMotionCard("esp32", {
      command: null,
      velocity: { vx: 0, vy: 0.4, wz: 0 },
    });

    expect(markup).toContain("Measured · ESP32 odometry");
    expect(markup).toContain("<strong>Lateral drift left (measured)</strong>");
    expect(markup).toContain('data-left="true" data-right="false"');
    expect(markup).toContain('data-lateral-label="lateral drift"');
    expect(markup).toContain("Active directions: Lateral drift left");
    expect(markup).not.toContain("Strafe");
  });

  it("suppresses ESP32 PS4 lateral input while preserving translation and turn", () => {
    const markup = renderMotionCard("esp32", {
      command: { vx: 0, vy: 0.4, wz: 0.2 },
      velocity: null,
    });

    expect(markup).toContain("Commanded · PS4 input");
    expect(markup).toContain("<strong>Turn left</strong>");
    expect(markup).toContain('data-left="false"');
    expect(markup).toContain('data-lateral-label="strafe"');
    expect(markup).not.toContain("Strafe");
    expect(markup).not.toContain("Lateral drift");
  });

  it("shows a readable waiting state and poster fallback with no telemetry", () => {
    const markup = renderToStaticMarkup(
      <MotionCard source="ros2" telemetry={null} />,
    );

    expect(markup).toContain("Waiting for valid ROS motion data");
    expect(markup).toContain("Current motion · Waiting for motion data");
    expect(markup).toContain('src="/models/orc-k2-poster.png"');
    expect(markup).toContain("four yellow and black mecanum wheels");
    expect(markup).toContain('data-forward="false"');
  });
});

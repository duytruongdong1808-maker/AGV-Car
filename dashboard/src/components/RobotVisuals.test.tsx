import { renderToStaticMarkup } from "react-dom/server";
import { describe, expect, it } from "vitest";
import { MotionCard } from "./Cards";
import { RobotTopView } from "./RobotVisuals";
import type { RobotTelemetry } from "../types/telemetry";

describe("ORC K2 motion visual", () => {
  it("marks forward and left turning from positive vx and wz", () => {
    const markup = renderToStaticMarkup(
      <RobotTopView
        source="ros2"
        motionType="measured"
        motion={{ vx: 0.3, vy: 0, wz: 0.2 }}
      />,
    );

    expect(markup).toContain('data-direction="forward" data-active="true"');
    expect(markup).toContain('data-direction="turn-left" data-active="true"');
    expect(markup).toContain('data-direction="turn-right" data-active="false"');
    expect(markup).toContain("Motion: Forward · Turn left.");
  });

  it("shows signed lateral indicators only in the ROS view", () => {
    const left = renderToStaticMarkup(
      <RobotTopView
        source="ros2"
        motionType="measured"
        motion={{ vx: 0, vy: 0.2, wz: 0 }}
      />,
    );
    const right = renderToStaticMarkup(
      <RobotTopView
        source="ros2"
        motionType="measured"
        motion={{ vx: 0, vy: -0.2, wz: 0 }}
      />,
    );

    expect(left).toContain('data-direction="strafe-left" data-active="true"');
    expect(right).toContain('data-direction="strafe-right" data-active="true"');
    expect(left).toContain("positive vy strafes left");
    expect(right).toContain("negative vy strafes right");
  });

  it("reports ESP32 measured vy as lateral drift without a strafe command affordance", () => {
    const telemetry = {
      command: null,
      velocity: { vx: 0, vy: 0.4, wz: 0 },
    } as RobotTelemetry;
    const markup = renderToStaticMarkup(
      <MotionCard source="esp32" telemetry={telemetry} />,
    );

    expect(markup).toContain("Measured · ESP32 odometry");
    expect(markup).toContain("<strong>Lateral drift left (measured)</strong>");
    expect(markup).toContain("PS4 steering has no lateral command");
    expect(markup).toContain(
      'data-direction="lateral-drift-left" data-active="true"',
    );
    expect(markup).not.toContain("Strafe");
    expect(markup).not.toContain('data-direction="strafe-');
  });

  it("suppresses lateral motion in ESP32 commanded PS4 input", () => {
    const telemetry = {
      command: { vx: 0, vy: 0.4, wz: 0 },
      velocity: null,
    } as RobotTelemetry;
    const markup = renderToStaticMarkup(
      <MotionCard source="esp32" telemetry={telemetry} />,
    );

    expect(markup).toContain("Commanded · PS4 input");
    expect(markup).toContain("<strong>Stationary</strong>");
    expect(markup).not.toContain("Strafe");
    expect(markup).not.toContain('data-direction="strafe-');
    expect(markup).not.toContain('data-direction="lateral-drift-');
  });

  it("maps negative vx and wz to reverse and right turn", () => {
    const markup = renderToStaticMarkup(
      <RobotTopView
        source="esp32"
        motionType="commanded"
        motion={{ vx: -0.3, vy: 0, wz: -0.2 }}
      />,
    );

    expect(markup).toContain('data-direction="reverse" data-active="true"');
    expect(markup).toContain('data-direction="turn-right" data-active="true"');
    expect(markup).toContain("Motion: Reverse · Turn right.");
  });
});

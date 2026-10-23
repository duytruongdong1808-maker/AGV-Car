import { renderToStaticMarkup } from "react-dom/server";
import { describe, expect, it } from "vitest";
import { HardwareResourcesCard } from "./HardwareResourcesCard";
import type { RobotTelemetry } from "../../types/telemetry";

describe("hardware resource diagnostics", () => {
  it("shows unavailable readings as N/A while waiting for telemetry", () => {
    const markup = renderToStaticMarkup(
      <HardwareResourcesCard source="esp32" telemetry={null} />,
    );

    expect(markup).toContain("Hardware Resources");
    expect(markup).toContain("Core 0");
    expect(markup).toContain("Core 1");
    expect(markup).toContain("N/A");
    expect(markup).toContain("Memory pool unavailable");
  });

  it("shows N/A when older firmware omits resource telemetry", () => {
    const telemetry = { resources: null } as RobotTelemetry;
    const markup = renderToStaticMarkup(
      <HardwareResourcesCard source="esp32" telemetry={telemetry} />,
    );

    expect(markup).toContain("Firmware resource fields unavailable");
    expect(markup).toContain("N/A");
  });

  it("shows valid zero utilization and byte counts", () => {
    const telemetry = {
      resources: {
        cpu: { windowMs: 1000, core0Pct: 0, core1Pct: 50 },
        memory: {
          internal: {
            staticBytes: 100,
            heapTotalBytes: 900,
            heapFreeBytes: 900,
            minFreeBytes: 850,
            largestFreeBlockBytes: 800,
            usedBytes: 100,
            capacityBytes: 1000,
            usedPct: 10,
          },
          psram: null,
        },
      },
    } as RobotTelemetry;
    const markup = renderToStaticMarkup(
      <HardwareResourcesCard source="esp32" telemetry={telemetry} />,
    );

    expect(markup).toContain("0%");
    expect(markup).toContain("50%");
    const numbers = new Intl.NumberFormat();
    expect(markup).toContain(
      `${numbers.format(100)} B / ${numbers.format(1000)} B`,
    );
    expect(markup).toContain("10%");
  });

  it("hides hub resource readings for ROS telemetry", () => {
    expect(
      renderToStaticMarkup(
        <HardwareResourcesCard source="ros2" telemetry={null} />,
      ),
    ).toBe("");
  });
});

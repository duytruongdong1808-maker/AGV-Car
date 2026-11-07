import { describe, expect, it } from "vitest";
import { lidarRadarUrl } from "./lidarConfig";

describe("local radar endpoint", () => {
  it("uses the standard loopback radar port by default", () => {
    expect(lidarRadarUrl()).toBe("http://127.0.0.1:8768/");
    expect(lidarRadarUrl(" ")).toBe("http://127.0.0.1:8768/");
  });

  it("accepts another local backend port", () => {
    expect(lidarRadarUrl("http://127.0.0.1:18768")).toBe(
      "http://127.0.0.1:18768/",
    );
    expect(lidarRadarUrl("http://localhost:18768/")).toBe(
      "http://localhost:18768/",
    );
  });

  it.each([
    "http://robot.local:8768/",
    "http://127.0.0.1.attacker.example:8768/",
    "http://192.168.1.2:8768/",
    "https://localhost:8768/",
    "file:///radar.html",
    "http://user:secret@localhost:8768/",
    "http://localhost:8768/radar.html",
    "http://localhost:8768/?token=secret",
    "http://localhost:8768/?",
    "http://localhost:8768/#token=secret",
    "not a URL",
  ])("rejects an endpoint outside the local radar origin: %s", (url) => {
    expect(() => lidarRadarUrl(url)).toThrow("VITE_LIDAR_RADAR_URL");
  });
});

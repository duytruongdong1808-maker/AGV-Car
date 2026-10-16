export function lidarRadarUrl(configured?: string): string {
  const value = configured?.trim() || "http://127.0.0.1:8768/";
  try {
    const url = new URL(value);
    if (
      url.protocol !== "http:" ||
      !["127.0.0.1", "localhost"].includes(url.hostname) ||
      url.username ||
      url.password ||
      url.pathname !== "/" ||
      value.includes("?") ||
      value.includes("#")
    ) {
      throw new Error("Invalid radar URL");
    }
    return url.href;
  } catch {
    throw new Error(
      "VITE_LIDAR_RADAR_URL must be an http:// localhost or 127.0.0.1 URL without credentials, path, query or fragment",
    );
  }
}

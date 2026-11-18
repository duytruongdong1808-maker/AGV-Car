import { defineConfig, loadEnv, searchForWorkspaceRoot } from "vite";
import { resolve } from "node:path";
import react from "@vitejs/plugin-react";
import { lidarRadarUrl } from "./src/lib/lidarConfig";
import { lidarBridgePlugin } from "./lidarBridgePlugin";

export default defineConfig(({ mode }) => {
  const env = loadEnv(mode, process.cwd(), "VITE_");
  const robotBaseUrl = (
    env.VITE_ROBOT_BASE_URL || "http://orc-k2.local"
  ).replace(/\/$/, "");
  const radarUrl = lidarRadarUrl(env.VITE_LIDAR_RADAR_URL);

  try {
    const parsed = new URL(robotBaseUrl);
    if (!["http:", "https:"].includes(parsed.protocol)) {
      throw new Error("must use http or https");
    }
  } catch {
    throw new Error("VITE_ROBOT_BASE_URL must be a valid http(s) URL");
  }

  return {
    plugins: [react(), lidarBridgePlugin(radarUrl)],
    build: {
      assetsInlineLimit: (filePath) =>
        filePath.endsWith(".stl") ? false : undefined,
    },
    define: {
      __ROBOT_BASE_URL__: JSON.stringify(robotBaseUrl),
      __LIDAR_RADAR_URL__: JSON.stringify(radarUrl),
    },
    server: {
      fs: {
        allow: [
          searchForWorkspaceRoot(process.cwd()),
          resolve(
            process.cwd(),
            "../ros2_ws/src/vehicle_description/meshes/orc_k2",
          ),
        ],
      },
      host: "127.0.0.1",
      strictPort: true,
      proxy: {
        // Read-only radar health; /api/summary never holds off the idle stop.
        "/api/lidar/summary": {
          target: radarUrl,
          changeOrigin: true,
          rewrite: () => "/api/summary",
        },
        "/api/robot": {
          target: robotBaseUrl,
          changeOrigin: true,
          rewrite: (path) => path.replace(/^\/api\/robot/, ""),
        },
      },
    },
  };
});

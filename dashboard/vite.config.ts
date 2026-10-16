import { defineConfig, loadEnv } from "vite";
import react from "@vitejs/plugin-react";
import { lidarRadarUrl } from "./src/lib/lidarConfig";
import { lidarBridgePlugin } from "./lidarBridgePlugin";
import {
  gestureAuthorization,
  isMotionGesturePath,
  isTrustedSameOrigin,
} from "./viteProxyAuth";

const gestureProxyOriginGuard = {
  name: "gesture-proxy-origin-guard",
  configureServer(server: import("vite").ViteDevServer) {
    server.middlewares.use((request, response, next) => {
      if (!isMotionGesturePath(request.url || "/")) {
        next();
        return;
      }
      if (!isTrustedSameOrigin(request.headers)) {
        response.statusCode = 403;
        response.setHeader("Content-Type", "application/json");
        response.end('{"error":"same-origin dashboard request required"}');
        return;
      }
      next();
    });
  },
};

export default defineConfig(({ mode }) => {
  const env = loadEnv(mode, process.cwd(), "VITE_");
  const privateEnv = loadEnv(mode, process.cwd(), "ROBOT_");
  const robotBaseUrl = (
    env.VITE_ROBOT_BASE_URL || "http://orc-k2.local"
  ).replace(/\/$/, "");
  const gestureApiToken = privateEnv.ROBOT_GESTURE_API_TOKEN?.trim();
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
    plugins: [react(), gestureProxyOriginGuard, lidarBridgePlugin(radarUrl)],
    define: {
      __ROBOT_BASE_URL__: JSON.stringify(robotBaseUrl),
      __LIDAR_RADAR_URL__: JSON.stringify(
        radarUrl,
      ),
    },
    server: {
      host: "127.0.0.1",
      strictPort: true,
      proxy: {
        "/api/robot": {
          target: robotBaseUrl,
          changeOrigin: true,
          rewrite: (path) => path.replace(/^\/api\/robot/, ""),
          configure: (proxy) => {
            proxy.on("proxyReq", (proxyRequest, request) => {
              const authorization = gestureAuthorization(
                request.url || "/",
                request.headers,
                gestureApiToken,
              );
              if (authorization) {
                proxyRequest.setHeader("Authorization", authorization);
              }
            });
          },
        },
      },
    },
  };
});

import { defineConfig, loadEnv } from "vite";
import react from "@vitejs/plugin-react";
import { isTrustedMotionProxyRequest } from "./robotProxyAuth";

export default defineConfig(({ mode }) => {
  const env = loadEnv(mode, process.cwd(), "");
  const robotBaseUrl = (
    env.VITE_ROBOT_BASE_URL || "http://orc-k2.local"
  ).replace(/\/$/, "");
  const gestureToken = /^[0-9a-fA-F]{64}$/.test(env.ORC_GESTURE_TOKEN ?? "")
    ? env.ORC_GESTURE_TOKEN
    : "";

  try {
    const parsed = new URL(robotBaseUrl);
    if (!["http:", "https:"].includes(parsed.protocol)) {
      throw new Error("must use http or https");
    }
  } catch {
    throw new Error("VITE_ROBOT_BASE_URL must be a valid http(s) URL");
  }

  return {
    plugins: [react()],
    define: {
      __ROBOT_BASE_URL__: JSON.stringify(robotBaseUrl),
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
              proxyRequest.removeHeader("Authorization");
              if (gestureToken && isTrustedMotionProxyRequest(request)) {
                proxyRequest.setHeader(
                  "Authorization",
                  `Bearer ${gestureToken}`,
                );
              }
            });
          },
        },
      },
    },
  };
});

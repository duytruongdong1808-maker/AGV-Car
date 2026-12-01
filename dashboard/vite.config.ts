import { defineConfig, searchForWorkspaceRoot } from "vite";
import { resolve } from "node:path";
import react from "@vitejs/plugin-react";

export default defineConfig({
  plugins: [react()],
  build: {
    assetsInlineLimit: (filePath) =>
      filePath.endsWith(".stl") ? false : undefined,
  },
  server: {
    fs: {
      allow: [
        searchForWorkspaceRoot(process.cwd()),
        resolve(process.cwd(), "../ros2_ws/src/vehicle_description/meshes/orc_k2"),
      ],
    },
    host: "127.0.0.1",
    strictPort: true,
  },
});

import { createServer as createHttpServer } from "node:http";
import type { AddressInfo } from "node:net";
import { createServer as createViteServer } from "vite";
import { describe, expect, it } from "vitest";

const token = "0123456789abcdef".repeat(4);

describe("robot control proxy", () => {
  it("adds credentials only for same-origin motion and keeps stop anonymous", async () => {
    const received: Array<{ path: string; authorization: string | undefined }> = [];
    const robot = createHttpServer((request, response) => {
      received.push({
        path: request.url ?? "",
        authorization: request.headers.authorization,
      });
      const authorized = request.headers.authorization === `Bearer ${token}`;
      response.statusCode = request.url === "/gesture/stop" || authorized ? 202 : 401;
      response.end();
    });
    await new Promise<void>((resolve) => robot.listen(0, "127.0.0.1", resolve));
    const robotPort = (robot.address() as AddressInfo).port;
    const previousBase = process.env.VITE_ROBOT_BASE_URL;
    const previousToken = process.env.ORC_GESTURE_TOKEN;
    process.env.VITE_ROBOT_BASE_URL = `http://127.0.0.1:${robotPort}`;
    process.env.ORC_GESTURE_TOKEN = token;

    let vite: Awaited<ReturnType<typeof createViteServer>> | undefined;
    try {
      vite = await createViteServer({
        configFile: "vite.config.ts",
        logLevel: "silent",
        server: { host: "127.0.0.1", port: 0, strictPort: true },
      });
      await vite.listen();
      const vitePort = (vite.httpServer!.address() as AddressInfo).port;
      const url = `http://127.0.0.1:${vitePort}/api/robot`;
      const origin = `http://127.0.0.1:${vitePort}`;

      for (const [path, body] of [
        ["/gesture/mode", "camera"],
        ["/gesture/arm", ""],
        ["/gesture/cmd", "1"],
      ]) {
        const trusted = await fetch(`${url}${path}`, {
          method: "POST",
          headers: { Origin: origin, "Content-Type": "text/plain" },
          body,
        });
        expect(trusted.status).toBe(202);
      }

      const crossOrigin = await fetch(`${url}/gesture/cmd`, {
        method: "POST",
        headers: {
          Origin: "https://other.example",
          Authorization: "Bearer attacker-supplied",
          "Content-Type": "text/plain",
        },
        body: "1",
      });
      expect(crossOrigin.status).toBe(401);

      const stop = await fetch(`${url}/gesture/stop`, { method: "POST" });
      expect(stop.status).toBe(202);
      expect(received).toEqual([
        { path: "/gesture/mode", authorization: `Bearer ${token}` },
        { path: "/gesture/arm", authorization: `Bearer ${token}` },
        { path: "/gesture/cmd", authorization: `Bearer ${token}` },
        { path: "/gesture/cmd", authorization: undefined },
        { path: "/gesture/stop", authorization: undefined },
      ]);
    } finally {
      await vite?.close();
      await new Promise<void>((resolve) => robot.close(() => resolve()));
      if (previousBase === undefined) delete process.env.VITE_ROBOT_BASE_URL;
      else process.env.VITE_ROBOT_BASE_URL = previousBase;
      if (previousToken === undefined) delete process.env.ORC_GESTURE_TOKEN;
      else process.env.ORC_GESTURE_TOKEN = previousToken;
    }
  });
});

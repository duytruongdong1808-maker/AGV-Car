import {
  spawn,
  type ChildProcess,
  type SpawnOptions,
} from "node:child_process";
import { request } from "node:http";
import { delimiter, resolve } from "node:path";
import type { Plugin } from "vite";

type ProbeState = "ready" | "missing" | "occupied";
type Runtime = {
  probe: (url: string) => Promise<ProbeState>;
  start: (
    executable: string,
    args: string[],
    options: SpawnOptions,
  ) => ChildProcess;
};
type OwnedRadar = { stop: () => Promise<void> };

// Vite rebuilds/reimports its bundled config before closing the previous server.
// A module-local variable would lose ownership across that config reload.
const ownershipKey = Symbol.for("mecanum.dashboard.owned-lidar-radars");
const processState = globalThis as typeof globalThis & {
  [key: symbol]: Map<string, OwnedRadar> | undefined;
};
const ownedRadars = (processState[ownershipKey] ??= new Map<
  string,
  OwnedRadar
>());

/** Read-only discovery; never sends USB or motor commands. */
export function probeRadar(url: string): Promise<ProbeState> {
  return new Promise((done) => {
    let connected = false;
    let settled = false;
    const finish = (state: ProbeState) => {
      if (settled) return;
      settled = true;
      clearTimeout(deadline);
      done(state);
    };
    const req = request(
      new URL("/api/health", url),
      { family: 4 },
      (response) => {
        let body = "";
        response.setEncoding("utf8");
        response.on("data", (chunk: string) => {
          body += chunk;
          if (body.length > 4096) req.destroy();
        });
        response.on("end", () => {
          try {
            const health = JSON.parse(body) as Record<string, unknown>;
            finish(
              response.statusCode === 200 &&
                health.app === "lds02rr-radar" &&
                health.embed_protocol === "lds02rr-radar.v1" &&
                health.control_protocol === "lds02rr-radar-control.v2"
                ? "ready"
                : "occupied",
            );
          } catch {
            finish("occupied");
          }
        });
        response.on("error", () => finish("occupied"));
      },
    );
    req.on("socket", (socket) =>
      socket.once("connect", () => {
        connected = true;
      }),
    );
    req.on("error", () => finish(connected ? "occupied" : "missing"));
    const deadline = setTimeout(() => {
      finish(connected ? "occupied" : "missing");
      req.destroy();
    }, 600);
    req.end();
  });
}

/** Own only the child started here; leave an existing radar service untouched. */
export function lidarBridgePlugin(
  radarUrl: string,
  runtime: Runtime = { probe: probeRadar, start: spawn },
): Plugin {
  return {
    name: "local-lidar-bridge",
    apply: "serve",
    async configureServer(server) {
      if (server.config.mode === "test") return;
      const logger = server.config.logger;
      const port = new URL(radarUrl).port || "80";
      if (Number(port) === (server.config.server.port || 5173)) {
        throw new Error(
          "LiDAR radar and the main dashboard must use different ports",
        );
      }
      // Both allowed loopback hostnames address the same IPv4 radar port. Wait
      // for our previous child to actually close before probing/reusing it.
      await ownedRadars.get(port)?.stop();
      const initial = await runtime.probe(radarUrl);
      if (initial === "ready") {
        logger.info(`[LiDAR] Using existing radar at ${radarUrl}`);
        return;
      }
      if (initial === "occupied") {
        logger.warn(
          `[LiDAR] ${radarUrl} is occupied or runs an older radar. Stop that service or choose another VITE_LIDAR_RADAR_URL.`,
        );
        return;
      }
      const source = resolve(
        server.config.root,
        "../ros2_ws/src/vehicle_lidar",
      );
      const python =
        process.env.LIDAR_PYTHON ||
        (process.platform === "win32" ? "python" : "python3");
      const child = runtime.start(
        python,
        ["-m", "vehicle_lidar.radar", "--http-port", port, "--parent-stdin"],
        {
          cwd: resolve(server.config.root, ".."),
          windowsHide: true,
          stdio: ["pipe", "pipe", "pipe"],
          env: {
            ...process.env,
            PYTHONPATH: [source, process.env.PYTHONPATH]
              .filter(Boolean)
              .join(delimiter),
          },
        },
      );
      let failed = false;
      let stopped = false;
      let childClosed = false;
      let killTimer: ReturnType<typeof setTimeout> | undefined;
      let resolveClosed!: () => void;
      const closed = new Promise<void>((done) => {
        resolveClosed = done;
      });
      child.once("error", (error) => {
        failed = true;
        logger.warn(
          `[LiDAR] Could not start Python radar: ${error.message}. Install pyserial or set LIDAR_PYTHON.`,
        );
      });
      child.stdout?.on("data", (data: Buffer) =>
        logger.info(`[LiDAR] ${data.toString().trim()}`),
      );
      child.stderr?.on("data", (data: Buffer) =>
        logger.warn(`[LiDAR] ${data.toString().trim()}`),
      );
      const parentExit = () => child.stdin?.end();
      child.stdin?.on("error", () => {
        /* The child may have already exited. */
      });
      process.once("exit", parentExit);
      const stopOwned = () => {
        if (stopped) return closed;
        stopped = true;
        // EOF asks Python to shut down gracefully and disconnect USB. No token
        // or motor-control API is exposed to the dashboard/Vite process.
        child.stdin?.end();
        if (!childClosed && child.exitCode === null && !failed) {
          killTimer = setTimeout(() => child.kill(), 3500);
          killTimer.unref();
        }
        return closed;
      };
      const owner: OwnedRadar = { stop: stopOwned };
      ownedRadars.set(port, owner);
      server.httpServer?.once("close", stopOwned);
      child.once("close", (code) => {
        childClosed = true;
        if (killTimer) clearTimeout(killTimer);
        process.removeListener("exit", parentExit);
        server.httpServer?.removeListener("close", stopOwned);
        if (ownedRadars.get(port) === owner) ownedRadars.delete(port);
        if (!stopped && code !== 0)
          logger.warn(
            `[LiDAR] Radar exited (${code}); see the Python error above.`,
          );
        resolveClosed();
      });
      const deadline = Date.now() + 5000;
      while (!failed && child.exitCode === null && Date.now() < deadline) {
        if ((await runtime.probe(radarUrl)) === "ready") {
          logger.info(
            `[LiDAR] Ready at ${radarUrl}; USB stays disconnected until the operator connects.`,
          );
          return;
        }
        await new Promise((done) => setTimeout(done, 150));
      }
      logger.warn(
        `[LiDAR] Radar is unavailable at ${radarUrl}. The LiDAR tab will show recovery instructions.`,
      );
    },
  };
}

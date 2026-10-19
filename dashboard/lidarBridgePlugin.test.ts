import { EventEmitter } from "node:events";
import { createServer } from "node:http";
import type { ChildProcess, SpawnOptions } from "node:child_process";
import type { ViteDevServer } from "vite";
import { describe, expect, it, vi } from "vitest";
import { lidarBridgePlugin, probeRadar } from "./lidarBridgePlugin";

function fakeServer(port = 5174) {
  const httpServer = new EventEmitter();
  const info = vi.fn(),
    warn = vi.fn();
  const server = {
    config: {
      mode: "development",
      root: process.cwd(),
      server: { port },
      logger: { info, warn },
    },
    httpServer,
  };
  return { server: server as unknown as ViteDevServer, httpServer, info, warn };
}

async function configure(
  plugin: ReturnType<typeof lidarBridgePlugin>,
  server: ViteDevServer,
) {
  await (plugin.configureServer as (server: ViteDevServer) => Promise<void>)(
    server,
  );
}

function fakeChild(closeOnEnd = true) {
  const child = new EventEmitter() as EventEmitter & {
    exitCode: number | null;
    stdin: EventEmitter & { end: ReturnType<typeof vi.fn> };
    stdout: EventEmitter;
    stderr: EventEmitter;
    kill: ReturnType<typeof vi.fn>;
  };
  child.exitCode = null;
  const close = () => {
    if (child.exitCode !== null) return;
    child.exitCode = 0;
    child.emit("close", 0);
  };
  child.stdin = Object.assign(new EventEmitter(), {
    end: vi.fn(() => {
      if (closeOnEnd) close();
    }),
  });
  child.stdout = new EventEmitter();
  child.stderr = new EventEmitter();
  child.kill = vi.fn();
  return { child, process: child as unknown as ChildProcess, close };
}

describe("dashboard-owned radar startup", () => {
  it("reuses an existing compatible server without owning or stopping it", async () => {
    const context = fakeServer();
    const start = vi.fn();
    await configure(
      lidarBridgePlugin("http://127.0.0.1:18768/", {
        probe: vi.fn().mockResolvedValue("ready"),
        start,
      }),
      context.server,
    );
    context.httpServer.emit("close");
    expect(start).not.toHaveBeenCalled();
    expect(context.info).toHaveBeenCalledWith(
      expect.stringContaining("existing radar"),
    );
  });

  it("does not replace an occupied or older service", async () => {
    const context = fakeServer();
    const start = vi.fn();
    await configure(
      lidarBridgePlugin("http://127.0.0.1:18768/", {
        probe: vi.fn().mockResolvedValue("occupied"),
        start,
      }),
      context.server,
    );
    expect(start).not.toHaveBeenCalled();
    expect(context.warn).toHaveBeenCalledWith(
      expect.stringContaining("occupied"),
    );
  });

  it("starts only a listening bridge and closes its own stdin on dashboard shutdown", async () => {
    const context = fakeServer();
    const child = new EventEmitter() as EventEmitter & {
      exitCode: number | null;
      stdin: EventEmitter & { end: () => void };
      stdout: EventEmitter;
      stderr: EventEmitter;
      kill: () => void;
    };
    child.exitCode = null;
    child.stdin = Object.assign(new EventEmitter(), {
      end: vi.fn(() => {
        child.exitCode = 0;
        child.emit("close", 0);
      }),
    });
    child.stdout = new EventEmitter();
    child.stderr = new EventEmitter();
    child.kill = vi.fn();
    const start = vi
      .fn<
        (exe: string, args: string[], options: SpawnOptions) => ChildProcess
      >()
      .mockReturnValue(child as unknown as ChildProcess);
    const probe = vi
      .fn()
      .mockResolvedValueOnce("missing")
      .mockResolvedValue("ready");
    await configure(
      lidarBridgePlugin("http://127.0.0.1:18768/", { probe, start }),
      context.server,
    );
    expect(start).toHaveBeenCalledOnce();
    const [, args, options] = start.mock.calls[0]!;
    expect(args).toEqual([
      "-m",
      "vehicle_lidar.radar",
      "--http-port",
      "18768",
      "--parent-stdin",
    ]);
    expect(args).not.toContain("--port");
    expect(args).not.toContain("--start");
    expect(options.windowsHide).toBe(true);
    expect(options.env?.PYTHONPATH).toContain("vehicle_lidar");
    context.httpServer.emit("close");
    expect(child.stdin.end).toHaveBeenCalledOnce();
    expect(child.kill).not.toHaveBeenCalled();
  });

  it("rejects a radar URL that would embed the dashboard into itself", async () => {
    const context = fakeServer(18768);
    const start = vi.fn();
    await expect(
      configure(
        lidarBridgePlugin("http://127.0.0.1:18768/", {
          probe: vi.fn(),
          start,
        }),
        context.server,
      ),
    ).rejects.toThrow("different ports");
    expect(start).not.toHaveBeenCalled();
  });

  it("awaits its old child across config reimports before probing the replacement server", async () => {
    const previousServer = fakeServer();
    const nextServer = fakeServer();
    const previous = fakeChild(false);
    const replacement = fakeChild();
    try {
      await configure(
        lidarBridgePlugin("http://127.0.0.1:18768/", {
          probe: vi
            .fn()
            .mockResolvedValueOnce("missing")
            .mockResolvedValue("ready"),
          start: vi.fn().mockReturnValue(previous.process),
        }),
        previousServer.server,
      );

      // Vite imports the new bundled config and runs configureServer BEFORE
      // closing the old HTTP server. Ownership must survive that module reload.
      vi.resetModules();
      const reloaded = await import("./lidarBridgePlugin");
      const probe = vi
        .fn()
        .mockResolvedValueOnce("missing")
        .mockResolvedValue("ready");
      const start = vi.fn().mockReturnValue(replacement.process);
      const configuring = configure(
        reloaded.lidarBridgePlugin("http://localhost:18768/", {
          probe,
          start,
        }),
        nextServer.server,
      );
      expect(previous.child.stdin.end).toHaveBeenCalledOnce();
      // EOF is asynchronous in Python; merely requesting shutdown is not enough.
      expect(probe).not.toHaveBeenCalled();
      expect(start).not.toHaveBeenCalled();
      previous.close();
      await configuring;
      expect(start).toHaveBeenCalledOnce();
      expect(nextServer.info).toHaveBeenCalledWith(
        expect.stringContaining("Ready at"),
      );
      expect(nextServer.info).not.toHaveBeenCalledWith(
        expect.stringContaining("existing radar"),
      );

      // Vite now closes the previous HTTP server. Its old handler must not stop
      // the newly-owned child, even though both generations used the same port.
      previousServer.httpServer.emit("close");
      expect(replacement.child.stdin.end).not.toHaveBeenCalled();
      nextServer.httpServer.emit("close");
      expect(replacement.child.stdin.end).toHaveBeenCalledOnce();
      expect(previous.child.kill).not.toHaveBeenCalled();
      expect(replacement.child.kill).not.toHaveBeenCalled();
    } finally {
      previous.close();
      nextServer.httpServer.emit("close");
      replacement.close();
    }
  });
});

describe("read-only health discovery", () => {
  it("recognizes only the matching embed protocol over localhost IPv4", async () => {
    let matching = true;
    const server = createServer((_request, response) => {
      response.setHeader("Content-Type", "application/json");
      response.end(
        JSON.stringify({
          app: "lds02rr-radar",
          embed_protocol: matching ? "lds02rr-radar.v1" : undefined,
          control_protocol: matching ? "lds02rr-radar-control.v2" : undefined,
        }),
      );
    });
    await new Promise<void>((done) => server.listen(0, "127.0.0.1", done));
    try {
      const address = server.address();
      if (!address || typeof address === "string")
        throw new Error("Missing port");
      const url = `http://localhost:${address.port}/`;
      expect(await probeRadar(url)).toBe("ready");
      matching = false;
      expect(await probeRadar(url)).toBe("occupied");
      matching = true;
      const oldControlServer = createServer((_request, response) => {
        response.setHeader("Content-Type", "application/json");
        response.end(
          JSON.stringify({
            app: "lds02rr-radar",
            embed_protocol: "lds02rr-radar.v1",
          }),
        );
      });
      await new Promise<void>((done) =>
        oldControlServer.listen(0, "127.0.0.1", done),
      );
      const oldAddress = oldControlServer.address();
      if (!oldAddress || typeof oldAddress === "string")
        throw new Error("Missing old radar port");
      try {
        expect(await probeRadar(`http://localhost:${oldAddress.port}/`)).toBe(
          "occupied",
        );
      } finally {
        await new Promise<void>((done) => oldControlServer.close(() => done()));
      }
    } finally {
      await new Promise<void>((done) => server.close(() => done()));
    }
  });
});

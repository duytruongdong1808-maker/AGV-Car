import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import {
  connectRosGateway,
  reconnectDelayMs,
  type RosGatewaySocket,
} from "./rosGatewayConnection";

class FakeSocket implements RosGatewaySocket {
  sent: string[] = [];
  closed = false;
  private listeners: Record<string, Array<(event: never) => void>> = {};

  addEventListener(type: string, listener: (event: never) => void) {
    (this.listeners[type] ??= []).push(listener);
  }
  send(data: string) {
    this.sent.push(data);
  }
  close() {
    this.closed = true;
  }
  emit(type: string, event: unknown = {}) {
    for (const listener of this.listeners[type] ?? []) listener(event as never);
  }
}

function nth(sockets: FakeSocket[], index: number): FakeSocket {
  const socket = sockets[index];
  if (!socket) throw new Error(`socket ${index} was not created`);
  return socket;
}

function setup() {
  const sockets: FakeSocket[] = [];
  const handlers = {
    onConnected: vi.fn(),
    onMessage: vi.fn(),
    onDisconnected: vi.fn(),
  };
  const stop = connectRosGateway({
    url: "ws://127.0.0.1:8765/ws",
    handlers,
    createSocket: () => {
      const socket = new FakeSocket();
      sockets.push(socket);
      return socket;
    },
  });
  return { sockets, handlers, stop };
}

const connectAck = JSON.stringify({
  type: "ack",
  requestId: "connect",
  ok: true,
});

describe("ROS gateway reconnect", () => {
  beforeEach(() => vi.useFakeTimers());
  afterEach(() => vi.useRealTimers());

  it("backs off exponentially up to a cap", () => {
    expect(reconnectDelayMs(0)).toBe(500);
    expect(reconnectDelayMs(1)).toBe(1_000);
    expect(reconnectDelayMs(3)).toBe(4_000);
    expect(reconnectDelayMs(10)).toBe(10_000);
  });

  it("reconnects on a new socket after a network drop", () => {
    const { sockets, handlers, stop } = setup();
    nth(sockets, 0).emit("message", { data: connectAck });
    expect(handlers.onConnected).toHaveBeenCalledTimes(1);
    expect(nth(sockets, 0).sent).toEqual([]);

    nth(sockets, 0).emit("close", { code: 1006 });
    expect(handlers.onDisconnected).toHaveBeenLastCalledWith(
      expect.stringContaining("Reconnecting"),
      500,
    );
    vi.advanceTimersByTime(499);
    expect(sockets).toHaveLength(1);
    vi.advanceTimersByTime(1);
    expect(sockets).toHaveLength(2);

    nth(sockets, 1).emit("message", { data: connectAck });
    expect(handlers.onConnected).toHaveBeenCalledTimes(2);
    stop();
  });

  it("grows the delay across failed attempts and resets it after connecting", () => {
    const { sockets, handlers, stop } = setup();
    nth(sockets, 0).emit("close", { code: 1006 });
    vi.advanceTimersByTime(500);
    nth(sockets, 1).emit("close", { code: 1006 });
    expect(handlers.onDisconnected).toHaveBeenLastCalledWith(
      expect.any(String),
      1_000,
    );
    vi.advanceTimersByTime(1_000);
    nth(sockets, 2).emit("message", { data: connectAck });
    nth(sockets, 2).emit("close", { code: 1001 });
    expect(handlers.onDisconnected).toHaveBeenLastCalledWith(
      expect.any(String),
      500,
    );
    stop();
  });

  it("never keeps two sockets alive at once", () => {
    const { sockets, stop } = setup();
    for (let index = 0; index < 4; index += 1) {
      nth(sockets, index).emit("close", { code: 1006 });
      vi.advanceTimersByTime(reconnectDelayMs(index));
    }
    expect(sockets).toHaveLength(5);
    // Late events from a replaced socket must not schedule another attempt.
    nth(sockets, 0).emit("close", { code: 1006 });
    vi.advanceTimersByTime(20_000);
    expect(sockets).toHaveLength(5);
    stop();
  });

  it("cancels a pending reconnect on cleanup", () => {
    const { sockets, handlers, stop } = setup();
    nth(sockets, 0).emit("close", { code: 1006 });
    stop();
    vi.advanceTimersByTime(60_000);
    expect(sockets).toHaveLength(1);
    expect(handlers.onDisconnected).toHaveBeenCalledTimes(1);
  });

  it("forwards other frames to the snapshot handler", () => {
    const { sockets, handlers, stop } = setup();
    nth(sockets, 0).emit("message", { data: "{not json" });
    expect(handlers.onMessage).toHaveBeenCalledWith("{not json");
    stop();
  });
});

describe("ROS gateway commands", () => {
  it("sends commands only on a connected socket", () => {
    const { sockets, stop } = setup();
    expect(stop.send({ type: "lidar_motor" })).toBe(false);
    nth(sockets, 0).emit("message", { data: connectAck });
    expect(stop.send({ type: "lidar_motor", action: "start" })).toBe(true);
    expect(JSON.parse(nth(sockets, 0).sent.at(-1) ?? "null")).toEqual({
      type: "lidar_motor",
      action: "start",
    });
    nth(sockets, 0).emit("close", { code: 1006 });
    expect(stop.send({ type: "lidar_motor" })).toBe(false);
    stop();
  });
});

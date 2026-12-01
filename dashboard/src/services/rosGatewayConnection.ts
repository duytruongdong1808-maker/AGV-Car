const RECONNECT_BASE_MS = 500;
const RECONNECT_MAX_MS = 10_000;

/** Exponential backoff for reconnect attempt `attempt` (0-based), capped. */
export function reconnectDelayMs(attempt: number): number {
  return Math.min(
    RECONNECT_MAX_MS,
    RECONNECT_BASE_MS * 2 ** Math.max(0, attempt),
  );
}

interface ConnectAck {
  type?: string;
  requestId?: string;
}

export interface RosGatewayHandlers {
  onConnected: () => void;
  onMessage: (data: unknown) => void;
  /** The socket closed; a reconnect is scheduled in `retryInMs`. */
  onDisconnected: (error: string, retryInMs: number) => void;
}

export interface RosGatewaySocket {
  send: (data: string) => void;
  close: () => void;
  addEventListener(
    type: "message",
    listener: (event: { data: unknown }) => void,
  ): void;
  addEventListener(
    type: "close",
    listener: (event: { code: number }) => void,
  ): void;
}

/** Call to stop reconnecting; `send` writes a command once connected. */
export type RosGatewayController = (() => void) & {
  send: (message: Record<string, unknown>) => boolean;
};

export interface RosGatewayOptions {
  url: string;
  handlers: RosGatewayHandlers;
  createSocket?: (url: string) => RosGatewaySocket;
}

/**
 * Keep at most one gateway socket open, reconnecting with backoff after
 * network drops. Returns a cleanup that stops reconnecting.
 */
export function connectRosGateway({
  url,
  handlers,
  createSocket = (target) => new WebSocket(target),
}: RosGatewayOptions): RosGatewayController {
  let stopped = false;
  let connected = false;
  let attempt = 0;
  let socket: RosGatewaySocket | null = null;
  let retryTimer: ReturnType<typeof setTimeout> | undefined;

  const open = () => {
    if (stopped) return;
    const current = createSocket(url);
    socket = current;

    current.addEventListener("message", (event) => {
      if (stopped || socket !== current) return;
      let message: ConnectAck | null = null;
      try {
        message = JSON.parse(String(event.data)) as ConnectAck | null;
      } catch {
        // Malformed frames are reported through onMessage below.
      }
      // The gateway acknowledges the session before its first snapshot.
      if (message?.type === "ack" && message.requestId === "connect") {
        attempt = 0;
        connected = true;
        handlers.onConnected();
        return;
      }
      handlers.onMessage(event.data);
    });
    current.addEventListener("close", () => {
      if (stopped || socket !== current) return;
      socket = null;
      connected = false;
      const delay = reconnectDelayMs(attempt);
      attempt += 1;
      handlers.onDisconnected(
        `ROS gateway disconnected. Reconnecting in ${Math.ceil(delay / 1_000)}s.`,
        delay,
      );
      retryTimer = setTimeout(open, delay);
    });
  };

  open();
  const close = () => {
    stopped = true;
    if (retryTimer) clearTimeout(retryTimer);
    socket?.close();
    socket = null;
  };
  return Object.assign(close, {
    /** Sends one command on the connected socket; false if none. */
    send: (message: Record<string, unknown>) => {
      if (stopped || !connected || !socket) return false;
      socket.send(JSON.stringify(message));
      return true;
    },
  });
}

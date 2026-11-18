/** Close code the gateway uses for a missing or rejected session token. */
export const AUTH_FAILURE_CLOSE_CODE = 4401;
const RECONNECT_BASE_MS = 500;
const RECONNECT_MAX_MS = 10_000;

/** Exponential backoff for reconnect attempt `attempt` (0-based), capped. */
export function reconnectDelayMs(attempt: number): number {
  return Math.min(
    RECONNECT_MAX_MS,
    RECONNECT_BASE_MS * 2 ** Math.max(0, attempt),
  );
}

interface AuthAck {
  type?: string;
  requestId?: string;
  ok?: boolean;
}

export interface RosGatewayHandlers {
  onAuthenticated: () => void;
  onMessage: (data: unknown) => void;
  /**
   * The socket closed. `retryInMs` is null when reconnecting cannot help,
   * e.g. the gateway rejected this page's session token.
   */
  onDisconnected: (error: string, retryInMs: number | null) => void;
}

export interface RosGatewaySocket {
  send: (data: string) => void;
  close: () => void;
  addEventListener(type: "open", listener: () => void): void;
  addEventListener(
    type: "message",
    listener: (event: { data: unknown }) => void,
  ): void;
  addEventListener(
    type: "close",
    listener: (event: { code: number }) => void,
  ): void;
}

/** Call to stop reconnecting; `send` writes a command once authenticated. */
export type RosGatewayController = (() => void) & {
  send: (message: Record<string, unknown>) => boolean;
};

export interface RosGatewayOptions {
  url: string;
  token: string;
  handlers: RosGatewayHandlers;
  createSocket?: (url: string) => RosGatewaySocket;
}

/**
 * Keep at most one authenticated gateway socket open, reconnecting with
 * backoff after network drops. Returns a cleanup that stops reconnecting.
 */
export function connectRosGateway({
  url,
  token,
  handlers,
  createSocket = (target) => new WebSocket(target),
}: RosGatewayOptions): RosGatewayController {
  let stopped = false;
  let authenticated = false;
  let attempt = 0;
  let socket: RosGatewaySocket | null = null;
  let retryTimer: ReturnType<typeof setTimeout> | undefined;

  const open = () => {
    if (stopped) return;
    const current = createSocket(url);
    socket = current;
    let authRejected = false;

    current.addEventListener("open", () => {
      current.send(JSON.stringify({ type: "authenticate", token }));
    });
    current.addEventListener("message", (event) => {
      if (stopped || socket !== current) return;
      let message: AuthAck | null = null;
      try {
        message = JSON.parse(String(event.data)) as AuthAck | null;
      } catch {
        // Malformed frames are reported through onMessage below.
      }
      if (message?.type === "ack" && message.requestId === "authenticate") {
        if (message.ok) {
          attempt = 0;
          authenticated = true;
          handlers.onAuthenticated();
        } else {
          authRejected = true;
          current.close();
        }
        return;
      }
      handlers.onMessage(event.data);
    });
    current.addEventListener("close", (event) => {
      if (stopped || socket !== current) return;
      socket = null;
      authenticated = false;
      if (authRejected || event.code === AUTH_FAILURE_CLOSE_CODE) {
        handlers.onDisconnected(
          "ROS gateway rejected the session token. Open the dashboard URL printed by the running gateway.",
          null,
        );
        return;
      }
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
    /** Sends one command on the authenticated socket; false if none. */
    send: (message: Record<string, unknown>) => {
      if (stopped || !authenticated || !socket) return false;
      socket.send(JSON.stringify(message));
      return true;
    },
  });
}

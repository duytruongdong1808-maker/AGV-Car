type RequestHeaders = {
  origin?: string;
  host?: string;
  "sec-fetch-site"?: string;
};

const MOTION_GESTURE_PATHS = new Set([
  "/gesture/mode",
  "/gesture/arm",
  "/gesture/cmd",
]);
const LOOPBACK_HOSTS = new Set(["localhost", "127.0.0.1", "[::1]"]);

export function isMotionGesturePath(requestUrl: string): boolean {
  let pathname = requestUrl.split("?", 1)[0] || "/";
  if (pathname.startsWith("/api/robot/")) {
    pathname = pathname.slice("/api/robot".length);
  }
  return MOTION_GESTURE_PATHS.has(pathname);
}

export function isTrustedSameOrigin(headers: RequestHeaders): boolean {
  const { origin, host } = headers;
  if (!origin || !host) return false;
  if (headers["sec-fetch-site"] && headers["sec-fetch-site"] !== "same-origin") {
    return false;
  }

  try {
    const parsed = new URL(origin);
    return (
      parsed.origin === origin &&
      LOOPBACK_HOSTS.has(parsed.hostname.toLowerCase()) &&
      parsed.host.toLowerCase() === host.toLowerCase()
    );
  } catch {
    return false;
  }
}

export function gestureAuthorization(
  requestUrl: string,
  headers: RequestHeaders,
  token: string | undefined,
): string | null {
  if (
    !isMotionGesturePath(requestUrl) ||
    !isTrustedSameOrigin(headers) ||
    !token
  ) {
    return null;
  }
  return `Bearer ${token}`;
}

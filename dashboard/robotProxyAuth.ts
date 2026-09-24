const controlPaths = new Set([
  "/gesture/mode",
  "/gesture/arm",
  "/gesture/cmd",
]);

interface ProxyRequest {
  method?: string;
  url?: string;
  headers: { host?: string; origin?: string };
}

export function isTrustedMotionProxyRequest(request: ProxyRequest): boolean {
  if (request.method !== "POST") return false;

  let path: string;
  try {
    path = new URL(request.url ?? "/", "http://localhost").pathname;
  } catch {
    return false;
  }
  if (!controlPaths.has(path)) return false;

  const host = request.headers.host;
  if (!host || !/^(127\.0\.0\.1|localhost):[1-9]\d*$/.test(host)) {
    return false;
  }
  return request.headers.origin === `http://${host}`;
}

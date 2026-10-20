export function isRadarReadyMessage(
  event: Pick<MessageEvent, "origin" | "source" | "data">,
  expectedOrigin: string,
  frameWindow: Window | null,
): boolean {
  return (
    frameWindow !== null &&
    event.origin === expectedOrigin &&
    event.source === frameWindow &&
    typeof event.data === "object" &&
    event.data !== null &&
    event.data.type === "lds02rr-radar:ready"
  );
}

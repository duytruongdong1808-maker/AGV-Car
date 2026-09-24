import { describe, expect, it } from "vitest";
import { isTrustedMotionProxyRequest } from "./robotProxyAuth";

const trusted = {
  method: "POST",
  url: "/gesture/cmd",
  headers: {
    host: "127.0.0.1:5173",
    origin: "http://127.0.0.1:5173",
  },
};

describe("robot control proxy origin", () => {
  it("allows exact same-origin motion requests", () => {
    expect(isTrustedMotionProxyRequest(trusted)).toBe(true);
    expect(
      isTrustedMotionProxyRequest({ ...trusted, url: "/gesture/mode?source=ui" }),
    ).toBe(true);
    expect(
      isTrustedMotionProxyRequest({ ...trusted, url: "/gesture/arm" }),
    ).toBe(true);
  });

  it("does not attach a token to cross-origin or untrusted-host requests", () => {
    expect(
      isTrustedMotionProxyRequest({
        ...trusted,
        headers: { ...trusted.headers, origin: "https://other.example" },
      }),
    ).toBe(false);
    expect(
      isTrustedMotionProxyRequest({
        ...trusted,
        headers: { host: "robot.example:5173", origin: "http://robot.example:5173" },
      }),
    ).toBe(false);
    expect(
      isTrustedMotionProxyRequest({ ...trusted, headers: { host: "127.0.0.1:5173" } }),
    ).toBe(false);
  });

  it("does not attach a token to read-only, stop, or alternate paths", () => {
    expect(isTrustedMotionProxyRequest({ ...trusted, method: "GET" })).toBe(false);
    expect(
      isTrustedMotionProxyRequest({ ...trusted, url: "/gesture/stop" }),
    ).toBe(false);
    expect(
      isTrustedMotionProxyRequest({ ...trusted, url: "/gesture/%63md" }),
    ).toBe(false);
    expect(
      isTrustedMotionProxyRequest({ ...trusted, url: "/gesture/cmd/extra" }),
    ).toBe(false);
  });
});

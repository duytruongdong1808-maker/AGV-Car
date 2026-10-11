import { describe, expect, it } from "vitest";
import {
  gestureAuthorization,
  isMotionGesturePath,
  isTrustedSameOrigin,
} from "./viteProxyAuth";

const token = "test-token-that-is-never-added-to-the-client-bundle";
const localHeaders = {
  origin: "http://127.0.0.1:5173",
  host: "127.0.0.1:5173",
  "sec-fetch-site": "same-origin",
};

describe("Vite gesture proxy authorization", () => {
  it("authorizes only same-origin loopback gesture enable and command routes", () => {
    expect(isTrustedSameOrigin(localHeaders)).toBe(true);
    expect(isMotionGesturePath("/api/robot/gesture/cmd?frame=1")).toBe(true);
    expect(
      gestureAuthorization("/api/robot/gesture/cmd", localHeaders, token),
    ).toBe(`Bearer ${token}`);
    expect(
      gestureAuthorization("/gesture/mode", localHeaders, token),
    ).toBe(`Bearer ${token}`);
    expect(
      gestureAuthorization("/gesture/arm", localHeaders, token),
    ).toBe(`Bearer ${token}`);
  });

  it("rejects foreign origins before token injection", () => {
    const foreignHeaders = {
      origin: "http://evil.example",
      host: "127.0.0.1:5173",
      "sec-fetch-site": "cross-site",
    };
    expect(isTrustedSameOrigin(foreignHeaders)).toBe(false);
    expect(
      gestureAuthorization("/api/robot/gesture/cmd", foreignHeaders, token),
    ).toBeNull();
  });

  it("does not attach the token to status or the unauthenticated stop route", () => {
    expect(gestureAuthorization("/status", localHeaders, token)).toBeNull();
    expect(
      gestureAuthorization("/gesture/stop", localHeaders, token),
    ).toBeNull();
  });
});

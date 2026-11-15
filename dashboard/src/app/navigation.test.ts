import { expect, it } from "vitest";
import { NAV_ITEMS } from "./navigation";

it("offers exactly five destinations", () => {
  expect(NAV_ITEMS.map((item) => item.key)).toEqual([
    "overview",
    "control",
    "details",
    "lidar",
    "settings",
  ]);
});

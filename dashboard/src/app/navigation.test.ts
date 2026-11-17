import { expect, it } from "vitest";
import { NAV_ITEMS } from "./navigation";

it("offers exactly four destinations", () => {
  expect(NAV_ITEMS.map((item) => item.key)).toEqual([
    "overview",
    "details",
    "lidar",
    "settings",
  ]);
});

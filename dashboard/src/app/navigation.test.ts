import { expect, it } from "vitest";
import { NAV_ITEMS, navItem } from "./navigation";

it("offers five destinations with Map second", () => {
  expect(NAV_ITEMS.map((item) => item.key)).toEqual([
    "overview",
    "map",
    "details",
    "lidar",
    "settings",
  ]);
  expect(navItem("map")).toEqual({ key: "map", label: "Map", icon: "map" });
});

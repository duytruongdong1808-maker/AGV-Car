import type { IconName } from "../components/Icon";

export type PageKey = "overview" | "map" | "details" | "lidar" | "settings";

export interface NavItem {
  key: PageKey;
  label: string;
  icon: IconName;
}

export const NAV_ITEMS: NavItem[] = [
  {
    key: "overview",
    label: "Overview",
    icon: "overview",
  },
  { key: "map", label: "Map", icon: "map" },
  {
    key: "details",
    label: "Details",
    icon: "telemetry",
  },
  {
    key: "lidar",
    label: "LiDAR",
    icon: "lidar",
  },
  {
    key: "settings",
    label: "Settings",
    icon: "settings",
  },
];

export function navItem(key: PageKey): NavItem {
  return NAV_ITEMS.find((item) => item.key === key) ?? NAV_ITEMS[0]!;
}

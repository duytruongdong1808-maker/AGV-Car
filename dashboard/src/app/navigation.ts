import type { IconName } from "../components/Icon";

export type PageKey =
  "overview" | "control" | "telemetry" | "hardware" | "lidar" | "settings";

export interface NavItem {
  key: PageKey;
  label: string;
  icon: IconName;
  description: string;
}

export const NAV_ITEMS: NavItem[] = [
  {
    key: "overview",
    label: "Overview",
    icon: "overview",
    description: "Live status, map, motion and health at a glance.",
  },
  {
    key: "control",
    label: "Manual control",
    icon: "control",
    description:
      "Check each interlock, select Camera when ready, monitor the drive lease, or return to PS4.",
  },
  {
    key: "telemetry",
    label: "Telemetry",
    icon: "telemetry",
    description: "Measured velocity, commands, odometry pose and trends.",
  },
  {
    key: "hardware",
    label: "Hardware",
    icon: "diagnostics",
    description:
      "Sensor readiness, encoders, motor output, faults and ESP32 resources.",
  },
  {
    key: "lidar",
    label: "LiDAR",
    icon: "lidar",
    description: "LDS02RR radar · dedicated USB · TB6612 PWM on Grove D5 / GPIO8, TX on D6 / GPIO9.",
  },
  {
    key: "settings",
    label: "Settings",
    icon: "settings",
    description: "Robot endpoint and polling configuration.",
  },
];

export function navItem(key: PageKey): NavItem {
  return NAV_ITEMS.find((item) => item.key === key) ?? NAV_ITEMS[0]!;
}

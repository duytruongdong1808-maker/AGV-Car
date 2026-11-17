import type { SVGProps } from "react";

export type IconName =
  | "overview"
  | "control"
  | "telemetry"
  | "sensors"
  | "lidar"
  | "odometry"
  | "diagnostics"
  | "settings"
  | "robot"
  | "battery"
  | "wifi"
  | "gamepad"
  | "imu"
  | "motor"
  | "activity"
  | "encoder"
  | "compass"
  | "menu"
  | "close"
  | "check"
  | "alert"
  | "arrow"
  | "clock"
  | "server"
  | "info";

const paths: Record<IconName, string> = {
  overview: "M3 3h7v7H3z M14 3h7v4h-7z M14 10h7v11h-7z M3 14h7v7H3z",
  control:
    "M6 12h.01 M18 12h.01 M12 8v8 M8 12h8 M3 7a2 2 0 0 1 2-2h14a2 2 0 0 1 2 2v10a2 2 0 0 1-2 2h-3l-3-3h-2l-3 3H5a2 2 0 0 1-2-2z",
  telemetry: "M4 19V9 M10 19V4 M16 19v-7 M22 19H2",
  sensors:
    "M12 8a4 4 0 1 0 0 8 4 4 0 0 0 0-8z M5.6 5.6a9 9 0 0 0 0 12.8 M18.4 5.6a9 9 0 0 1 0 12.8 M2.8 2.8a13 13 0 0 0 0 18.4 M21.2 2.8a13 13 0 0 1 0 18.4",
  odometry: "m3 6 6-3 6 3 6-3v15l-6 3-6-3-6 3z M9 3v15 M15 6v15",
  lidar:
    "M12 12 19 5 M12 3a9 9 0 1 0 9 9 M12 7a5 5 0 1 0 5 5 M12 11a1 1 0 1 0 0 2 1 1 0 0 0 0-2z",
  diagnostics: "M12 3 2.8 20h18.4L12 3z M12 9v5 M12 17h.01",
  settings:
    "M12.22 2h-.44a2 2 0 0 0-2 2v.18a2 2 0 0 1-1 1.73l-.43.25a2 2 0 0 1-2 0l-.15-.08a2 2 0 0 0-2.73.73l-.22.38a2 2 0 0 0 .73 2.73l.15.1a2 2 0 0 1 1 1.72v.51a2 2 0 0 1-1 1.74l-.15.09a2 2 0 0 0-.73 2.73l.22.38a2 2 0 0 0 2.73.73l.15-.08a2 2 0 0 1 2 0l.43.25a2 2 0 0 1 1 1.73V20a2 2 0 0 0 2 2h.44a2 2 0 0 0 2-2v-.18a2 2 0 0 1 1-1.73l.43-.25a2 2 0 0 1 2 0l.15.08a2 2 0 0 0 2.73-.73l.22-.39a2 2 0 0 0-.73-2.73l-.15-.08a2 2 0 0 1-1-1.74v-.5a2 2 0 0 1 1-1.74l.15-.09a2 2 0 0 0 .73-2.73l-.22-.38a2 2 0 0 0-2.73-.73l-.15.08a2 2 0 0 1-2 0l-.43-.25a2 2 0 0 1-1-1.73V4a2 2 0 0 0-2-2z M12 9a3 3 0 1 0 0 6 3 3 0 0 0 0-6z",
  robot:
    "M8 3h8 M12 3v4 M5 8h14a2 2 0 0 1 2 2v8a2 2 0 0 1-2 2H5a2 2 0 0 1-2-2v-8a2 2 0 0 1 2-2z M8 13h.01 M16 13h.01 M9 17h6",
  battery:
    "M4 7h15a2 2 0 0 1 2 2v7a2 2 0 0 1-2 2H4a2 2 0 0 1-2-2V9a2 2 0 0 1 2-2z M22 10v5 M6 10h8v5H6z",
  wifi: "M2 8.8a16 16 0 0 1 20 0 M5 12a11 11 0 0 1 14 0 M8.5 15.5a6 6 0 0 1 7 0 M12 19h.01",
  gamepad:
    "M6 12h4 M8 10v4 M16 11h.01 M18 13h.01 M5 7h14a3 3 0 0 1 2.9 3.8l-1.2 4.4a2 2 0 0 1-3.3 1l-2.3-2.2h-6l-2.3 2.2a2 2 0 0 1-3.3-1l-1.2-4.4A3 3 0 0 1 5 7z",
  imu: "M8 3v3 M16 3v3 M8 18v3 M16 18v3 M3 8h3 M3 16h3 M18 8h3 M18 16h3 M7 6h10a2 2 0 0 1 2 2v8a2 2 0 0 1-2 2H7a2 2 0 0 1-2-2V8a2 2 0 0 1 2-2z M9 10h6v4H9z",
  motor:
    "M12 8a4 4 0 1 0 0 8 4 4 0 0 0 0-8z M12 2v3 M12 19v3 M4.9 4.9 7 7 M17 17l2.1 2.1 M2 12h3 M19 12h3 M4.9 19.1 7 17 M17 7l2.1-2.1",
  activity: "M2 12h4l3-8 5 16 3-8h5",
  encoder: "M4 19V5 M4 5h16 M4 10h10 M4 15h16 M20 5v14",
  compass: "M12 22s8-4 8-11V5l-8-3-8 3v6c0 7 8 11 8 11z M15 9l-2 4-4 2 2-4z",
  menu: "M4 6h16 M4 12h16 M4 18h16",
  close: "m6 6 12 12 M18 6 6 18",
  check: "m5 12 4 4L19 6",
  alert:
    "M12 8v5 M12 17h.01 M10.3 3.8 1.8 18.2A2 2 0 0 0 3.5 21h17a2 2 0 0 0 1.7-2.8L13.7 3.8a2 2 0 0 0-3.4 0z",
  arrow: "M5 12h14 M12 5l7 7-7 7",
  clock: "M12 8v4l3 2 M22 12a10 10 0 1 1-20 0 10 10 0 0 1 20 0z",
  server: "M4 4h16v6H4z M4 14h16v6H4z M7 7h.01 M7 17h.01 M11 7h6 M11 17h6",
  info: "M12 16v-4 M12 8h.01 M22 12a10 10 0 1 1-20 0 10 10 0 0 1 20 0z",
};

export function Icon({
  name,
  size = 20,
  ...props
}: SVGProps<SVGSVGElement> & { name: IconName; size?: number }) {
  return (
    <svg
      aria-hidden="true"
      width={size}
      height={size}
      viewBox="0 0 24 24"
      fill="none"
      stroke="currentColor"
      strokeWidth="1.8"
      strokeLinecap="round"
      strokeLinejoin="round"
      {...props}
    >
      <path d={paths[name]} />
    </svg>
  );
}

# AGV car Control Dashboard

Local dashboard for the AGV car mecanum robot. It reads the ESP32-S3 `GET /status`
endpoint and provides camera-based gesture control through the
authenticated ESP32 routes. When served by the existing ROS 2 gateway with its
private `#token=...` session URL, the dashboard reads read-only gateway
WebSocket snapshots instead.

## Run locally

```bash
cd dashboard
npm ci
npm run dev
```

Open the local URL printed by Vite. The dev server binds to `127.0.0.1` and
proxies robot API requests through the local server. This keeps camera access
on a secure localhost origin and avoids browser cross-origin requests to the
ESP32.

Set a different robot hostname or address in `dashboard/.env.local`:

```env
VITE_ROBOT_BASE_URL=http://192.168.x.x
ROBOT_GESTURE_API_TOKEN=paste-the-robot-token-here
```

Copy `dashboard/.env.example` to `dashboard/.env.local` as a starting point.
The proxy accepts motion requests only from the same loopback dashboard origin.

Create a random token with `openssl rand -hex 32` and set the same value in the
ignored ESP32 `include/wifi_secrets.h` as `ORC_GESTURE_API_TOKEN`. Keep the
`ROBOT_` variable server-side; do not rename it with a `VITE_` prefix. The Vite
proxy adds it to robot API requests without placing it in the browser bundle.
An unset token leaves gesture mode, arm, and command routes disabled. The
unauthenticated stop route remains available.

The default endpoint is `http://orc-k2.local`. Restart Vite after changing the
endpoint or token. Use secured or isolated Wi-Fi: the bearer token travels over
plain HTTP and can be observed on an open or untrusted network.
If the `.local` name does not resolve, use the `WiFi telemetry IP` printed on
the robot's 115200 baud serial console as the base URL.

## Data handling

- Polling runs every 400 ms. Requests time out after 1,200 ms and never overlap.
- A failed request clears current values and shows the disconnected state.
- Missing, invalid, or unavailable fields render as `-`; measured numeric zero
  remains `0`.
- Odometry pose and velocity appear only when the source marks the sample valid.
- Trend history stores at most 90 valid odometry samples and is not persisted.
- Battery voltage is shown when the motor driver reports a positive reading;
  firmware uses zero for unavailable voltage. No battery percentage is estimated.
- Diagnostics shows the ESP32-S3's per-core CPU busy estimate and separate
  Internal RAM/PSRAM use from the firmware `resources` status object. RAM use
  includes linked static data/BSS and application heap; system-reserved and
  instruction-only memory are excluded. The resource card is hidden for ROS 2
  gateway telemetry.
- Firmware does not expose Wi-Fi RSSI or uptime. The header shows the active
  connection and configured endpoint.
- Manual Control previews the laptop camera and detected finger count. One
  finger drives forward, two drive backward, and no hand or any other count
  sends a stop command. The firmware enforces half the configured PS4 linear
  speed and a 500 ms lease.
- MediaPipe hand detection and its model are bundled under `public/mediapipe`,
  so camera inference does not require internet after dependencies are installed.
- PS4 is the default control mode. Selecting Camera switches firmware mode,
  then arms after camera, model, and robot interlocks are ready; the UI waits for
  firmware status confirmation before sending counts. Selecting PS4 immediately
  stops and revokes gesture control. Camera, model, tab visibility, or Wi-Fi
  failures return to PS4 when possible; the firmware lease stops motion if the
  browser cannot reach the robot.
- Gesture mode, arm, and command requests require the configured bearer token.
  `/gesture/stop` remains unauthenticated so the dashboard can always request
  a stop. Keep the token private and use secured or isolated Wi-Fi.
- A live PS4 connection has priority and disarms gesture control. The ROS 2
  gateway remains read-only and does not send physical motor commands.

## 3D motion view

The Overview's AGV car model is an approximate visual reconstruction from
reference images, not measured CAD geometry. Drag or touch to orbit, scroll or
use the buttons to zoom, and use Reset to return to the default camera. Motion
highlights use the robot-frame telemetry labels; the model never sends drive
commands. If WebGL is unavailable, a static poster and the current motion text
remain visible.

## ROS 2 gateway build

Build static files with `npm run build`, then pass `dashboard/dist` to
`vehicle_dashboard_gateway` as `static_directory`. Open the gateway's private
session URL to use ROS telemetry. The client authenticates with the URL token
and only consumes snapshots; it does not send ROS teleop or physical gesture
commands. Use the local Vite UI for the laptop-camera demo.

## Quality checks

```bash
npm run lint
npm run typecheck
npm test
npm run build
```

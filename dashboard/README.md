# Mecanum Robot Control Dashboard

Local dashboard for the ORC K2 mecanum robot. It reads the ESP32-S3 `GET /status`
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
ORC_GESTURE_TOKEN=<same 64-character hex token as the firmware>
```

The default is `http://orc-k2.local`. Restart Vite after changing the endpoint.
If the `.local` name does not resolve, use the `WiFi telemetry IP` printed on
the robot's 115200 baud serial console as the base URL. Generate the token with
`python -c "import secrets; print(secrets.token_hex(32))"` and put it in the
ignored firmware `include/wifi_secrets.h` as `ORC_GESTURE_TOKEN` too. Vite keeps
the token server-side and attaches it only to same-origin Camera control
requests; it is not included in the browser bundle. Stop requests need no token.

## Data handling

- Polling runs every 400 ms. Requests time out after 1,200 ms and never overlap.
- A failed request clears current values and shows the disconnected state.
- Missing, invalid, or unavailable fields render as `-`; measured numeric zero
  remains `0`.
- Odometry pose and velocity appear only when the source marks the sample valid.
- Trend history stores at most 90 valid odometry samples and is not persisted.
- Battery voltage is shown when the motor driver reports a positive reading;
  firmware uses zero for unavailable voltage. No battery percentage is estimated.
- Firmware does not expose Wi-Fi RSSI or uptime. The header shows the configured
  endpoint and `-` for robot uptime.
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
- Camera mode, arm, and command requests require the configured bearer token.
  The transport to ESP32 is still plain HTTP, so use a protected, isolated
  network; a listener on an untrusted network could capture and replay it.
- A live PS4 connection has priority and disarms gesture control. The ROS 2
  gateway remains read-only and does not send physical motor commands.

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

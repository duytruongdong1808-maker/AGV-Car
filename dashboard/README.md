# Mecanum Robot Control Dashboard

Local, read-only telemetry UI for the ORC K2 mecanum robot. The default data
source is the ESP32-S3 `GET /status` endpoint. When served by the existing ROS 2
gateway with its private `#token=...` session URL, the dashboard reads the
gateway's WebSocket snapshots instead.

## Run locally

```bash
cd dashboard
npm ci
npm run dev
```

Open the local URL printed by Vite. The dev server binds to `127.0.0.1` and
proxies `/api/robot/status` to the robot, so the browser does not call the ESP32
across origins and no browser security settings need to be changed.

Set a different robot hostname or address in `dashboard/.env.local`:

```env
VITE_ROBOT_BASE_URL=http://192.168.x.x
```

The default is `http://orc-k2.local`. Restart Vite after changing the endpoint.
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
- Firmware does not expose Wi-Fi RSSI or uptime. The header shows the configured
  endpoint and `-` for robot uptime.
- Manual Control is informational. The dashboard sends no motor or navigation
  commands.

## ROS 2 gateway build

Build static files with `npm run build`, then pass `dashboard/dist` to
`vehicle_dashboard_gateway` as `static_directory`. Open the gateway's private
session URL to use ROS telemetry. The client authenticates with the URL token
and only consumes snapshots; it does not send commands.

## Quality checks

```bash
npm run lint
npm run typecheck
npm test
npm run build
```

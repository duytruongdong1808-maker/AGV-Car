# Mecanum AGV Control Room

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

## LiDAR tab

The LiDAR navigation tab embeds the original LDS02RR radar interface, including
USB selection and Start/Stop controls. It works independently of the robot's
Wi-Fi telemetry and in both ESP32 and ROS gateway dashboard sessions. On the
LiDAR tab, the header shows a neutral **LiDAR USB** label; the radar reports its
own USB and motor state. ROS 2 is not required for this standalone radar. This
displays scans, not a SLAM map.

During `npm run dev`, Vite now starts the local radar backend automatically if
its configured port is free. It uses Python + pyserial and never opens a COM
device or starts a motor on its own. An already compatible radar is reused;
an occupied port or older service is reported instead of being replaced.
The child started by Vite is shut down when its owning dev server closes.
Set the shell environment variable `LIDAR_PYTHON` to select a Python environment.

For static/preview dashboards, or to run the backend separately:

```powershell
# Windows, from the repository root (requires Python and pyserial)
& '.\Start Radar.ps1'
```

```bash
# Ubuntu/WSL, from the repository root (requires Python and pyserial)
PYTHONPATH=ros2_ws/src/vehicle_lidar python3 -m vehicle_lidar.radar
```

The default embedded URL is `http://127.0.0.1:8768/`: the backend must run on the same
machine as the browser. For a different local radar port, set
`VITE_LIDAR_RADAR_URL=http://127.0.0.1:18768/` in `.env.local` and start the
backend with `--http-port 18768` when running separately. Restart Vite or rebuild static files after changing
it. Only HTTP URLs on `localhost` or `127.0.0.1` are accepted; credentials,
non-root paths, query strings and fragments are rejected at build/server startup.
Use **Reload radar** after starting/restarting the backend;
the expandable help remains available if the frame cannot load. If the child
does not confirm readiness, the tab hides the broken browser frame and shows
the endpoint, startup instructions and explicit retry. **Open in new tab**
opens the same original radar in a separate tab. The iframe talks directly to its
own origin and keeps the backend's token/Host/Origin protections; the main
dashboard never proxies USB commands or receives its session token.

After upgrading, restart an already-running radar backend once. Vite checks
the backend's control-protocol capability and reports an older service rather
than replacing it. The radar also displays restart instructions if it receives
an older state format. The USB-port refresh button preserves the selected port
when it is still available and otherwise prefers a native USB device; refreshing
ports never opens a device or starts a motor.

Motor commands first display **sent / awaiting confirmation**. A successful
HTTP request alone does not confirm RUN or STOP: the backend waits for a
matching firmware acknowledgment or a subsequent firmware status. STOP can
supersede a pending START, and an older START cannot use the state from before
that STOP. Stale firmware status locks START while STOP remains available for a
validated live connection. A request timeout or USB loss leaves the motor
outcome explicitly unconfirmed. HTTP polling has a deadline and resumes after
failure; old live values are cleared until a valid current state arrives.
Replay remains visibly labeled and disables motor controls.

The radar is loaded only on the first LiDAR visit, then remains mounted when
switching dashboard pages to preserve its USB session and UI heartbeat. A notice
on other pages links back to its Stop control. Switching dashboard pages does
not stop the motor. Stop it in the radar before reloading, closing the browser,
or disconnecting wires. Browser suspension/closure can interrupt the heartbeat;
the backend's timeout then requests STOP. Reconnecting never auto-starts the LiDAR motor.
Do not run another serial monitor or USB bridge while the radar owns USB.
When using ROS alongside the radar, run both backends in the same Ubuntu/WSL
environment; see `ros2_ws/src/vehicle_lidar/README.md` for USB forwarding and RViz.

The standalone control API retains its token/Host/Origin checks. Clients read
`session_id` and `command_generation` from `GET /api/state`, and include the
current `expected_generation` with an explicit START at `POST /api/command`.
STOP requires no generation and supersedes a pending command. HTTP success
reports the submitted generation and pending action; confirmation or failure
appears in subsequent state. Order generations only within the same backend
session, and invalidate pending client actions when `session_id` changes.
`GET /api/health` advertises `control_protocol: lds02rr-radar-control.v2` alongside
the existing embed protocol.

## Layout

The UI is a dark-by-default control room (Light and Auto themes are available
from the status bar). A sticky status bar shows link, data freshness, robot
state, fault/stop and motion on every page except LiDAR, whose status lives in
the radar itself.

| Page           | Contents                                                                     |
| -------------- | ---------------------------------------------------------------------------- |
| Overview       | Hardware status tiles, map/odometry, 3D motion, velocity, trend, diagnostics |
| Manual control | Interlocks, PS4/Camera mode switch, gesture camera and map                   |
| Telemetry      | Body velocity, commands, speed trend, odometry pose                          |
| Hardware       | Status tiles, diagnostics, IMU, motor duty, encoders, ESP32 resources        |
| LiDAR          | Embedded LDS02RR radar (kept mounted after the first visit)                  |
| Settings       | Robot endpoint and polling limits                                            |

Source layout: `src/app` (shell, navigation, theme), `src/layout` (sidebar,
status bar, notices), `src/pages`, `src/components/ui` (Panel, Metric,
DataRow, StatusTile), `src/components/cards`, and `src/styles` (`tokens.css`
holds every colour; components reference tokens only).

## Data handling

- Polling runs every 400 ms. Requests time out after 1,200 ms and never overlap.
- A failed request clears current values and shows the disconnected state.
- Missing, invalid, or unavailable fields render as `-`; measured numeric zero
  remains `0`.
- Odometry pose and velocity appear only when the source marks the sample valid.
- Trend history stores at most 90 valid odometry samples and is not persisted.
- Battery voltage is shown when the motor driver reports a positive reading;
  firmware uses zero for unavailable voltage. No battery percentage is estimated.
- Hardware shows the ESP32-S3's per-core CPU busy estimate and separate
  Internal RAM/PSRAM use from the firmware `resources` status object. RAM use
  includes linked static data/BSS and application heap; system-reserved and
  instruction-only memory are excluded. The resource card is hidden for ROS 2
  gateway telemetry.
- Firmware does not expose Wi-Fi RSSI or uptime. The status bar shows the active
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

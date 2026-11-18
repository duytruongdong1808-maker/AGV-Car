# Mecanum AGV Control Room

The dashboard uses ROS telemetry and hardware status from the ROS gateway. Operators open the private gateway URL printed by the running gateway on port 8765. The LiDAR page displays ROS scans and offers gateway motor controls; robot sessions can save maps.

## Development

```bash
cd dashboard
npm ci
npm run dev
```

Vite remains available for component development. Open the private gateway URL for an operator session; the Vite page does not connect to the robot or radar.

## Layout and data

Overview shows health, map and motion; Details shows motion and hardware; LiDAR shows ROS scans; Settings describes the gateway session. The dashboard clears stale live data and retains up to 90 valid motion samples in memory.

## 3D motion view

The Overview's AGV car model is an approximate visual reconstruction from
reference images, not measured CAD geometry. Drag or touch to orbit, scroll or
use the buttons to zoom, and use Reset to return to the default camera. Motion
highlights use the robot-frame telemetry labels; the model never sends drive
commands. If WebGL is unavailable, a static poster and the current motion text
remain visible.

## ROS 2 gateway build

Build static files with `npm run build`, then pass `dashboard/dist` to `vehicle_dashboard_gateway` as `static_directory`. Open the gateway's private session URL to use ROS telemetry.

## Quality checks

```bash
npm run lint
npm run typecheck
npm test
npm run build
```

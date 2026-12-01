# Mecanum AGV Control Room

The dashboard uses ROS telemetry and hardware status from the ROS gateway. Operators open http://127.0.0.1:8765/ while the gateway is running (see "Dashboard and ROS gateway" in the repository README for the commands). The LiDAR page displays ROS scans and offers gateway motor controls; robot sessions can save maps.

## Development

```bash
cd dashboard
npm ci
npm run dev
```

Vite remains available for component development. Open http://127.0.0.1:8765/ for an operator session; the Vite page does not connect to the robot or radar.

## Layout and data

Overview shows health, motion, and read-only drive status. Map holds the
live map and robot drive controls. Details shows motion and hardware, LiDAR
shows ROS scans, and Settings describes the gateway session. The dashboard
clears stale live data and retains up to 90 valid motion samples in memory.
Map displays **No LiDAR signal** when scan data is missing, invalid, or stale.
Robot Dashboard driving is stopped when the scan is invalid or older than
1.5 seconds; Auto switches back to Manual and zeros motion when scan freshness
expires.

## 3D motion view

The 3D robot (Details → Motion) is rendered from the STL meshes exported from
the Fusion model into `ros2_ws/src/vehicle_description/meshes/orc_k2/`; the
same meshes feed the URDF and Gazebo. Drag or touch to orbit, scroll or
use the buttons to zoom, and use Reset to return to the default camera. Motion
highlights use the robot-frame telemetry labels; the model never sends drive
commands. If WebGL is unavailable, a static poster and the current motion text
remain visible.

## Driving the robot

In a robot session, open **Map** and check the drive link and lease age.
The **Manual | Auto** switch follows the gateway's reported mode. A pending
message appears while a mode request is in flight. **Auto** is available only
while linked, armed, not returning home, and receiving fresh LiDAR scans.

In **Manual**, arm before driving. Hold W/S to move forward/back, A/D to strafe left/right,
or Q/E to turn left/right. The on-screen pad works with a mouse or touch.
Release the key or pad to stop manual motion. Moving focus out of the dashboard
window or leaving the Map tab also releases the drive controls. The pad is
limited to 0.35 m/s total translation and 1.20 rad/s rotation.

Use **Disarm** to disable drive. **Stop** is available whenever the drive link
is up and requests a soft stop, disarm, and cancellation of the active Nav2 goal.

PS4 input keeps priority in Manual. PS4 activity is not reported by the drive
state; the panel reports **PS4 took over** when that stop reason arrives.

In **Auto**, keyboard and pad driving are disabled. The robot locks PS4 controls
except **X (Cross)**, which stops and disarms the robot. The panel shows
**PS4 locked - press X to stop** when the robot confirms the lock. If the lock
is missing for 0.5 s, it warns **Robot is not in Auto**. A PS4 emergency stop
shows **Stopped by PS4 X**; the gateway falls back to Manual on disarm or link
loss. Switching back to Manual stops motion and cancels the active Nav2 goal.
There is no independent physical E-stop. Dashboard **Stop**, firmware stops,
and PS4 Cross are software controls; keep an operator at the battery cutoff
during hardware validation.

To send a Nav2 goal in Auto, click the live occupancy map, review the pending marker,
and press **Confirm goal**. The target keeps the robot heading at the time of
selection. **Discard goal** clears a selection and **Cancel navigation** cancels
a sent goal.

While armed, the robot drives itself back to the home pose if the dashboard
is gone for 5 s or the Wi-Fi link degrades (over 30 % packet loss or 300 ms
p95 RTT for 3 s). **Disarm before closing the dashboard** if the robot should
stay where it is.

The **H** marker shows the home pose. In the Auto view, **Set home** saves the current robot pose
through the gateway. **Return home** uses the saved pose. During a return, the
panel shows **Returning home** and offers **Cancel return home** and **Stop**.

## ROS 2 gateway build

Build static files with `npm run build`, then pass `dashboard/dist` to `vehicle_dashboard_gateway` as `static_directory`. Open http://127.0.0.1:8765/ to use ROS telemetry.

## Quality checks

```bash
npm run lint
npm run typecheck
npm test
npm run build
```

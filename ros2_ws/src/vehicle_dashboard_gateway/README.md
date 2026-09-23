# vehicle_dashboard_gateway

Local HTTP/WebSocket gateway between the ROS 2 graph and the mecanum robot web
dashboard.

The gateway exposes robot state to the browser and accepts validated dashboard
commands while keeping ROS publishers, services and actions inside the ROS
node.

## Security boundary

The web server is intentionally loopback-only:

```text
127.0.0.1:8765
```

It validates the Host and Origin headers, generates a random per-process session
token and allows only one authenticated dashboard WebSocket client at a time.

The node logs a private session URL when it starts. Do not treat this gateway as
a LAN- or Internet-facing API without a separate security design.

## ROS inputs

The gateway currently consumes data from:

- `/map`
- `/scan`
- `/odom`
- `/joint_states`
- TF, including `map -> base_footprint`
- `/clock`
- controller-manager state
- AMCL lifecycle state
- Nav2 `/navigate_to_pose`

The browser snapshot contains pose, velocity, occupancy map, LiDAR points,
health state and navigation state.

## Dashboard commands

Supported command families include:

- teleoperation heartbeat with dead-man state;
- soft stop;
- Nav2 navigation goal;
- navigation cancellation.

Browser teleoperation is guarded by a watchdog. If heartbeats stop, a zero
velocity command is published. Disconnecting the client also requests a stop.

## Launch

Build and source the workspace first:

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select vehicle_dashboard_gateway
source install/setup.bash
```

Then launch the gateway:

```bash
ros2 launch vehicle_dashboard_gateway dashboard_gateway.launch.py \
  robot_mode:=simulation \
  use_sim_time:=true \
  static_directory:=/absolute/path/to/dashboard/dist
```

Launch arguments:

| Argument | Default | Meaning |
| --- | --- | --- |
| `static_directory` | empty | Built dashboard client directory |
| `robot_mode` | `simulation` | `simulation` or `robot` label |
| `use_sim_time` | `true` | Use ROS simulation clock |

If no valid static directory is supplied, the ROS/WebSocket service can still
start, but static dashboard pages are unavailable.

## Dashboard client

The UI is maintained in the repository's `dashboard/` directory. From the
repository root, build it with:

```bash
cd dashboard
npm ci
npm run lint
npm run typecheck
npm test
npm run build
```

Point `static_directory` at `dashboard/dist`. The client uses the private
session token from the gateway URL and consumes snapshots over the existing
WebSocket. This dashboard view is read-only and sends no gateway commands.

## Current physical-robot boundary

`robot_mode:=robot` changes the gateway mode label; it does not create the
missing ROS-to-ESP32 transport.

The ESP32 `GET /status` endpoint remains read-only. The separate local Vite
dashboard can use mode-gated gesture routes to drive at low speed, but this
gateway does not proxy those routes, bridge Wi-Fi commands into ROS, or send
physical drivetrain commands to the ORC K2.

For the repository-wide architecture and current implementation status, see the
root `README.md`.

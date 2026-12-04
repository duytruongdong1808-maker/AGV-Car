# Minimal real-robot AGV

## Goal and scope

Start from main at `5c013eb2199f1af568a2077bfc0686d81abee212`, on `simplify/agv-autonomy` only. On the ORC K2, manually scan a small test area into a live SLAM map, drag one short Nav Goal in RViz, and have the vehicle reach the goal and come to a verified standstill. No saved map or second user interface is needed.

If a physical obstacle blocks the planned route, or STOP, loss of operator supervision, loss of the drive link, or invalid LiDAR, odometry, or localization prevents motion, stop and cancel the goal. Clearing the condition must not itself move the robot or revive the old goal. After recovery require a new operator instruction and re-arm when required by the fault. Stop–wait–resume is deferred beyond this first demo.

## Approaches

- **Selected: minimal real vehicle profile.** Retain the existing motor, sensor, Wi-Fi and Nav2 implementations; remove unrelated features and keep one operator path. This validates the real hardware without maintaining a second product.
- **Not selected: simulation-only.** Useful for repeatable Nav2 checks, but it cannot validate the real LiDAR, odometry, Wi-Fi link, or braking. Keep a small simulation test in CI, not a separate simulator product.

## Keep

- ORC K2 board and motor configuration, pin assignments, wheel and chassis geometry, encoders, IMU, odometry and TF, LiDAR driver/protocol, and ESP32 Wi-Fi drive protocol. Avoid unrelated firmware refactors and preserve the existing coordinate conventions.
- The real LiDAR offsets already match `fix/wifi_controller` at `4142fb5`: x = 0.200 m, y = 0.0 m, z = 0.0655 m relative to base_link, yaw = 0.06 rad. The launch already derives the vertical transform to base_footprint using chassis height. Do not cherry-pick the fix branch or substitute simulated dimensions. The same calibration must reach the ROS transform and the firmware protection geometry.
- One real launch and one RViz profile: map and pose visualization, keyboard Manual for mapping, arm/disarm, native-feeling drag-to-set Nav Goal, STOP, and compact readiness/fault status. Keep `slam_toolbox` as the live map authority; do not also start AMCL in this profile.
- One motion path: RViz operator control → goal/supervision gateway → Nav2 → velocity limit and Collision Monitor → drive bridge → ESP32. Manual mapping may use the same arbitrated bridge; it must not run concurrently with Auto. Keep the ESP32 guard and watchdog as a final independent protection; do not bypass them or rely on a UI display as proof of standstill. No autonomous spin/back-up/return-to-home recovery behavior.

## Remove

Remove the web dashboard and its API/launch/assets if they have no remaining ROS consumer, and the RViz dashboard panel from the product flow. Remove PS4/source switching, Android/OpenBot integration, Auto Mapping/Frontier, Save/Load/Extend Map, Return Home, and other demo entry points and their orphaned tests/docs/jobs on this branch. Do not remove the goal proxy or downstream velocity limiter just because they live in a Return Home file today: isolate the still-needed code and delete the automatic return policy. Likewise, keep the ROS operator/gateway code still needed by RViz before removing the dashboard side. Remove unused files only after the retained launch and package imports are proven. Short code means fewer owners and states, not fewer safeguards or tests.

## CI and physical acceptance

- Run ROS 2 Jazzy build and tests, firmware target build and native tests, and a focused simulation smoke test on the exact branch SHA. The smoke test must exercise goal admission, reaching a short goal, final zero velocity, and stop/cancel on a blocked route or lost prerequisites; do not replace a failing check with an ignored assertion. Preserve direct unit/integration checks for cancellation, stale data, link loss, and no auto-restart. Verify the mirror/self-filter geometry test rather than simply deleting it. Remove feature-specific CI jobs only when their corresponding feature is gone.
- Before any floor run: with motion disabled, verify scan position, TF and odometry; then keep wheels off the floor and check STOP and loss-of-link behavior with a person at the physical power cutoff. Only after those gates pass, try three short goals at limited speed in a clear, supervised area, then an obstacle stop and cancellation. Record host SHA, firmware SHA, goal outcome and observed wheel stop. Passing CI is not proof of real-vehicle braking or safety.

No code changes, merge to main, firmware flash, or real-robot tests are authorized by this design document alone.

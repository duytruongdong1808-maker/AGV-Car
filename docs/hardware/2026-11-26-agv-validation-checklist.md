# AGV software and hardware validation checklist

This checklist is a procedure, not a record of completed vehicle tests. No
hardware measurements or acceptance results have been entered. Keep a person at
the robot's battery cutoff whenever a wheel can turn. Start with the chassis
securely lifted, keep the PS4 available, and stop at the first failed check.
The robot has no independent physical E-stop: Dashboard STOP and PS4 Cross are
software paths and do not provide equivalent physical protection.

Do not bypass the ESP32 proximity guard, collision monitor, Nav2 goal proxy,
command lease, or stop confirmation to make a test pass. PS4 Manual recovery
while LiDAR is stale is a deliberate recovery override, not obstacle avoidance.
No real-robot motion test was performed while preparing this document.

## Before motion

### 1. Firmware identity and build

**Method:** Build `s3_serial`, `s3_diagnostic`, and `s3_wheel_test`; record the
firmware build identity. Flash only the intended image and verify its reported
identity after boot. Confirm boot is disarmed and that ROS and firmware both
use drive-link protocol v3 with the same protected secret.

**Expected:** Production identity matches the reviewed source; diagnostic
firmware cannot drive; wheel-test firmware only operates after its explicit
ARM and confirmed STOP sequence.

**Accept:** Identity, firmware commit, ROS commit, and secret-file presence are
recorded. No drive command is accepted before a fresh zero and explicit ARM.

### 2. Lifted-wheel calibration collection

**Method:** Follow
[`orc-k2-bringup-checklist.md`](orc-k2-bringup-checklist.md) to secure the
chassis and identify each wheel port. Use
[`wheel_sweep_template.csv`](../../tools/calibration/wheel_sweep_template.csv)
to record wheel ID, observed motor direction, duty, actual pulse duration,
encoder ticks or visually counted wheel revolutions, measured ticks per wheel
revolution when using E1/E2, deadband start/no-start observations, battery
voltage if available, and notes. Use the guarded `s3_wheel_test` commands
`ARM`, `PULSE <wheel> <duty 1-100> <duration 100-10000 ms>`, and `STOP`/`0`.
The parser limits are upper bounds, not recommended pulse settings. The
template intentionally leaves duration and observations blank. Begin with a
short, low-duty pulse, use the least motion needed to read the wheel, and
reconfirm STOP before each ARM. M1/M2 have no encoders; use a visual revolution
count. E1/E2 encoder readings are the only encoder measurements available.

**Expected:** Exactly one wheel turns per pulse. Every pulse ends stopped and
disarmed. If STOP is not confirmed, do not ARM again; remove motor power using
the available cutoff.

**Accept:** Preserve the raw CSV and calculate a candidate using
`python3 tools/calibration/calculate_motor_feedforward.py <measured.csv>`.
The calculator must reject missing or inconsistent rows. Review the generated
deadband/gain output against the raw data. This calculation does not enable
feedforward; enabling it remains blocked until the vehicle owner reviews the
measurements and it passes follow-up motion tests.

### 3. Geometry and sensor mounting

**Method:** Measure effective wheel radius and the longitudinal/lateral wheel
geometry using the procedure in
[`orc-k2-bringup-checklist.md`](orc-k2-bringup-checklist.md). Record the
encoder scale and E1/E2 polarity from the lifted-wheel measurements. Measure
the LiDAR x/y/z and roll/pitch/yaw relative to `base_footprint`; do not copy an
estimated value into the measured profile. Record stationary gyro bias and
sign convention with the chassis still.

**Expected:** Every value has units, method, date, repeat count and uncertainty
or measurement resolution. Unmeasured firmware sentinels remain locked.

**Accept:** Owner-reviewed values are applied to the proper robot profile;
firmware and ROS report matching profile/build identities. Do not enter
estimated geometry, encoder resolution, bias or PID values.

### 4. LiDAR and scan verification

**Method:** Verify power, UART wiring, packet identity, scan ordering, angle
convention, timestamp, `scan_time`, `time_increment`, range limits, and
footprint filtering using the LDS02RR specification and the live `/scan` data.
Measure complete scans and dropped packets at each candidate rate (5 Hz and
6 Hz) under concurrent Wi-Fi and motor-driver load. Record actual received rate
and scan gaps; verify the static transform against the measured mount.

**Expected:** Invalid, duplicate or stale scan data is detected by diagnostics;
the gateway and ESP32 stale-scan protections remain active. Do not infer that
either rate is stable from configuration alone.

**Accept:** Choose and document a rate only from measured complete scans and
packet-loss data. Confirm scan points lie at the expected physical obstacle
positions in RViz. The existing 5 Hz target is a configuration value, not a
hardware result.

### 5. Motor direction

**Method:** With wheels lifted, check forward, reverse, left/right strafe,
clockwise/counter-clockwise rotation and both diagonal commands at low speed.
Check each wheel's actual spin against the configured mecanum sign.

**Expected:** Direction matches the logical wheel mapping; no wheel turns for
an unrelated direction command.

**Accept:** Record wheel direction and any reversal required. Resolve wrong-sign
behavior before floor testing.

### 6. Safety STOP and takeover

**Method:** With wheels lifted, verify Dashboard STOP, PS4 Cross in Auto, PS4
Manual takeover, firmware command expiry, and drive disarm. Measure
command-to-zero and wheel stopping time separately.

**Expected:** STOP overrides smoothing. Verify the current firmware thresholds
from the reviewed build: motor stop at 200 ms command loss and disarm at 1 s,
if those values remain in the flashed configuration. PS4 Cross is not a
physical E-stop.

**Accept:** No unintended restart or nonzero output after the specified stop
event. Record electrical command-to-zero latency and physical coast-down
separately; both require the project's hardware acceptance review.

### 7. Wi-Fi loss and reconnect

**Method:** On lifted wheels, interrupt Wi-Fi during Manual motion, during an
Auto goal, and while idle. Restore the link without sending a new command.
Record sequence/loss counters, RTT, command age, and time until stop/disarm.

**Expected:** The drive lease stops at the configured timeout, disarms at its
configured deadline, rejects stale/replayed packets, and stays disarmed after
reconnect. No navigation or exploration goal resumes automatically.

**Accept:** Observed behavior matches the current protocol and firmware
configuration. Report RTT separately from motor actuation latency.

## Mapping and navigation

### 8. Straight-line repeatability

**Prerequisite:** All lifted-wheel, STOP, LiDAR, odometry and safety checks pass;
an operator supervises a clear floor area.

**Method:** Mark a 2 m path. Run three independent low-speed trials forward and
record start/end pose, cross-track error and yaw error. Repeat after any
reviewed calibration change with the same surface, load, battery range and
command profile.

**Expected:** The robot stops at the command end and does not drift into the
test boundary.

**Accept:** Report all three raw trials. Initial reference targets are no more
than 10 cm cross-track error and 2 degrees yaw error; compare before/after and
adjust those targets only from reviewed real measurements. Do not enable
feedforward or yaw PID solely because simulation passes.

### 9. Mecanum motion and odometry

**Method:** Measure forward, reverse, lateral strafe both ways, rotation both
ways, and diagonal trajectories. Compare commanded and measured displacement,
heading and final pose. Include stationary drift, a closed-loop path, a
controlled encoder dropout and invalid-IMU handling only through supported
diagnostic methods; do not unplug powered hardware to create a fault.

**Expected:** Odometry and gyro signs match the frame convention. Faults are
reported and motion stops according to the existing safety policy. The two
encoders do not imply independently observable wheel speeds for all four
wheels.

**Accept:** Save command/odometry logs and measured error for every motion.
Run EKF or RF2O evaluation only if these measurements show the current odometry
is inadequate; compare against the same recorded trajectory.

### 10. RViz and SLAM mapping

**Method:** In Mapping mode, verify the `map -> odom -> base_footprint ->
base_link -> lidar_link` chain, `/scan`, footprint, robot model, map, paths,
costmaps and goal display. Drive a supervised loop with a recognizable return
to check loop closure; save both occupancy map and pose graph.

**Expected:** One authority publishes `map -> odom`; scans line up with walls;
the map grows and loop closure does not create unexplained jumps.

**Accept:** Record map artifacts, TF timestamps, scan rate, loop-closure
behavior and any transform extrapolation. A visually plausible map alone is
not localization acceptance.

### 11. Saved-map Localization

**Method:** Stop Mapping and relaunch `robot_mapping.launch.py` with
`slam:=false map:=<saved-map.yaml>`. Use Map Manager to select/load a saved
YAML when needed. Keep Manual selected and the drive disarmed. Verify the map
operation is rejected while armed or navigation is active. Enter the measured
initial pose and operator-selected uncertainty; confirm the estimate in RViz.
Wait for a fresh AMCL localization transform, then set Home again.

**Expected:** Loading a map does not move the chassis. Unknown, occupied or
insufficient-clearance initial-pose locations are rejected. A successful map
change invalidates the old Home pose until reinitialized.

**Accept:** Record loaded map filename, pose estimate, covariance entered,
localization status, relocalization time and map-to-robot error. Verify Nav2
goal admission is blocked until the existing localization/TF and readiness
checks pass.

### 12. Auto Navigation and collision response

**Method:** With localization accepted, fresh LiDAR and odometry, linked/armed
drive, Auto lock and every configured Nav2 lifecycle node active, send one
goal from the dashboard. Repeat with each prerequisite unavailable in a safe,
supervised setup; test cancellation and a safely placed obstacle with room to
stop.

**Expected:** The real-robot action proxy rejects a goal if readiness is
missing, cancels an active goal and publishes zero if a required input is lost,
and does not allow a stale goal to resume. The robot does not cross the
collision envelope.

**Accept:** Record rejection reason, goal result, cancellation latency, scan
freshness, path, minimum measured clearance and stop distance. A successful
simulation is not a substitute for this robot test.

### 13. Auto Mapping / frontier exploration

**Method:** First run the documented Gazebo acceptance world. For a later
supervised robot run, use Mapping mode, fresh sensors, a clear bounded area and
an operator at the cutoff. Start exploration from the dashboard without
clicking individual goals; exercise Pause, Resume, Stop, cancellation, map
save, and optional Return Home only after the separate Return Home test passes.

**Expected:** The session selects at least two distinct reachable frontiers,
waits for a new map receipt after each goal, avoids unknown-space shortcuts and
does not issue another goal after Stop/cancellation. Status distinguishes
complete, partial/blocked and failure; it does not claim total room coverage.

**Accept:** Preserve the actual Gazebo logs and then the supervised vehicle
logs. Record selected frontiers, map expansion, failed attempts, elapsed time,
map artifacts and all cancellations. Hardware acceptance remains pending
until the robot run is reviewed.

### 14. Return Home and operator disconnect

**Method:** Verify Home belongs to the active map and current localization.
Test explicit Return Home, path rejection, cancellation, manual takeover, and
the existing five-second operator-disconnect policy while initially on lifted
wheels. Only then test on a clear supervised floor.

**Expected:** No Return Home with invalid Home, wrong map/frame, failed path,
stale localization or unavailable connection. The pre-existing disconnect
policy is verified without silently changing it. Manual takeover or Stop does
not auto-resume the canceled goal.

**Accept:** Record trigger, Home and robot poses, planned path, measured return
error, speed, stop distance and cancellation behavior. Optional Auto Mapping
Return Home remains off unless this test passes.

### 15. Continuous operation

**Method:** Agree the run duration and battery range before the test; do not
derive them from this template. Operate with the intended concurrent Wi-Fi,
LiDAR, odometry, dashboard and navigation workloads. Record ROS process
restarts, scan/odom gaps, packet loss, RTT, telemetry age, battery, motor
temperature if available, and every stop/fault.

**Expected:** No spontaneous command, mode, goal or exploration resume after
disconnect/reconnect. Sensor and drive status remain within the measured
operating envelope; any protection-triggered stop is logged.

**Accept:** Review the whole log and battery interval against approved project
limits. No project-wide continuous-run threshold is asserted here because no
vehicle data was supplied.

## Test record

| Field | Record |
| --- | --- |
| Date / operators | |
| Firmware identity / commit | |
| ROS and dashboard commit | |
| Robot IP / Wi-Fi AP | |
| Battery voltage and load | |
| LiDAR rate and dropped scans | |
| Calibration CSV | |
| Measured geometry/profile revision | |
| Tests passed / failed / not run | |
| Deviations and issue links | |

Mark each item `PASS`, `FAIL`, `NOT RUN`, or `BLOCKED` with attached logs and
measurements. A cloud build or CI result cannot change a hardware item to PASS.

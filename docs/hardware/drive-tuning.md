# Drive tuning and onboard guards

Firmware features added 2026-11-20. Experimental drive loops stay off until
bench-checked; the other guards are active. Constants live in
`firmware/esp32_mecanum_controller/include/hardware_map.h`.

| Feature | Default | Where |
|---|---|---|
| Motor feedforward (per-wheel deadband and gain) | off | `MotorFeedforward`, `lib/control_loop/control_loop.h` |
| Gyro yaw-rate loop (body level, `lib/pid`) | off | `YawRateLoopConfig`, same file |
| Rear-wheel speed PID (E1/E2, shared by PS4 and ROS 2) | off | `WheelVelocityLoopConfig`, same file |
| Standstill gyro bias + yaw hold | on | `lib/odometry/odometry.h` |
| Battery guard, 2S pack | on | `lib/control_loop/battery_guard.h` |
| LiDAR directional guard for remote and PS4 Manual motion with fresh scans | on | `lib/lidar/proximity_guard.h`, `lib/control_loop/runtime_controller.h` |
| Odometry required during return home | on | CMD flag bit 1, `lib/teleop/remote_lease.h` |

## Why

- The wheels run open loop: duty = wheel speed / 0.35 m/s. The drive
  limits are 0.35 m/s translation and 1.20 rad/s rotation. At a low-speed
  command of 0.10 m/s, wheel duty is about 0.29, close to a gearmotor's deadband.
  The four motors do not start at the same duty.
- Only the rear wheels (E1/E2) have encoders. The experimental speed PID
  closes those two wheels only; the front wheels remain open loop. The gyro
  separately measures body yaw rate.

## 2. Rear-wheel velocity PID (experimental, disabled)

The common low-level control path receives both PS4 and ROS 2 commands, so the
same E1/E2 speed loop applies to either source after command guards and source
arbitration. It adds bounded PID correction to the existing duty request and
slew-limits rear-wheel duty. `Kd` is configurable and defaults to zero. Missing
or stale encoder feedback stops the command; a rear wheel that remains below
the motion threshold for the stall timeout stops all four wheels and latches
until an explicit zero command is observed. Source or direction changes reset
the controller state. This is not a floor-accuracy or traction controller;
the front wheels have no speed feedback.

`kWheelVelocityLoopEnabled` remains `false`. The candidate gains and limits in
`hardware_map.h` are unvalidated starting values, not measured motor
parameters. Do not enable them on the vehicle until encoder polarity, sample
freshness, response, stall stop, and recovery have been checked with the wheels
lifted and secured, then separately accepted under supervised low-speed tests.
No software or simulation result substitutes for that test. To tune, log the
rear setpoints, E1/E2 signed speed, duty, battery voltage, source, and stop
reason during incremental low-speed trials; change one gain at a time and
preserve the initial disabled profile. Stop and keep the flag off if direction
is wrong, duty reaches its limit without motion, oscillation appears, or either
encoder becomes invalid.

## 3. Motor feedforward

Chassis lifted and secured, PS4 disconnected, LiDAR stopped, and an operator
beside the power cutoff. Use the isolated `s3_wheel_test` image; the diagnostic
console never drives motors. Each pulse is one wheel only and ends by timeout,
any serial input, or a driver error. If the console reports `STOP not confirmed`,
use the power cutoff before continuing; do not try another pulse until `STOP`
is acknowledged.

1. Fill `tools/calibration/wheel_sweep_template.csv`. For each wheel, test 1%
   and then sweep 5% through 100% in 5% steps. For each sample, type `ARM` then
   `PULSE <wheel 1-4> <duty 1-100> 10000` (example: `ARM`, then
   `PULSE 1 15 10000`). The image accepts one bounded pulse after `ARM`; each
   pulse ends on timeout, serial input or driver error, then requires an
   acknowledged STOP before another ARM. If it reports `STOP not confirmed`,
   remove motor power before continuing. Do not use this image to drive on the
   floor.
2. Record `started=true` only when rotation is observed; otherwise record
   `started=false` and zero ticks/revolutions. For `motor_direction`, record
   the observed shaft direction (`clockwise` or `counterclockwise`, viewed from
   outside the wheel hub). PULSE applies each wheel's configured positive
   direction; this sweep does not measure reverse response. If the wheel starts
   at 1%, the available command range does not resolve a no-start threshold;
   leave feedforward disabled until that case is reviewed.
3. E1/E2 rows use signed encoder tick deltas and measured
   `ticks_per_revolution`; M1/M2 have no encoders and use visually counted
   `wheel_revolutions`. Never invent encoder resolution. Record battery voltage
   when a meter is available; leave it blank otherwise. Keep `notes` for missed
   pulses, vibration, wheel contact or other observations.
4. Run the calculator against a completed copy of the CSV (keep the blank
   template):

   ```bash
   python3 tools/calibration/calculate_motor_feedforward.py /path/to/measured-wheel-sweep.csv
   ```

   It rejects missing wheel curves, missing no-start points, contradictory
   start observations, incomplete encoder metadata and ambiguous revolution
   sources. It reports `b_i` as the highest measured no-start duty, fits
   `rev/s = k_i * (duty - b_i)` above deadband, and computes
   `s_i = k_i * (1 - b_i)` and `gain_i = min_j(s_j) / s_i`. Keep the JSON with
   the raw CSV and review all four curves and the voltage range before entering
   values. This candidate uses the measured positive pulse direction; the
   firmware applies symmetric magnitude compensation, so verify reverse
   motion separately before enabling it.
5. Review the measured sweep before entering
   `kMotorFeedforwardDeadband` and `kMotorFeedforwardGain` or enabling
   `kMotorFeedforwardEnabled`. Rebuild `s3_serial` and verify compensation with
   the production control path on the stand using the same repeatable command;
   compare all four marked wheel speeds and E1/E2 tick deltas. The isolated
   `s3_wheel_test` image sends raw duty and cannot verify controller feedforward.
6. After feedforward is measured and enabled, drive forward 2 m at 0.10 m/s
   three times on the floor. Record surface, load, cross-track error and yaw
   change for every run, first with feedforward off and then on. The initial
   reference limits are 10 cm cross-track error and 2 degrees yaw; revise only
   from measured results. Lifted-wheel data does not establish floor accuracy.

## 4. Gyro yaw-rate loop

After feedforward and gyro bias/sign have been measured. Keep
`kYawRateLoopEnabled=false` until the operator has selected gains from recorded
response data. With the robot secured in a supervised test area, record the
commanded `wz`, gyro `gyro_z_radps`, sample validity, battery voltage and time
for stationary, positive-rate and negative-rate runs. Estimate steady-state
error and response delay from those logs, then choose conservative gains for a
short, low-speed test. Do not copy fixed Kp/Ki/Kd values from this document or
enable the loop on the basis of simulation alone. Stop and keep it disabled if
the gyro is invalid, the output saturates or motion oscillates. Only after the
measured-rate checks pass, compare three supervised 2 m straight runs and
record cross-track and yaw errors.

The correction is clamped to `kYawRateMaxCorrectionRadps` (0.3 rad/s) and
pauses on an invalid gyro sample or a zero command.

## 5. Standstill gyro bias

Active. When both rear encoders are unchanged for 0.5 s, the robot counts as
stationary: yaw is held and the gyro bias is re-learned (2 s time constant,
at most +/-0.05 rad/s from the calibrated `kMeasuredGyroZBiasRadps`). Check:
leave the robot still 2 min with telemetry running; the yaw should not move.

## 6. Battery guard (2S Li-ion/LiPo)

Below 7.2 V for 2 s: Auto and return home stop with `battery_low` and cannot
restart. Below 6.8 V for 2 s: all remote motion disarms (`battery_low`) and
cannot re-arm; the PS4 still drives so the operator can move the robot.
Recovery needs +0.1 V. Brief sag under motor load is ignored.

## 7. LiDAR proximity stop

The ESP32 holds nonzero Dashboard/Auto commands with `proximity_stop` when the
scan is absent or older than 0.5 s. With a fresh scan, it checks the commanded
translation through the footprint and checks the full corner sweep while
turning. This guard also checks PS4 Manual commands while scans are fresh. A
PS4 Manual command remains available as the recovery override while LiDAR is
stale; switch explicitly to Manual first. Auto ignores PS4 movement while its
command lease is fresh, and Cross remains the software emergency stop.

After a proximity hold, the same direction stays stopped until two distinct
fresh scan sequences are clear. A materially changed direction (over about 2.6°)
that the current scan judges safe is available immediately, including reverse
or strafe escape. At
the configured 5 Hz scan rate, two clear sequences add up to about 0.4 s before
same-direction resumption. The remote lease remains armed during a proximity
hold. A 200 ms Auto command lease expiry still stops motion and returns control
to PS4; the lease disarms at 1 s.

The software threshold is 0.25 m through 0.25 m/s and increases to 0.29 m at
0.35 m/s. This is clearance from the configured footprint, not a measured
physical stopping distance. On the bench, command toward a box and record both
the software hold point and the physical stopping gap. In Auto, Nav2's
Collision Monitor may stop the robot sooner.

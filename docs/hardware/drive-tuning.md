# Drive tuning and onboard guards

Firmware features added 2026-11-20. Two are off until bench-measured; the
others are active. Constants live in
`firmware/esp32_mecanum_controller/include/hardware_map.h`.

| Feature | Default | Where |
|---|---|---|
| Motor feedforward (per-wheel deadband and gain) | off | `MotorFeedforward`, `lib/control_loop/control_loop.h` |
| Gyro yaw-rate loop (body level, `lib/pid`) | off | `YawRateLoopConfig`, same file |
| Standstill gyro bias + yaw hold | on | `lib/odometry/odometry.h` |
| Battery guard, 2S pack | on | `lib/control_loop/battery_guard.h` |
| LiDAR directional guard for remote and PS4 Manual motion with fresh scans | on | `lib/lidar/proximity_guard.h`, `lib/control_loop/runtime_controller.h` |
| Odometry required during return home | on | CMD flag bit 1, `lib/teleop/remote_lease.h` |

## Why

- The wheels run open loop: duty = wheel speed / 0.35 m/s. The drive
  limits are 0.35 m/s translation and 1.20 rad/s rotation. At a low-speed
  command of 0.10 m/s, wheel duty is about 0.29, close to a gearmotor's deadband.
  The four motors do not start at the same duty.
- Only the rear wheels (E1/E2) have encoders, so per-wheel PID is not
  possible. The gyro measures the body yaw rate directly, so the loop closes
  on that instead.

## 1. Motor feedforward

Chassis lifted and secured, PS4 disconnected, LiDAR stopped, and an operator
beside the power cutoff. Use the isolated `s3_wheel_test` image; the diagnostic
console never drives motors. Each pulse is one wheel only and ends by timeout,
any serial input, or a driver error. If the console reports `STOP not confirmed`,
use the power cutoff before continuing; do not try another pulse until `STOP`
is acknowledged.

1. Flash `s3_wheel_test`. For each wheel, type `ARM` and then issue
   `PULSE <wheel 1-4> <duty 1-100> <duration_ms 100-10000>`. Sweep duty from
   5% to 100% in 5% steps for 10 seconds per sample. For example: `ARM`, then
   `PULSE 1 15 10000`.
2. E1/E2 samples report encoder tick deltas. M1/M2 have no encoders; mark each
   wheel and count revolutions visually over the 10-second pulse. Record each
   wheel's direction, duty, ticks/revolutions, and any no-start sample.
3. Per wheel, deadband `b_i` is the highest duty fraction that does not turn the
   wheel. Convert E1/E2 ticks to revolutions only with the measured
   ticks-per-wheel-revolution value. Compare speed in revolutions per second;
   do not convert to m/s until effective wheel radius is measured. Fit
   `v_i = k_i * (duty - b_i)` above deadband, then calculate the effective
   normalized slope `s_i = k_i * (1 - b_i)`. Since runtime feedforward commands
   `duty_i = b_i + (1 - b_i) * gain_i * command`, use
   `gain_i = min_j(s_j) / s_i`. For example, `k_0=1.0, b_0=0.10` gives
   `s_0=0.90`; `k_1=1.5, b_1=0.20` gives `s_1=1.20`; therefore
   `gain_0=1.0` and `gain_1=0.75`.
4. Review the recorded sweep before entering
   `kMotorFeedforwardDeadband` and `kMotorFeedforwardGain` or enabling
   `kMotorFeedforwardEnabled`. Rebuild `s3_serial` and verify compensation with
   the production control path on the stand using the same repeatable command;
   compare all four marked wheel speeds and E1/E2 tick deltas. The isolated
   `s3_wheel_test` image sends raw duty and cannot verify controller feedforward.
5. After feedforward is measured and enabled, drive forward 2 m at 0.10 m/s
   three times on the floor. Record surface, load, cross-track error and yaw
   change for every run, first with feedforward off and then on. The initial
   reference limits are 10 cm cross-track error and 2 degrees yaw; revise only
   from measured results. Lifted-wheel data does not establish floor accuracy.

## 2. Gyro yaw-rate loop

After feedforward. On the floor, clear space, PS4 in hand.

1. Start with `kYawRateKp = 0.5`, `Ki = Kd = 0`, `kYawRateLoopEnabled = true`.
2. Command wz = 0.30 rad/s for 5 s; compare the gyro yaw rate (telemetry
   `gyro_z_radps`) with the command. Raise Kp in steps of 0.25 until the
   steady error is under 10 % without oscillation; then back off 30 %.
3. Add Ki = Kp / 2 if a steady error remains. Keep Kd = 0 unless a step
   overshoots.
4. Drive straight 2 m: heading change should be under 2 degrees.

The correction is clamped to `kYawRateMaxCorrectionRadps` (0.3 rad/s) and
pauses on an invalid gyro sample or a zero command.

## 3. Standstill gyro bias

Active. When both rear encoders are unchanged for 0.5 s, the robot counts as
stationary: yaw is held and the gyro bias is re-learned (2 s time constant,
at most +/-0.05 rad/s from the calibrated `kMeasuredGyroZBiasRadps`). Check:
leave the robot still 2 min with telemetry running; the yaw should not move.

## 4. Battery guard (2S Li-ion/LiPo)

Below 7.2 V for 2 s: Auto and return home stop with `battery_low` and cannot
restart. Below 6.8 V for 2 s: all remote motion disarms (`battery_low`) and
cannot re-arm; the PS4 still drives so the operator can move the robot.
Recovery needs +0.1 V. Brief sag under motor load is ignored.

## 5. LiDAR proximity stop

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

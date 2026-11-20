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
| LiDAR proximity stop for remote motion | on | `lib/lidar/proximity_guard.h` |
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

Wheels off the floor, PS4 disconnected, LiDAR stopped.

1. For each wheel, step duty 0.05, 0.10, ... 1.0 with the diagnostic console
   and record wheel speed: E1/E2 from encoder ticks; front wheels by counting
   revolutions over 10 s (tape mark).
2. Deadband = the largest duty at which the wheel does not turn, per wheel.
3. Fit speed = k * (duty - deadband) above the deadband. Gain for wheel i =
   k_min / k_i, so every wheel reaches the slowest wheel's speed.
4. Enter `kMotorFeedforwardDeadband` and `kMotorFeedforwardGain`, set
   `kMotorFeedforwardEnabled = true`, rebuild, and repeat step 1 at duties
   0.2 / 0.5: wheel speeds should agree within ~5 %.
5. On the floor, drive straight 2 m at 0.10 m/s three times with and without
   feedforward; record the lateral drift at 2 m.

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

While the LiDAR is spinning, remote motion (dashboard, Auto, return home) is
held with `proximity_stop` when a yaw-corrected return lies within the stop
distance ahead of the footprint in the commanded direction, or inside the
corner circle when turning in place. The distance is 0.25 m through 0.25 m/s
and increases to 0.29 m at 0.35 m/s. The lease stays armed and motion in
another direction continues at once. The guard applies only to remote motion
with a fresh scan (no more than 0.5 s old). Nav2's collision monitor stops
on stale scans.

At the bench, command 0.35 m/s towards a box and record the gap from the
nose when the robot stops. The onboard guard triggers at approximately
0.29 m at that speed. In Auto, Nav2 may stop the robot sooner.

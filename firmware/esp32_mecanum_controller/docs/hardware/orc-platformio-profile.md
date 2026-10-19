# ORC PlatformIO vehicle profile

## Observed board state — 2026-09-09

- Bootloader identifies the hub as ESP32-S3 QFN56, revision 0.2, 40 MHz
  crystal, Wi-Fi/BLE, and embedded 8 MB PSRAM; MAC `cc:ba:97:08:d0:28`.
- The `s3_serial` PlatformIO image was written and hash-verified successfully.
- The board is currently in USB/UART download mode: Windows COM5, VID:PID
  `303A:1001`. It must leave BOOT mode before runtime diagnostics can run.
- A normal running firmware previously appeared as USB Serial/JTAG,
  VID:PID `303A:4001` (COM6 at that time). Windows can renumber the COM port.
- I2C addresses and sensor/encoder values below remain **pending runtime
  confirmation**; do not mark them measured until `s3_diagnostic` prints them.

## Verified logical wiring

| Function | OhStem port / bus | PlatformIO value |
| --- | --- | --- |
| Front-left wheel | M1 | Motor Driver V2 `0x54`, reversed |
| Front-right wheel | M2 | Motor Driver V2 `0x54`, reversed |
| Conveyor | M3 | Logical mask `0x04`; local PWM GPIO5/4 (D2/A3), polarity pending bench verification |
| Rear-left wheel | E1 | Motor Driver V2 `0x54`, reversed, encoder 1 |
| Rear-right wheel | E2 | Motor Driver V2 `0x54`, reversed, encoder 2 |
| PS4 receiver | I2C3 | `0x55` |
| MPU6050 | shared I2C | `0x68` or `0x69` |
| ESP32 I2C | Yolo Uno default | SDA GPIO11, SCL GPIO12, 100 kHz |

The wheel-port order and all four reverse flags come from the provided OhStem
Python program that has already run correctly on this vehicle. The addresses
and pin map come from the matching OhStem C++ runtime and are pending the
diagnostic read above.

M1/M2/M3/E1/E2 are logical Motor Driver V2 ports. M1/M2/E1/E2 use I2C;
M3 requires local ESP32 PWM on GPIO5 (D2) and GPIO4 (A3), as defined by
[OhStem mdv2.py](https://github.com/AITT-VN/yolouno_extension_robotics/blob/main/mdv2.py).
M4's GPIO14 (A7) and GPIO13 (A6) are initialized at zero speed because the
vendored C++ driver enables local PWM only when all four M3/M4 pins are supplied.
Keep these four GPIOs reserved for the motor driver. Encoder counters remain
on I2C; do not treat E1/E2 as ESP32 PCNT pins.

## Deliberately excluded

S1 and S2 are not used by this firmware. LDS02RR now uses A1/GPIO2 UART RX in
the A0/A1 Grove port and M4 GPIO14/13. Electrical calibration remains
unverified; the operator-requested bench override in `orc-lds02rr-7` permits
manual START using PID at the 5 Hz default under a 100% duty ceiling
(`motor_control=pid`). Firmware and host allow targets from 5 to 6 Hz for both
bench and calibrated PID. Complete scans still cap near 5.82 Hz at 115200 baud,
so 6 Hz may produce partial scans. Boot/reconnect and watchdog stops remain
active. Firmware v6 restored fixed output with packet diagnostics; a later
request discussed a 7 Hz target. The current compatible v7 source validates
modulo-90 sequence progress before changing PID feedback, extending the packet
watchdog, or accepting the four points. Forward deltas 1–44 pass; delta 45 is
ambiguous and deltas 46–89 are rejected without moving the accepted baseline.
Duplicates and backwards indices remain visible in cumulative diagnostics. PID
consumes a new accepted speed sample once when its sample interval is ready;
absent new feedback it holds the startup duty until a watchdog stops the run. A
sustained overspeed stop requires three new measurements above
the 6.5 Hz software guard spanning at least 300 ms. Deadline readiness uses current health, while cumulative
misses remain diagnostic; a new explicit START is required after recovery. The
updated software has not been verified on hardware.
See [LDS02RR M4/A1](lidar-m4-a0.md). M3/M4 use separate, explicitly allocated
LEDC timers via the hub PWM backend, rather than automatic analogWrite channels.

## M3 conveyor bench verification

M3 is controlled independently from the four wheels by PS4 triggers: R2
commands positive conveyor speed and L2 commands reverse. Trigger readings
are assumed to use raw `0..1023` values; confirm the range from receiver data
before hardware operation. The mapper clamps them to that range, applies the
configured 12% deadzone, and scales the remaining travel proportionally to
`-100..100%`. Pressing both triggers beyond the deadzone stops the conveyor.
The default `kConveyorDirection` in
`include/hardware_map.h` is `+1`; change it to `-1` only if the verified motor
direction is opposite to the intended conveyor feed direction.

Before running the check, remove material from the belt, keep hands clear of
the rollers, and make sure the robot cannot move. Flash `s3_serial`, wait for
the motor driver and PS4 status to be ready, then test:

1. Release both triggers; M3 must remain stopped.
2. Press R2 gradually, then fully; the belt must move forward with speed
   increasing with trigger travel.
3. Press L2; the belt must reverse, again with proportional speed.
4. Press both triggers beyond the deadzone; the belt must stop. Release both
   triggers and confirm stop, then run forward with R2 and disconnect the PS4
   receiver; loss of fresh packets must stop the belt.
5. Confirm wheel calibration can remain locked while M3 responds. M3 still
   stops for a motor-driver I/O fault, expired software heartbeat, unavailable
   loop watchdog, diagnostic firmware, or global hardware stop.

If direction is wrong, stop the test and power down before changing the
conveyor wiring or setting `kConveyorDirection = -1`. Rebuild and repeat the
forward, reverse, neutral, and disconnect checks before normal operation.

## Calibration record

The kit documentation contains nominal hints (60 mm wheel and a nominal track
width), but those values are not calibration and are never used to unlock the
drive. The firmware keeps all vehicle measurements as sentinels until a bench
procedure is complete.

Before normal teleop unlocks, measure and copy into
`include/vehicle_measurements.h`:

1. Half of the front-to-rear wheel-centre distance, in metres.
2. Half of the left-to-right wheel-centre distance, in metres.
3. Effective wheel radius from a ten-revolution ground roll, in metres.
4. E1/E2 count change divided by ten after ten hand rotations.

Before odometry reports `ready`, also measure and record:

5. `kMeasuredE1EncoderPolarity` and `kMeasuredE2EncoderPolarity` (`+1` or
   `-1`) relative to the canonical wheel direction.
6. `kMeasuredGyroZPolarity` and the stationary
   `kMeasuredGyroZBiasRadps`; set `kMeasuredGyroZBiasValid` only after the
   stationary sample and axis sign have been reviewed.

Use `s3_diagnostic` commands `HELP`, `STATUS`, `RESET_ENCODERS`, `BASELINE`
and `GYRO_BIAS`. The diagnostic image never drives motors and never writes
calibration values back to source.

Runtime also retries missing I2C devices with a bounded backoff. A missing
Motor Driver V2 or PS4 receiver forces the motor stop path; a missing MPU6050
keeps drive separate from odometry and marks odometry degraded. Encoder
velocity outliers are rejected and become a fresh tick baseline so a counter
reset cannot jump the pose. The software heartbeat is an additional liveness
guard. The Arduino loop task is also subscribed to the ESP32 task watchdog,
using the framework's existing 5-second panic timeout. A watchdog registration
or feed failure locks motor commands. `WDT_STALL` in the diagnostic build
provides a controlled way to check watchdog reset reporting; an external
watchdog remains a separate hardware bring-up item.

## Commands

```powershell
pio run -e s3_diagnostic -t upload --upload-port COM5
pio run -e s3_wheel_test -t upload --upload-port COM5
pio run -e s3_serial -t upload --upload-port COM5
```

`s3_diagnostic` never drives motors. `s3_wheel_test` drives exactly one port
only after `ARM` then `1`–`4`; keep the chassis lifted and use any input as a
kill switch.

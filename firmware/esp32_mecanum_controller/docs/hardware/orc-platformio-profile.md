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
| Rear-left wheel | E1 | Motor Driver V2 `0x54`, reversed, encoder 1 |
| Rear-right wheel | E2 | Motor Driver V2 `0x54`, reversed, encoder 2 |
| PS4 receiver | I2C3 | `0x55` |
| MPU6050 | shared I2C | `0x68` or `0x69` |
| ESP32 I2C | Yolo Uno default | SDA GPIO11, SCL GPIO12, 100 kHz |

The wheel-port order and all four reverse flags come from the provided OhStem
Python program that has already run correctly on this vehicle. The addresses
and pin map come from the matching OhStem C++ runtime and are pending the
diagnostic read above.

M1/M2/E1/E2 are Motor Driver V2 ports. Do not probe them as ESP32 PWM or PCNT
GPIOs. The only direct ESP32 transport is the I2C bus.

## Deliberately excluded

M3, M4, S1, S2 and LiDAR are not installed. The firmware must not initialize
or command them.

## Calibration record

Known nominal values: wheel diameter 60 mm, left-to-right track 300 mm,
expected E1/E2 count 1496 ticks/wheel revolution (`11 * 4 * 34`).

Before normal teleop unlocks, measure and copy into
`include/vehicle_measurements.h`:

1. Half of the front-to-rear wheel-centre distance, in metres.
2. Effective wheel radius from a ten-revolution ground roll, in metres.
3. E1 count change divided by ten after ten hand rotations.

## Commands

```powershell
pio run -e s3_diagnostic -t upload --upload-port COM5
pio run -e s3_wheel_test -t upload --upload-port COM5
pio run -e s3_serial -t upload --upload-port COM5
```

`s3_diagnostic` never drives motors. `s3_wheel_test` drives exactly one port
only after `ARM` then `1`–`4`; keep the chassis lifted and use any input as a
kill switch.

# OpenBot integration firmware for the ORC/Yolo Uno AGV

This is a separate firmware target; it does not replace
`esp32_mecanum_controller`. It makes the existing Yolo Uno + Motor Driver V2
drivetrain speak the newline-delimited USB serial protocol used by the OpenBot
Android app.

## Hardware mapping

| AGV function | Existing connection | Firmware value |
|---|---|---:|
| Yolo Uno I2C SDA | ESP32-S3 GPIO | 11 |
| Yolo Uno I2C SCL | ESP32-S3 GPIO | 12 |
| Motor Driver V2 | I2C address | `0x54` |
| Front-left wheel | Driver port | `M1` / `0x01` |
| Front-right wheel | Driver port | `M2` / `0x02` |
| Rear-left wheel + encoder | Driver port | `E1` / `0x10` |
| Rear-right wheel + encoder | Driver port | `E2` / `0x20` |
| Android connection | ESP32-S3 native USB CDC | 115200, 8N1 |

The port assignment and all four `-1` direction signs are preserved from the
current `esp32_mecanum_controller/include/hardware_map.h`. Tune only the
constants in `include/openbot_config.h` if the physical vehicle differs.

## OpenBot protocol compatibility

- `c<left>,<right>` controls both left wheels and both right wheels. Values are
  clamped to `-255..255` and scaled to the driver's `-100..100` range.
- `h<timeout_ms>` arms the drivetrain watchdog. Motors cannot move until a
  valid heartbeat arrives and stop after it expires.
- `f` returns `fDIY:v:wb:` so the app recognizes a DIY OpenBot with battery
  voltage and rear-wheel RPM telemetry.
- `v<interval_ms>` and `w<interval_ms>` configure telemetry.
- Unsupported light, indicator, sonar, bumper, and notification commands are
  accepted and ignored.
- Every five seconds the firmware emits a diagnostic line beginning with
  `#OBSTAT`. OpenBot ignores this unknown header, while a serial terminal can
  use it to confirm firmware, driver, heartbeat, command, and parser state.

The stock OpenBot protocol has only left/right commands, so this compatibility
mode supports forward, reverse, and turning but **not lateral Mecanum motion**.
A future app extension would need a third lateral command.

## Build, test, and upload

Run these commands from this directory:

```powershell
pio test -e native
pio run -e yolo_uno_openbot
pio run -e yolo_uno_openbot -t upload
pio device monitor -b 115200
```

For the first powered-wheel test, lift the chassis clear of the floor. Connect
the motor battery as required by the Motor Driver V2, then verify each side at
low speed before putting the robot down.

## Quick serial smoke test

With a serial terminal that sends LF (`\n`) line endings:

```text
f
```

Expected reply:

```text
fDIY:v:wb:
```

The monitor also prints a boot line and a status line every five seconds:

```text
#OBBOOT version=orc-openbot-1.1.0 driver=ok
#OBSTAT version=orc-openbot-1.1.0 uptime_ms=5000 driver=ok heartbeat=inactive gate=closed hb_age_ms=na timeout_ms=750 cmd=0,0 rx_ok=1 rx_bad=0
```

`driver=missing` means the ESP32-S3 firmware is running but the Motor Driver
V2 did not answer at I2C address `0x54`. `heartbeat=inactive` is normal when a
PC serial monitor is connected instead of the Android app.

To test motion on a lifted chassis, repeatedly send `h750`, then send
`c40,40`. Send `c0,0` to stop. If heartbeat messages stop, the firmware stops
the motors within 750 ms.

## Calibration notes

- Voltage thresholds assume a 3-cell/12 V-class pack, matching OpenBot's DIY
  defaults. Change the three voltage constants for another battery.
- RPM uses a nominal `11 * 4 * 34 = 1496` encoder ticks per wheel revolution.
  It is display telemetry only; calibrate the constant before using it for
  measurements.
- Native USB enumerates as Espressif/Yolo Uno VID:PID `303A:1001`. The stock
  app can scan attached USB devices manually, but its automatic attach filter
  does not list this ID.

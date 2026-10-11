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
| Controller receiver | I2C address | `0x55` |
| Front-left wheel | Driver port | `M1` / `0x01` |
| Front-right wheel | Driver port | `M2` / `0x02` |
| Rear-left wheel + encoder | Driver port | `E1` / `0x10` |
| Rear-right wheel + encoder | Driver port | `E2` / `0x20` |
| Android connection | ESP32-S3 native USB CDC | 115200, 8N1 |
| Control hub RGB NeoPixel | ESP32-S3 GPIO | 48 (`PIN_NEOPIXEL` / `RGB_BUILTIN`) |

The current wheel direction signs are `M1=+1`, `M2=-1`, `E1=-1`, `E2=+1`.
They match `esp32_mecanum_controller/include/hardware_map.h`. The rear encoder
polarities and calibrated `1498` ticks/revolution also match the primary
firmware's `vehicle_measurements.h`.

## Control modes

The receiver at `0x55` remains paired with the controller, independently of
the phone. On startup the firmware selects receiver mode and lights the hub RGB
LED **green**. The controller's **B button** (decoded as `circle` by the
OhStem receiver) toggles to OpenBot mode; the LED turns **red**. Press B again
to return to receiver mode. The firmware stops all wheels at every handoff.
The RGB NeoPixel is refreshed every second so its mode colour appears after
the hub's power rail settles.

| Mode | Active motion source | Steering |
|---|---|---|
| Receiver, green | Controller left stick | Horizontal input has priority and spins in place; vertical input moves straight |
| OpenBot, red | Android app over USB CDC | `c<left>,<right>` becomes straight travel or an in-place spin |

In OpenBot mode the receiver is polled only for B. Moving its sticks cannot
override the app. In receiver mode USB commands are parsed, but cannot drive
the motors. A fresh OpenBot heartbeat and a new control command are required
after changing to the red mode. The app's camera model, Object Tracking and
Auto Mode remain on the phone; the resulting left/right commands use the same
wheel outputs as the receiver's turn-in-place motion.

## OpenBot protocol compatibility

- `c<left>,<right>` accepts OpenBot's `-255..255` channels. Their average
  drives straight. Their difference requests a turn; a turn above the 5%
  phone deadzone has priority and spins the vehicle in place. The receiver
  stick keeps the primary firmware's 12% deadzone.
- `h<timeout_ms>` arms the drivetrain watchdog. Motors cannot move until a
  valid heartbeat arrives and stop after it expires.
- `f` returns `fDIY:v:wb:` so the app recognizes a DIY OpenBot with battery
  voltage and rear-wheel RPM telemetry.
- `v<interval_ms>` and `w<interval_ms>` configure telemetry. Voltage starts at
  1000 ms (the OpenBot default); `v250` sends its first reading immediately.
- Unsupported light, indicator, sonar, bumper, and notification commands are
  accepted and ignored.
- `?` prints the compact `#OBSTAT` line and a multi-line ORC K2/OpenBot
  diagnostic report on demand. This keeps diagnostic traffic off the app's
  continuous USB stream, which processes every received line. The report
  includes mode, hardware/link state, battery, logical and physical wheel
  duty, raw encoder counts, deltas since the preceding report, and RPM.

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

The monitor prints a boot line. Send `?` followed by LF to request both status
formats:

```text
#OBBOOT version=orc-openbot-1.2.1 driver=ok receiver=ok
#OBSTAT version=orc-openbot-1.2.1 uptime_ms=1500 driver=ok mode=receiver receiver=ok controller=connected heartbeat=inactive gate=open hb_age_ms=na timeout_ms=750 cmd=0,0 rx_ok=1 rx_bad=0
#
#========== ORC K2 / OPENBOT STATUS ==========
#STATE     : ready | MODE: RECEIVER | STOP: zero command
#HARDWARE  : MDV2=OK | PS4_RECEIVER=OK | PS4=CONNECTED | PS4_BYTES=30 | PS4_STATUS=0x01
#LINK      : USB_CDC=ENABLED | HEARTBEAT=WAITING | age=N/A | timeout=750 ms
#BATTERY   : 12.1 V
#COMMAND   : stop | receiver(leftX,leftY)=(0,0) | phone(left,right)=(0,0)
#WHEELS    : duty(logical FL,FR,RL,RR)=(0,0,0,0)% | driver(M1,M2,E1,E2)=(0,0,0,0)%
#ENCODERS  : E1 raw=-21365 delta=0 rpm=0.0 | E2 raw=-1062 delta=0 rpm=0.0
#IMU/ODOM  : not initialized in OpenBot firmware
#PROTOCOL  : fDIY:v:wb: | rx_ok=1 | rx_bad=0 | uptime=1500 ms
#=============================================
```

`driver=missing` means the Motor Driver V2 did not answer at `0x54`;
`receiver=missing` means the controller module did not answer at `0x55`.
`heartbeat=inactive` is normal in green receiver mode.
The firmware waits 500 ms before I2C initialization, as the primary firmware
does, and uses the same `Gamepad::update()` connection test. `PS4_RECEIVER=OK`
only confirms that I2C address `0x55` responded; `PS4=CONNECTED` additionally
requires a valid paired-controller packet. For a disconnected report, inspect
`PS4_BYTES` (normally 30) and `PS4_STATUS` (nonzero when paired).
`USB_CDC=ENABLED` only means that the USB serial interface was compiled in;
it does not confirm that an Android phone has opened the port. The first
encoder delta is zero because the firmware has no earlier sample. Battery
readings below the configured minimum carry a warning in the report. IMU and
odometry are deliberately marked unavailable here: this firmware does not
initialize either sensor/estimator from the primary ROS-oriented firmware.

To test phone motion on a lifted chassis, press B so the LED is red, repeatedly
send `h750`, then send `c40,40`. Send `c0,0` to stop. If heartbeat messages
stop, the firmware stops the motors within 750 ms.

## Calibration notes

- Voltage thresholds assume a 3-cell/12 V-class pack, matching OpenBot's DIY
  defaults. Change the three voltage constants for another battery.
- RPM uses the measured common scale of `1498` encoder ticks per wheel
  revolution and the measured E1/E2 polarities. It is display telemetry only.
- Native USB enumerates as Espressif/Yolo Uno VID:PID `303A:1001`. The stock
  app can scan attached USB devices manually, but its automatic attach filter
  does not list this ID.

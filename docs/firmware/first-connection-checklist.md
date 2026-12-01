# First vehicle connection checklist — 20 October 2026

This checklist separates the offline software preflight from the first physical
connection. A successful offline manifest does not verify the board, wiring,
power source, motor response, LiDAR readings, or stop behavior.

## Offline preflight command

Run this from the repository root. It runs local tests/builds and reads the
already-installed PlatformIO package inventory; it never installs packages,
opens a port, uploads, or starts hardware.

```powershell
& "D:\Python\python-3.11.9\python.exe" scripts\test\firmware_offline_preflight.py `
  --python "D:\Python\python-3.11.9\python.exe" `
  --pio "C:\Users\84919\.platformio\penv\Scripts\platformio.exe"
```

The script prints the run's `manifest.json` path under
`logs\firmware-preflight\runs\`. Keep the manifest with its `artifacts/`
directory. `offline_ready: true` means every required offline test, build, and
identity check passed against stable, clean firmware production inputs.
`hardware_verified` remains `false`, so the manifest makes no hardware
acceptance claim. If dashboard checks are explicitly skipped, the manifest
records the skip and `offline_ready` remains false.

## Passive discovery: before connecting the vehicle

- Confirm the offline preflight manifest reports `offline_ready: true`. Keep
  the manifest and its `artifacts/` directory together. Record the expected
  `source_revision`, `source_fingerprint`, `firmware_control_revision`, and
  build environment for the image that will be read back.
- Check that the intended board and wiring are identified. Keep motor power
  disconnected for the initial USB connection. Do not infer a motor voltage,
  current, or duty rating from the firmware configuration.
- Find the serial port on the day of the test and select the observed port
  manually. Do not assume the port is `COM5`.

For Windows, `pio device list` can list available ports. After the operator
chooses the observed port, a serial monitor can be opened manually at 115200
baud, for example:

```powershell
pio device monitor --port <observed-port> --baud 115200
```

Do not run these commands as part of the offline preflight. Do not upload or
flash firmware during this first connection. If the board needs programming,
stop and get separate authorization. The bundled `firmware.bin` is the
application image only; it is not a universal standalone flash image. A later
authorized upload must use PlatformIO with the verified source/cache and its
configured image layout. Do not guess flash offsets.

## Initial readback with motor power disconnected

1. Connect USB only and read the boot banner. Match `firmware`,
   `firmware_control_revision`, `source_revision`, `source_dirty`,
   `source_dirty_known`, `build_environment`, and `source_fingerprint` against
   the selected manifest. The image must report the expected environment.
2. Confirm the board reports STOP and `duty_raw=0`. Check the LiDAR mapping:
   UART RX GPIO9, PWM GPIO8, external TB6612 on Grove D5/D6, and no direction
   GPIO (`firmware/esp32_mecanum_controller/include/hardware_map.h`). For the
   diagnostic image, confirm it remains read-only.
3. Send only passive `hello` or `status` requests while checking identity and
   STOP. Do not send `probe`, `start`, a target change, or wheel-test commands.
4. If the identity, pin mapping, or stopped state differs from the manifest,
   stop the session and save the readback for diagnosis. Do not energize motor
   power.

## Later authorized flashing

After passive discovery, use the separately authorized flashing stage in the
[Wi-Fi bench checklist](../hardware/2026-11-19-wifi-drive-bench-checklist.md).
Use PlatformIO's configured image layout, then repeat the identity readback
described in [build identity](build-identity.md) before any motion.

## Physical checks before any motor test

- Identify the actual motor and power-source ratings from reliable markings or
  measurement. Check wiring, polarity, connector mapping, and the power path.
  The offline preflight cannot establish these facts.
- Keep the vehicle secured and make sure the operator can reach the physical
  power disconnect. Confirm the expected STOP path and current
  `control_source` lease behavior before considering a manual START.
- Use regulated external 5 V for the LiDAR/TB6612 supply, never the battery
  rail; follow the [electrical interface](../../firmware/esp32_mecanum_controller/docs/hardware/lidar-specification.md#electrical-interface).
- Before the first LiDAR START, identify and verify the rating of whatever load
  is on M4, and guard it. M4 GPIO14 IN1 is HIGH / GPIO13 IN2 LOW (full on)
  while LiDAR runs, independently of the LiDAR PWM ceiling; both are LOW at
  boot and on LiDAR emergency stop
  (`firmware/esp32_mecanum_controller/src/drivers/local_motor_pwm.h`,
  `firmware/esp32_mecanum_controller/src/lidar_io/lidar_runtime.cpp`).
- START remains a deliberate operator action. Only issue it when the operator
  is physically ready and the motor power path has been checked.
- Keep the default 5 Hz target for the first controlled observation. Consider
  5.5 or 6 Hz only after the motor and power source are appropriate for the
  test. At 115200 baud, 6 Hz can exceed the available serial bandwidth and may
  produce partial scans; it does not guarantee 360 points.
- Check STOP after each stage and record the observed stop response and
  latency. Test the intended command-source handoff and disconnect behavior.

## Resource and load observations

Capture `hello`/`status` resource data at idle, then during staged concurrent
loads. Record CPU, free heap, minimum free stack, service-loop gaps, scan
quality, packet and queue drops, control-cycle timing, and deadline misses.
Run the intended workload for a ten-minute soak and save the actual samples.
Compare the results with the real board and component requirements; this
checklist sets no fabricated hardware limits.

Report offline results and physical acceptance separately. A passing offline
manifest always has `hardware_verified: false`; only the observed board checks
can establish hardware acceptance.

## References

- [Firmware build identity](build-identity.md) explains the revision and
  fingerprint fields.
- [Firmware resource verification](resource-verification.md) describes the
  runtime counters and the limits of host testing.
- [LDS02RR integration specification](../../firmware/esp32_mecanum_controller/docs/hardware/lidar-specification.md) defines the current
  D5/D6 wiring, startup control, and power-validation limits.
- [Firmware project guide](../../firmware/esp32_mecanum_controller/README.md)
  lists the PlatformIO environments and their purposes.

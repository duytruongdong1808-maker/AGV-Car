# LDS02RR LiDAR Integration Specification

## Scope and supported configuration

This document defines the current LDS02RR integration on the ORC K2 control hub: external TB6612FNG motor drive, Grove D5/D6 wiring, USB scan transport, and closed-loop speed control. It supersedes the separate D5/D6 wiring notes, M4/A1 experiment notes, and soft-start report. Historical experiments remain available in Git history.

| Property | Current configuration |
| --- | --- |
| Firmware identity | `orc-lds02rr-8`, control revision `3` |
| Board / sensor | `ORC_K2` / `LDS02RR` |
| Motor interface | External TB6612FNG, logical port `D5` |
| UART | UART1 RX GPIO9, 115200 baud, 8N1; no UART TX connection |
| Motor PWM | GPIO8, 10 kHz, 11-bit, LEDC timer1/channel2 |
| Direction | Hard-wired at TB6612; `dir_gpio=-1` |
| Default speed | 5 Hz / 300 RPM |
| Accepted target range | 5-6 Hz; complete scans at 6 Hz are not guaranteed |
| Control cycle | 50 Hz / 20 ms |
| Transport | Native USB CDC, newline-delimited JSON, `lds02rr-usb.v1` |

## Electrical interface

The following describes the established project wiring. Verify the physical hub revision and pin mapping before applying it to another board.

| Connection | Destination |
| --- | --- |
| Grove D5/D6 yellow wire, D5 / GPIO8 | TB6612 PWMA |
| LiDAR TX, 3.3 V logic | Grove D5/D6 white wire, D6 / GPIO9 |
| LiDAR RX | Unconnected |
| Grove black wire | Common ground |
| Grove red supply wire | Unconnected and insulated |
| External regulated USB 5 V supply | TB6612 VM, LiDAR VCC, and input of the 5 V-to-3.3 V regulator |
| Regulator 3.3 V output | TB6612 VCC, STBY, and AIN1 |
| TB6612 AIN2, BIN1, BIN2, PWMB | Ground |
| TB6612 AO1 / AO2 | LiDAR MOT+ / MOT- |
| Common ground | Hub, TB6612, LiDAR, external supply, and regulator |

The laptop powers the hub through USB. Do not parallel the external 5 V supply with the hub supply. Do not connect AO2 directly to ground or apply the robot's 7-12 V battery rail to the LiDAR. Disconnect power before changing wiring.

The D5/D6 mapping was established by project-specific GPIO measurements. Earlier D3/D4 experiments did not produce the expected signal on the yellow lead; board labels and generic Yolo Uno pin assignments must not substitute for verification on the actual hub.

M4 is initialized and follows LiDAR operation: GPIO14 IN1 HIGH / GPIO13 IN2 LOW (full on) while LiDAR runs, independently of the LiDAR PWM ceiling. Both pins are LOW at boot and on LiDAR emergency stop. Before the first START, identify the M4 load, verify its rating, and guard it (`include/hardware_map.h`, `src/drivers/local_motor_pwm.h`, `src/lidar_io/lidar_runtime.cpp`). The LiDAR uses RX GPIO9 and PWM GPIO8, not M4 or the former A1 UART input (`include/hardware_map.h`). M3 retains GPIO5/4 and LEDC timer0/channel0/1; drive wheels retain M1/M2/E1/E2.

## Motor startup and speed regulation

1. **Idle:** boot, reconnect, and STOP do not automatically start the LiDAR. Diagnostic firmware prohibits motor operation.
2. **Startup:** an explicit START begins at 50% duty, capped by any lower validated duty limit.
3. **Open-loop ramp:** until an accepted positive-speed packet arrives, duty increases linearly toward the 80% ceiling over 1000 ms. With the default ceiling, the nominal 0/500/1000 ms points are 50/65/80%. Duty then remains bounded while the startup watchdog awaits feedback.
4. **Feedback handoff:** the first accepted positive-speed packet ends the ramp. The PID integral is reseeded from the startup duty, rather than the instantaneous ramp output, before closed-loop regulation begins.
5. **Closed-loop operation:** PID tracks the selected speed with Kp=0.003, Ki=0.001, Kd=0 and a 20 ms sample period. A new or pending speed sample is consumed only when the PID interval is ready. Without a new sample, the output is held until the packet watchdog stops operation.
6. **Stop and restart:** init/START/STOP reset startup state. Feedback loss does not restart the ramp within the same run; a new explicit START is required after a stop.

Conditional anti-windup prevents integral updates when the error would drive the calculated output farther into saturation. The 80% operational ceiling is applied both inside the PID and in the runtime output callback. Fixed running duty is disabled (`kLidarFixedRunningDuty=0`); 80% is a ceiling, not a constant speed command.

The configuration in `include/vehicle_measurements.h` is:

```cpp
kLidarFixedFullDuty = false;
kLidarFixedRunningDuty = 0.0f;
kLidarSpeedDutyCeiling = 0.8f;
kLidarStartupDuty = 0.5f;
kLidarStartupRampMs = 1000;
```

`kMeasuredLidarMaxDuty=0` records the absence of a validated power calibration. The explicit bench override remains enabled. Consequently, `max_duty=1.0` describes the underlying bench permission for host compatibility, while `speed_duty_ceiling=0.8` describes the actual speed-control profile. Neither value is proof of measured motor voltage or current. `duty_raw/2048` gives the applied duty fraction; 80% is approximately raw duty 1638.

## Safety and command ownership

| Condition | Response |
| --- | --- |
| No accepted packet within 7 s of START | Startup timeout STOP |
| Accepted packet feedback absent for 1.5 s | Packet timeout STOP |
| Speed below 75% of target after 10 s | Low-speed STOP; threshold is 3.75 Hz at a 5 Hz target |
| Control-source heartbeat/lease expires after 4 s | Heartbeat timeout STOP |
| Speed exceeds 6.5 Hz across at least 3 accepted samples and a 300 ms dwell | Overspeed STOP |
| PWM feedback fault, hardware interlock, control deadline failure, or watchdog failure | STOP |

These conditions stop operation; they do not schedule a speed change after a fixed settling period. The overspeed threshold is a software guard, not a motor rating.

The control task owns UART, decoding, PID, and PWM, with a 512-byte UART read budget per cycle. The communications task handles USB commands and complete JSON frames through bounded queues. STOP has a dedicated priority path and clears pending starts. New frames can replace pending frames; drop counters expose this behavior.

The PS4 Circle button toggles the LiDAR on a press edge. A release must be observed after boot/reconnect before a press can start operation. Holding the button does not repeat START. PS4-owned operation requires fresh controller packets; stale packets are rejected using the controller's 125 ms freshness window and the next control cycle stops the LiDAR. USB traffic does not renew a PS4 lease. USB-owned operation does not require PS4 connectivity. START while already running does not transfer ownership; STOP is accepted from either source.

PCNT observes electrical edges on the GPIO8 PWM pad, not mechanical motor RPM. Partial-duty PWM is checked against the expected 9-11 kHz band after its feedback window. Full duty is a constant HIGH signal and cannot be validated by counting 10 kHz edges; the default speed profile stays below full duty.

## Packet processing and scan transport

The driver accepts 22-byte XV11-family packets beginning with `0xFA`, with indices `0xA0..0xF9`. Each packet carries four readings; 90 packets describe 360 angular slots. The two-byte speed field represents RPM multiplied by 64.

Checksum, positive speed, and sequence progress gate speed feedback and scan updates. Modulo-90 index deltas 1-44 are accepted; zero is a duplicate, 45 is ambiguous, and 46-89 are backwards. Rejected packets do not advance the accepted sequence baseline, refresh the packet watchdog, update PID, or emit scan points. Parser resynchronization preserves bounded candidate suffixes after damaged packets. Missing scan bins remain unknown; previous-frame readings are not substituted.

`valid_packets` counts checksum-valid callbacks; `measurement_packets` counts accepted measurement packets. Zero-speed packets, invalid indices, duplicate/backwards progress, invalid-distance flags, strength warnings, and usable readings have separate diagnostics.

Scan JSON contains `ranges_mm[360]`, `quality[360]`, timing, `boot_id`, sequence number, and packet/point/drop diagnostics. Zero range denotes invalid or missing data. Driver callback angles are already mapped for LDS02RR; do not apply a second angle inversion.

Distinguish the following measurements:

- `status.scan_hz`: packet-reported RPM divided by 60, used for motor feedback.
- `scan.scan_hz`: `1000000 / scan_time_us`, derived from assembled revolution timing.
- `pwm_hz`: electrical PWM frequency, unrelated to mechanical revolutions per second.

At 115200 baud and 10 UART bits per byte, a complete 90-packet stream has a theoretical ceiling of `115200 / (90 * 22 * 10)`, approximately 5.818 revolutions/s. A 6 Hz target can therefore produce missing packets. Evaluate missing packets, usable points, checksum errors, and sequence errors alongside displayed speed. A radar display is sensor-centric scan visualization, not an occupancy map or proof of SLAM.

## Host compatibility and operation

`hello/status` must identify `ORC_K2`, `LDS02RR`, firmware `orc-lds02rr-8`, control revision `3`, `rx_gpio=9`, `pwm_gpio=8`, `dir_gpio=-1`, `motor_port=D5`, `motor_driver=TB6612FNG`, and `motor_bus_required=false`. The active profile also reports `motor_control=pid`, `startup_duty=0.5`, `speed_duty_ceiling=0.8`, and `startup_ramp_ms=1000`.

The host bridge checks the supported identity and rejects earlier M4/A1 firmware identities. Restart the radar backend after updating host software. Firmware supports `hello`, `status`, `ping`, `start`, `stop`, `target N`, `stream ros`, and `stream off` in the current runtime; diagnostic mode still prohibits START. Host connection/disconnection may request STOP, but does not authorize automatic motor startup.

Use the repository's [ROS 2 and radar guide](../../../../ros2_ws/src/vehicle_lidar/README.md) for host installation and launch commands. Typical operation is: connect to the identified board, inspect fresh identity/status and STOP, explicitly START, inspect speed and scan quality, then STOP and confirm physical standstill.

## Verification status and troubleshooting

The soft-start implementation previously passed 237 native tests and the `s3_serial` build. The user subsequently reported that the flashed firmware operates as intended. Software tests establish control-path behavior; they do not establish a universal physical settling time, electrical calibration, or complete-scan quality under every supply/load condition. No additional hardware testing is implied by this documentation update.

When investigating startup, capture target speed, packet RPM, applied duty, first accepted packet time, checksum/index errors, and missing packets using unchanged wiring and supply conditions. Do not infer a mechanical or wiring fault from scan-frame frequency alone.

Repeated `Wire ... Error 263` followed by `task_wdt ... orc_control` indicates an I2C/control-path issue to investigate, rather than proof of a LiDAR protocol fault. Verify power to Motor Driver V2 and check SDA GPIO11/SCL GPIO12; relevant device addresses include Motor Driver V2 `0x54`, PS4 receiver `0x55`, and MPU6050 `0x68`/`0x69`. If appropriate for the established setup, remove hub USB and robot power, restore robot power, then reconnect USB. The `s3_i2c_scan` environment provides bus diagnostics; it is a separate diagnostic firmware, not part of normal LiDAR operation.

Earlier M4/A1 and D3/D4 experiments are superseded. Their pin assignments, fixed-full-duty results, and historical COM-port numbers must not be used as instructions for this configuration.

## Implementation references

Paths below are relative to `firmware/esp32_mecanum_controller/`.

| Source | Responsibility |
| --- | --- |
| `include/hardware_map.h` | GPIO assignments, UART and control frequency |
| `include/vehicle_measurements.h` | Duty profile and bench/calibration settings |
| `src/lidar_runtime.cpp` | Startup configuration, callbacks, commands and watchdog integration |
| `lib/LDS02RR/src/LDS_NEATO_XV11.cpp` | Startup ramp, packet validation and PID handoff |
| `lib/LDS02RR/src/PID_v1_0_0.cpp` | PID computation and conditional anti-windup |
| `lib/lidar/lidar_policy.h`, `lib/lidar/bench_logic.h` | Duty limits, feedback and timeout policies |
| `src/lidar_console.cpp` | Identity/status and scan serialization |
| `test/test_lds02rr_driver.cpp`, `test/test_lidar_policy.cpp` | Startup and safety regression coverage |

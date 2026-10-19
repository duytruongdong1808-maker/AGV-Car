# Firmware optimization and verification status

Objective: improve the complete ESP32 mecanum firmware until its required
behavior, resource bounds, failure handling, and hardware operation are verified.
Passing host tests alone does not establish completion of this objective.

## Required outcomes

| Area | Acceptance evidence | Current status |
| --- | --- | --- |
| LiDAR control | Real driver tests prove bounded startup, no integration of stale feedback, accepted index progression, watchdog expiry on repeated packets, reset and clock wrap handling. | In progress; two faults reproduced on `d36ba25`. |
| Drivetrain commands | NaN/infinite inputs and invalid configuration never become nonzero motor output; valid direction, desaturation, stop and recovery behavior remain covered. | NaN input to `MotorCommandAdapter` reproduced as accepted 100% output; fix required. |
| Communication scheduling | Slow HTTP does not prevent USB command/heartbeat servicing; each serial stream has one owner; background logs are bounded. | HTTP and LiDAR USB currently share one communications task; isolation required. |
| Runtime timing | 50 Hz control retains deadline checks and independent watchdog; sampling, stop and communication budgets are observable under load. | Existing whole-cycle and resource telemetry; loaded timing evidence still required. |
| Memory and queues | Runtime queues and parsing are bounded; overflow has explicit behavior; CPU, free/minimum/largest heap and task stack margins are measured. | Static queues and CPU/heap telemetry exist; stack and loaded measurements need audit. |
| Sensor and I2C failures | Missing/short/stale samples stop or degrade the appropriate subsystem; reconnect stays bounded; independent actuator ownership is preserved. | Existing native tests and bounded I2C timeout; complete current-state audit in progress. |
| Build identity | Running firmware exposes an immutable revision sufficient to distinguish fixed and older compatible images. | All current images still report `orc-lds02rr-7`; provenance improvement required. |
| Software validation | Full native suite and serial/diagnostic/wheel-test builds pass on the final commits; meaningful regressions exercise the actual drivers. | Baseline: 195 native tests; three firmware builds reported passing. Revalidate changed packages. |
| Host compatibility | Existing LiDAR protocol/stop behavior remains compatible; changed contracts have regression coverage. | Baseline: 111 host tests passed, one ROS test skipped on Windows. |
| Physical verification | Verify motor rail/rating, startup, RPM regulation, concurrent wheel/conveyor/network load, disconnects and extended operation on the actual kit. | Not performed; calibration remains unverified. No hardware operation is authorized by this record. |

## Confirmed baseline observations

- `d5faeba` prevents invalid-index packets from updating PID and adds bounded
  parser resynchronization. An independent 2,114-case stream recovery probe passed.
- `d36ba25` accepts the user-requested 5–6 Hz target range, defaults to 5 Hz,
  and stops on three fresh readings above 6.5 Hz spanning at least 300 ms.
- At UART 115200 8N1, a full revolution of 90 packets of 22 bytes has a theoretical
  maximum of approximately 5.82 Hz. A 6 Hz target cannot guarantee complete
  360-slot revolutions through this transport. Missing measurements remain unknown.
- On the actual current driver, the first loop without UART feedback requests
  100% duty. With a last accepted speed of 4 Hz, one second without new packets
  increases duty from approximately 68.1% to 74.1%.
- Repeated identical indices can refresh packet health for 60 seconds while
  producing no completed scan. A CRC-valid duplicate reporting zero speed can
  change PID feedback and request 100% duty.
- A native probe of the actual motor adapter accepts NaN duty and sends 100%.
- The installed Arduino WebServer parser performs timed/blocking reads; its
  service currently precedes USB polling in the same firmware task.

## Constraints

Keep the user's 5–6 Hz recommendation and 5 Hz default. Preserve explicit START,
STOP priority, PS4 ownership/freshness, calibration locks, separate M3/M4 timers,
and strict checksum/range validation. Do not invent electrical calibration or
raise power ceilings to make tests pass. Hardware acceptance, publication,
flashing, and motor operation require their own evidence and applicable user
authorization. Keep verified changes local unless pushing is requested.

This record is an acceptance audit, not a claim that firmware is fully optimized.

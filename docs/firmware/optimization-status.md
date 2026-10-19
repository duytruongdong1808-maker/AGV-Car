# Firmware optimization and verification status

Objective: improve the complete ESP32 mecanum firmware until its required
behavior, resource bounds, failure handling, and hardware operation are verified.
Passing host tests alone does not establish completion of this objective.

## Required outcomes

| Area | Acceptance evidence | Current status |
| --- | --- | --- |
| LiDAR control | Real driver tests prove bounded startup, no integration of stale feedback, accepted index progression, watchdog expiry on repeated packets, reset and clock wrap handling. | Software regressions pass for `f94f085` and `dcbca26`; PID and startup now share the effective actuator ceiling. Motor regulation remains a physical acceptance item. |
| Drivetrain commands | NaN/infinite inputs and invalid configuration never become nonzero motor output; valid direction, desaturation, stop and recovery behavior remain covered. | Fixed in `6c84f6b`; parent inspected commit and ran actual adapter/control tests. Final integrated native and board checks passed. |
| Communication scheduling | Slow HTTP does not prevent USB command/heartbeat servicing; each serial stream has one owner; background logs are bounded. | Separate USB priority-2 and HTTP priority-1 tasks on core 0; control remains priority 3 on core 1. Queue/partial-line regressions and board builds pass; target scheduling under load remains unmeasured. |
| Runtime timing | 50 Hz control retains deadline checks and independent watchdog; sampling, stop and communication budgets are observable under load. | Control timing and USB/HTTP maximum service gaps are exposed. Counter/wrap/concurrency tests pass; target timing and physical stop latency still require measurement. |
| Memory and queues | Runtime queues and parsing are bounded; overflow has explicit behavior; CPU, free/minimum/largest heap and task stack margins are measured. | Static queues, saturating atomic log-drop counts, CPU/heap and stack metrics are implemented and compiled. Linked RAM for `s3_serial` is 76,236 bytes; runtime heap and stack headroom have not been measured on the kit. |
| Sensor and I2C failures | Missing/short/stale samples stop or degrade the appropriate subsystem; reconnect stays bounded; independent actuator ownership is preserved. | Existing MPU/PS4/controller native coverage passes; source audit confirms 5 ms I2C transactions and bounded reconnect initialization. Electrical bus-loss and independent motor-stop behavior remain unverified. |
| Build identity | Running firmware exposes an immutable revision sufficient to distinguish fixed and older compatible images. | Control revision 2 is required for host START; source revision/fingerprint/environment and boot identity are present in all three loadable binaries. Device readback remains pending. |
| Software validation | Full native suite and serial/diagnostic/wheel-test builds pass on the final commits; meaningful regressions exercise the actual drivers. | Verified code `54d28d4`: 226 native tests, all three board builds, and a serial build from a tracked-source archive without secrets pass. |
| Host compatibility | Existing LiDAR protocol/stop behavior remains compatible; changed contracts have regression coverage. | 131 Python tests pass, including host protocol and metadata tests; one ROS test skips on Windows. Old control revisions retain read-only discovery but are intentionally locked against START. |
| Physical verification | Verify motor rail/rating, startup, RPM regulation, concurrent wheel/conveyor/network load, disconnects and extended operation on the actual kit. | Not performed; calibration remains unverified. No hardware operation is authorized by this record. |

## Confirmed baseline observations

- `d5faeba` prevents invalid-index packets from updating PID and adds bounded
  parser resynchronization. An independent 2,114-case stream recovery probe passed.
- `d36ba25` accepts the user-requested 5–6 Hz target range, defaults to 5 Hz,
  and stops on three fresh readings above 6.5 Hz spanning at least 300 ms.
- At UART 115200 8N1, a full revolution of 90 packets of 22 bytes has a theoretical
  maximum of approximately 5.82 Hz. A 6 Hz target cannot guarantee complete
  360-slot revolutions through this transport. Missing measurements remain unknown.
- On baseline `d36ba25`, the first loop without UART feedback requests
  100% duty. With a last accepted speed of 4 Hz, one second without new packets
  increases duty from approximately 68.1% to 74.1%.
- On that baseline, repeated identical indices can refresh packet health for 60 seconds while
  producing no completed scan. A CRC-valid duplicate reporting zero speed can
  change PID feedback and request 100% duty.
- A native probe of the baseline motor adapter accepts NaN duty and sends 100%.
- The installed Arduino WebServer parser performs timed/blocking reads. Before
  `f9415af`, its service preceded USB polling in the same firmware task.

## Constraints

Keep the user's 5–6 Hz recommendation and 5 Hz default. Preserve explicit START,
STOP priority, PS4 ownership/freshness, calibration locks, separate M3/M4 timers,
and strict checksum/range validation. Do not invent electrical calibration or
raise power ceilings to make tests pass. Hardware acceptance, publication,
flashing, and motor operation require their own evidence and applicable user
authorization. Keep verified changes local unless pushing is requested.

This record is an acceptance audit, not a claim that firmware is fully optimized.

## External blocker

Three consecutive goal turns found no USB serial device. The current tree is
clean, production code is unchanged from the verified `54d28d4` revision, and
the three recorded firmware binary hashes still match their artifacts. The
remaining acceptance evidence requires the actual kit: power/motor rating,
device identity readback, RPM regulation, concurrent-load timing, stack/heap
headroom, physical stop latency and an extended run. No additional host-only
patch or test can establish those measurements. The full objective remains
unachieved; connect the kit and provide the electrical measurements before
resuming physical acceptance.

## Current goal run

- `5ae9af1` introduced this acceptance record.
- `6c84f6b` rejects non-finite motor inputs, invalid control configuration and
  overflowing derived wheel commands before motor writes. It appends an explicit
  invalid-command stop reason without changing existing enum values. The worker's
  full native run passed 211 tests; parent independently ran 26 adapter/control
  tests from the built binary, including failure and recovery paths.
- Parent independently recompiled the in-progress real LiDAR driver and verified
  the previous three reproductions are closed: no-feedback startup stays at 50%,
  stale feedback does not increase duty, and a duplicate zero-speed packet leaves
  accepted speed and duty unchanged. Shared source changes are not a final release.
- Additional sequence review required preserving the accepted baseline across
  invalid packets and accepting modulo-90 forward gaps of 1–44 packets. A delta
  of 45 is ambiguous and is conservatively rejected; strict scan framing remains.
- `f9415af` isolates HTTP and USB, queues complete human lines, and keeps RX live
  while a partially written log line finishes before protocol TX.
- `900c32f` and `65957f9` introduce source/control provenance, a no-secrets build
  fallback, and boot identity. Final binary inspection confirms identity is
  present in the serial, diagnostic and wheel-test flash images.
- `dcbca26` aligns PID output/integral limits and the startup seed with the
  effective actuator ceiling; cap, underspeed/overspeed recovery and reset
  regressions pass without changing calibration or gains.
- `dad0f9a` adds atomic service-gap/log-drop measurements, five-second stack
  sampling, shared bounded resource JSON and USB/HTTP access while streaming.
  `54d28d4` also merges sampled resource data into diagnostic STATUS.
- Final software validation ran against production code `54d28d4c8208d19dea56840a731a2c2f9cfcebb8`:
  226 native tests; 131 Python tests with one ROS skip; all three board builds;
  and a current tracked-source archive serial build with no `wifi_secrets.h`.
- `logs/firmware-final-validation.json` records the tested source revision,
  per-environment fingerprints, binary SHA-256 hashes, paths and log locations.
  It is local evidence, not a committed build output. The metadata headers
  report known clean production inputs; this document-only update does not
  change those inputs. Archive builds honestly report unknown Git provenance.
- Stack and service-gap APIs are present in the compiled serial object code.
  No host test or linked-memory size proves target CPU load, actual free heap,
  stack margin, RPM regulation or motor-stop latency. Follow
  [resource verification](resource-verification.md) for the physical run.
- Read-only USB serial enumeration during this goal run returned no devices.
  No firmware was flashed and no motor was operated. Physical acceptance remains
  incomplete; do not mark the objective complete on software-only results.
- Automatic approval review rejected deletion of the example-only ignored
  `wifi_secrets.h` with "blocked by policy". It remains in the working copy;
  no alternate deletion was attempted. The independent source-archive build
  verifies the missing-secrets path without modifying that file.

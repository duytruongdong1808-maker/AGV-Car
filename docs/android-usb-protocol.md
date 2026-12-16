# Android Full USB wire contract (v1)

This document defines the bounded byte stream shared by ESP32-S3 firmware and the Termux/ROS host. The existing Wi-Fi transport remains ORCD v4 datagrams and is not changed. Every operational Full USB record is authenticated; the only unsigned record is a fixed-size, no-authority `BOOT_CAPS` discovery. There is no unauthenticated command or motion path. Missing or invalid USB credentials leave remote drive disarmed.

## Framing

The encoded record is `COBS(raw_record) || 0x00`. COBS reserves zero as the delimiter so partial reads, coalesced records, boot text and garbage can be discarded without confusing record boundaries.

`raw_record` is the following little-endian byte layout:

| Offset | Size | Field | Rule |
|---:|---:|---|---|
| 0 | 4 | Magic `ORCU` | Exact bytes. |
| 4 | 1 | Version | `1`. |
| 5 | 1 | Channel | 1–7 below. |
| 6 | 1 | Flags | Authenticated host records may set bit 0 `OBSERVE_ONLY`; every other bit is zero. Device records and unsigned discovery keep flags zero. |
| 7 | 1 | Reserved | Must be zero. |
| 8 | `LIDAR_HEARTBEAT` | Host sends the first 8 bytes of a recent inner STATE tag. Board replies with the same 8 bytes and its little-endian `micros()` sampled for TX. Authenticated both ways. It maintains LiDAR liveness and anchors sample age, without updating the drive lease. |
| 8 | 4 | Epoch | Nonzero device-issued connection generation, shared in both directions. |
| 12 | 4 | Sequence | Monotonic per sender across all channels. |
| 16 | 2 | Payload length | 0–512 bytes. |
| 18 | 0–512 | Payload | Channel payload. |
| 18 + length | 32 | HMAC-SHA256 | Over header and payload, using the locally provisioned key. |

The existing ORCD v4 secret must be at least 32 ASCII bytes and stays out of source control, fixtures, logs and public firmware artifacts. The outer transport key is `lowercase_hex(HMAC-SHA256(drive_secret, "ORC-USB-TRANSPORT-v1"))`; the inner DRIVE datagram continues to use the original secret. Python `derive_usb_key` and firmware `derive_usb_key` use the same domain separation. HMAC authenticates but does not encrypt sensor data. `OBSERVE_ONLY` is a host-to-device authority flag authenticated by that HMAC: it is selected on the first valid inner HELLO and must remain unchanged on every host record for the transport epoch. Firmware treats a changed value as a session fault, revokes Drive Link, and accepts no new authority until the USB transport is physically reconnected. The device never sets the host flag. A legacy firmware decoder that requires zero flags drops an observe-only record, so mixed revisions fail closed.

Maximum raw record size is 562 bytes; maximum encoded frame including delimiter is 566 bytes. The stream decoder stores at most one encoded frame. If the bound is exceeded, it discards through the next delimiter and resumes. It never allocates based on an untrusted length. A truncated tag, extra bytes, unknown channel, bad header, bad MAC, stale epoch or replayed sequence produces no record.

Sequence freshness uses 32-bit serial arithmetic: `delta = (new - previous) mod 2^32` must be in `[1, 0x7fffffff]`. Both directions use independent counters, starting at one and advancing across all channels. A reconnect establishes a new nonzero epoch and a fresh ORCD v4 handshake; a reboot changes the boot ID and epoch. No old sequence or lease resumes. The epoch is not a timestamp and is not accepted from a ROS parameter.

## Channels

| ID | Name | Payload |
|---:|---|---|
| 1 | `BOOT_CAPS` | Fixed 32-byte `<u16 board_code, u8 schema, u8 reserved, u32 boot_id, char build_id[16], u32 capabilities, u32 status_flags>`. Board code `0x4b32` means ORC K2; schema is `1`; reserved is zero; build ID is ASCII and NUL-padded. Capability bits 0–4 are DRIVE-v4, STATE-in-DRIVE, SCAN, HARDWARE, and LiDAR control. Status bits 0–3 are drive-key-present, measured hardware profile valid, diagnostic-only, and drive calibration ready. A keyed device signs CAPS with its current epoch/sequence. Without a key it may send only `epoch=0`, `seq=0`, zero tag, board code/schema, build ID `unprovisioned`, zero capabilities/status; the decoder marks it unauthenticated and consumers may display it but cannot grant authority. |
| 2 | `DRIVE` | Exactly one existing ORCD v4 datagram, including its existing HMAC, session, sequence and source-control rules. The USB adapter supplies a local transport identity; it does not weaken the ORCD session. |
| 3 | `SCAN` | Fragment header `<u32 lidar_boot_id, u32 scan_seq, u32 start_us, u32 end_us, u16 fragment_index, u16 fragment_count>` followed by 1–492 data bytes. Index is zero-based, count is 1–9, and one serialized scan is at most 4096 bytes. The reassembled scan data is `<u8 schema=1, u32 scan_time_us, u16 valid_points, u16 invalid_points, u16 missing_points, u16 packet_count, u16 missing_packets, u16 duplicate_packets, u16 out_of_order_packets, u32 checksum_errors, u16 ranges_mm[360], u16 quality[360]>`. Assembly is ordered and bounded; reboot/session change clears partial scans. LiDAR boot ID is distinct from the drive boot ID in CAPS/STATE. |
| 4 | `HARDWARE` | Fixed 47-byte `<u8 schema=2, u8 runtime_state, u16 flags, u32 sample_us, u16 lease_age_ms, u16 battery_mV, u8 fault_code, u8 control_source, i16 motor_duty_permille[4], f32 command_vx_vy_wz[3], f32 odom_vx_vy_wz[3], u8 control_loop_stop_reason>`. Floats are IEEE-754 little-endian and must be finite. Runtime state values follow firmware `RuntimeState` 0–4; fault codes follow `RuntimeFault` 0–8; source is 0 RViz, 1 PS4, 2 unknown; stop reason values follow firmware `StopReason` 0–11. Flags bits 0–15 are snapshot-stale, deadline-ok, drive-calibration-ready, odometry-calibration-ready, motor-driver-ready, motor-driver-IO-ok, PS4-receiver-ready, PS4-connected, IMU-ready, heartbeat-alive, control-watchdog-ready, PS4-active, odometry-valid, armed, motion-enabled, auto-locked. `sample_us` is from the same snapshot as odometry. This is interlock/status only; `/odom` and dynamic TF still come only from DRIVE STATE. |
| 5 | `LIDAR_REQUEST` | Fixed 15-byte `<u64 request_id, u32 expected_generation, u8 action, u16 target_millihz>`. Request ID is nonzero and strictly increasing within an epoch; it resets on reconnect. Action 1 is START (target 5000–6000 mHz); action 2 is STOP (target zero). START must match fresh firmware generation and still belong to the current authenticated Drive Link session when the control task applies it. STOP remains permitted without a Drive Link session or fresh status and invalidates older starts. |
| 6 | `LIDAR_RESULT` | Fixed 16-byte `<u64 request_id, u32 generation, u8 phase, u8 result, u16 reason_code>`. Phases 1/2/3 mean received/queued/firmware-acknowledged. Result 0/1 means accepted/rejected. Acknowledgement means the firmware control path applied the request; it does not prove motor rotation. |
| 7 | `LIDAR_STATUS` | Fixed 26-byte `<u64 request_id, u32 generation, u8 owner, u8 motor_state, u16 flags, u16 target_millihz, u16 speed_millihz, u32 sample_us, u16 reason_code>`. Owner is 0 none, 1 PS4, 2 USB, 3 Wi-Fi; state is 0 stopped, 1 starting, 2 running, 3 fault. Flag bits 0–5 mean connected, hardware-ready, streaming, PWM-ready, PWM-fault, and feedback-fresh. A status generation changes on ownership/state change. |

LiDAR reason codes are stable: `0 none`, `1 boot_stop`, `2 owner_busy`, `3 invalid_command`, `4 hardware_interlock`, `5 host_heartbeat_timeout`, `6 startup_timeout`, `7 packet_timeout`, `8 target_speed_not_reached`, `9 overspeed`, `10 driver_start_failed`, `11 pwm_fault`, `12 stale_generation`, `13 disconnected`.

## ROS LiDAR operator path

In `transport:=usb_only`, the dashboard sends `vehicle_operator_interfaces/srv/UsbLidarCommand` to `/robot/usb/lidar_command` with a host `request_id`, `action` (`start` or `stop`), and expected firmware `generation`. The service response means only that DriveBridge staged the request. DriveBridge is the sole ROS-side USB writer and serializes the bounded `LIDAR_REQUEST` through its existing transport timer. START requires the exclusive operator lease, a linked Drive Link session, and LiDAR status no older than 250 ms with the same generation, no other owner, hardware and PWM ready, and a fresh stationary drive snapshot. Fresh LiDAR measurement is checked after the motor starts. It requests the firmware's fixed 5.5 Hz target. STOP remains available with stale status and can supersede a queued START.

DriveBridge publishes `/robot/usb/lidar_status` events with the host request ID only when the firmware request ID matches the current request. `result` phases `received`, `queued`, and `acknowledged` preserve the firmware distinctions; a matching ACK still does not prove rotation. The `status` event reports owner, motor state, flags, speed, generation, and reason code. The gateway completes START only after a matching accepted firmware ACK, matching fresh USB-owned running/streaming feedback, and a scan no older than 1.5 s. It completes STOP only after an accepted ACK and fresh stopped feedback with no owner. A mismatch, malformed or stale status, firmware rejection, lease release, source handoff, or operation deadline cannot report success. START is never retried; the 2 s bridge ACK timeout and 8 s gateway feedback deadline each fail closed and queue one STOP when a START may have reached firmware.

The gateway launch keeps `transport:=wifi` as the default and retains the local HTTP radar worker for that profile. USB-only mode disables that worker and does not open a second sensor-control path. The RViz status panel shows the selected transport, actual control source, battery, LiDAR state, scan age, odometry age, safety reason, readiness blocker, and mission state.

## Session and queue contract

1. Firmware creates a nonzero random connection epoch and fresh boot ID, then emits signed CAPS while disarmed. If the drive key is absent, it emits only the fixed unsigned CAPS described above.
2. Host verifies the HMAC, ORC K2 board code, protocol and required capabilities. It binds the CAPS epoch, then sends ORCD v4 HELLO inside DRIVE using that epoch. Its authenticated outer flag selects observe-only for the whole transport session. Firmware reuses the current challenge/JOIN/Welcome session and RemoteLease; this handshake never arms the robot.
3. Only a later explicit operator Start may enter the existing ARM/Auto/one-goal flow. Reconnect creates a new session in DISARMED; no goal, source, lease, LiDAR start or command is restored automatically.
4. The control task keeps the existing latest-command mailbox. STATE, HARDWARE and LIDAR_STATUS are latest-value slots; missed periodic samples are dropped, not sent in a catch-up burst. Only one LiDAR request is outstanding. SCAN has at most one active assembly and one pending fragment; if it cannot keep up, discard the incomplete scan and report the sequence gap. DRIVE/STOP/LiDAR control traffic outranks SCAN. There is no unbounded queue or text output after the binary session starts.

The USB stream has one file-descriptor owner, one RX consumer and one TX writer. Each 5 ms nominal TX pass permits two writes up to 64 bytes each. Control and fresh STATE retain priority at each record boundary. STATE and LiDAR status target 20 Hz, hardware status targets 5 Hz. The firmware scheduler regression counts scan completion with all three streams enabled and the real per-call byte limit. A STOP supersedes pending ARM/command work. ACK, receipt time or queue admission is never treated as physical stop or LiDAR motion evidence.

Unknown or not-yet-implemented channel payloads are rejected by their consumers. A reader does not infer success from a partial record, a matching ACK alone, or receipt time.

## Cross-language fixtures

`tests/fixtures/usb_link/vectors.tsv` is the frozen public test corpus. Its key is explicitly test-only and represents the derived transport key; it must never provision the robot. Python and C++ must both encode to and decode from the same frames, including signed nested ORCD STOP/STATE samples, unsigned discovery, scan fragments, tamper rejection, every split offset, coalesced records, overflow recovery and wrap-safe sequence checks. A valid following frame must still be accepted after malformed input.

## Safety boundary

The outer USB epoch/sequence prevents stale transport records from crossing a reconnect. BOOT_CAPS bit 5 is required for the host/firmware pair. USB CMD, ARM and SET_SOURCE append the first 8 bytes of a recent inner STATE tag to the outer DRIVE payload. The board records proofs only after emitting the complete STATE, requires the current inner session, and rejects a proof aged 150 ms or more before passing the packet to Drive Link. STOP has its existing payload and remains admissible with stale STATE. Inner ORCD v4 and the Wi-Fi wire format stay the same. It does not replace ORCD authentication, firmware `RemoteLease`, `RemoteMailbox`, PS4 interlock, STOP or watchdog. ROS remains the only odometry/TF publisher in USB mode; SCAN never creates odometry. STATE freshness and the existing 150 ms collision-monitor pose bound remain enforced. No transport callback may ARM, replay a goal, take over PS4 or recover motion after reconnect.

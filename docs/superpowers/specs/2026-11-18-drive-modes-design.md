# Dashboard drive modes: Manual and Auto — design

Date: 2026-11-18 · Status: approved 2026-11-18 · Owner: user; implementation by Codex
agents under Claude's review. Builds on `2026-11-18-ros-wifi-drive-design.md` (the Wi-Fi drive
stack, P0–P3).

## Intent

> Update 2026-11-19: link protocol **v3** with **CHALLENGE/JOIN** supersedes
> the v2 link-protocol references below. Flash firmware and update the ROS bridge
> together (`firmware/esp32_mecanum_controller/lib/drive_link/protocol.h`,
> `ros2_ws/src/vehicle_robot_link/vehicle_robot_link/drive_link.py`).
> The remaining text is the approved design record.
>
> Update 2026-11-20: CMD flags byte bit 1 = **odometry required**. `drive_bridge`
> sets it while return home is active (`/robot/return_home_state`), so the
> firmware disarms with `odom_fault` on an IMU/odometry fault as it does in Auto,
> without the Auto PS4 lock. Older firmware rejects bit 1 as an invalid command
> (stop + disarm), so flash firmware and the bridge together.

Today one `DrivePanel` on Overview mixes everything: arm/disarm, hold-to-drive (W/A/S/D/Q/E and an
on-screen pad), Stop, click-a-goal for Nav2, set/return home. The PS4 (Bluetooth receiver on the
ESP32, I2C `0x55`) always wins: any PS4 input disarms the remote session (`Ps4Takeover`).

The operator wants two explicit modes:

- **Manual** — the robot is driven by a person, from the dashboard (keys/pad) or the PS4. PS4
  keeps today's priority.
- **Auto** — the robot drives itself to goals clicked on the map (Nav2). While Auto is in force
  the PS4 cannot drive; only its **Cross (✕)** button acts, as an emergency stop.

## Goals

- G1 A Manual | Auto switch on the dashboard drive panel; each mode shows only its own controls.
- G2 Mode is enforced on the robot, not only in the UI: in Auto the ESP32 ignores PS4 sticks,
  buttons and triggers except Cross.
- G3 PS4 Cross in Auto = emergency stop: robot stops, remote session disarms with a new reason
  `ps4_estop`, Nav2 goal is cancelled, PS4 drives again (as in Manual).
- G4 The gateway rejects commands that do not belong to the current mode.
- G5 The dashboard always shows the mode the robot actually enforces.

## Non-goals

- Changing how the PS4 connects (it stays Bluetooth → ESP32).
- Autonomous exploration (frontier search); new Nav2 behaviour; changes to return-home logic.
- Driving from a gamepad connected to the laptop/browser.

## Anti-goals (failure even if it "works")

- Auto locks the PS4 while the link is lost, the lease has expired, or the session is disarmed.
  The lock exists only while a healthy, armed session is actively asking for Auto.
- The robot can be in Auto with no way for the person beside it to stop it (Cross must always
  work while locked).
- The dashboard shows "Auto" while the robot is not locking the PS4, or the reverse.
- Control-loop timing on the ESP32 degrades.

## Decisions (made with the user)

- PS4 stays connected to the ESP32 as today. Auto = click a goal for Nav2 (existing feature).
- In Auto, PS4 is locked out until the operator switches back to Manual on the dashboard.
- PS4 keeps an emergency stop in Auto: **Cross (✕)**. All other PS4 input is ignored in Auto
  (sticks, Circle LiDAR toggle, L2/R2 conveyor, other buttons).
- Mode is carried on the robot link (approach A below).

This deliberately revises the Wi-Fi drive design's anti-goal "a PS4 operator cannot take over
instantly": in Auto, takeover is replaced by Cross = stop. Update that spec's anti-goal line to
point here.

## Approaches considered

| | **A. Auto flag on every CMD (chosen)** | B. Separate `SetMode` packet |
|---|---|---|
| Where mode lives on ESP32 | derived each cycle from the latest fresh CMD | stored state, acked, reported |
| Fallback to Manual on link loss / disarm | automatic: no fresh CMD ⇒ no lock | must be coded and tested separately |
| Desync risk | none beyond the 200 ms lease | lost packet ⇒ robot and laptop disagree; needs ack/retry |
| Cost | CMD format change, protocol version bump | new packet type, state machine, ack |

The user picked **A** (2026-11-18): the "lose the link ⇒ back to Manual" property falls out of the
existing lease instead of being extra code.

## Mode rules

- Default is **Manual** at boot, at gateway start and on every new session.
- **Manual → Auto**: allowed only while linked and armed and not returning home. The dashboard stops
  hold-to-drive; the gateway rejects `teleop_heartbeat` from then on.
- **Auto → Manual**: soft stop + cancel active Nav2 goal; stay armed. Gateway rejects
  `navigate_goal` from then on.
- **Fallback to Manual** (gateway resets its mode to Manual) on: disarm for any reason (Stop,
  Disarm, lease loss, `ps4_estop`, interlock), link lost, session replaced.
- **Stop** stays visible and works in both modes (unchanged: soft stop + disarm + cancel goal).
- **Return home** (manual button and the automatic L1/L2 triggers) is unchanged and runs in either
  mode. Set home / Return home buttons live in the Auto view.
- **Simulation** (`robot_mode: simulation`): no ESP32 or PS4; the mode exists and is enforced in
  the gateway only.

## Design by layer

### Firmware (`firmware/esp32_mecanum_controller`)

- Protocol (`lib/drive_link/protocol.h`): bump header version byte (`bytes[4]`) 1 → 2. CMD payload
  grows from 12 to 16 bytes: `vx, vy, wz` (float32 LE) then byte 12 = flags (bit 0 = `auto`,
  other bits 0) and bytes 13–15 = 0. Fixed here so firmware and robot_link can be built in
  parallel. A peer with the old version is rejected as
  malformed, never silently mis-read.
- `lib/drive_link/session.h`: parse the flag and pass it through the remote mailbox with the twist.
- STATE flags byte (`p[12]`): new bit `16` = **auto lock in force** (the value the controller
  actually used this cycle). Existing bit `4` (`ps4_active`) stays and keeps meaning "PS4 input
  seen", so the dashboard can show "PS4 locked" when it is set while bit 16 is set.
- `src/drivers/orc_hardware.cpp:144` currently folds every button into one `active` bool. Add a
  separate `cross` field to the gamepad sample.
- `lib/teleop/remote_lease.h` / `lib/control_loop/runtime_controller.h`: the auto lock is in force
  when the remote session is armed, motion is enabled and the latest CMD is fresh (within
  `kRemoteLeaseStopMs`) with `auto` set. While locked:
  - PS4 sticks / other buttons do **not** cause `Ps4Takeover` and produce no twist;
  - Cross (press edge, PS4 packet fresh) ⇒ disarm with new reason `Ps4EStop` and stop wheels in
    the same cycle;
  - Circle (LiDAR toggle) and L2/R2 (conveyor) are ignored. If the conveyor is running when Auto
    engages, it is stopped (builder: confirm this matches `conveyor_control.h` interlocks).
  When not locked, behaviour is exactly today's.
- `RemoteReason` gains `Ps4EStop = 10` (append, do not renumber).
- Tests (GoogleTest, `pio test -e native`): lock engages only with fresh armed CMD+auto; lock
  drops when CMD goes stale, on disarm, on session replace; sticks ignored while locked; Cross
  disarms with `Ps4EStop`; Cross without lock behaves as today's takeover; version-1 packets
  rejected; STATE bit 16 mirrors the lock.

### Robot link (`ros2_ws/src/vehicle_robot_link`)

- `session.py`: send protocol version 2 and the flags byte on every CMD (including zero keepalives
  and the arm priming CMDs); read STATE bit 16; add `'ps4_estop'` to `STOP_REASONS` at index 10.
- `drive_bridge.py`: new input for the requested mode — a latched `std_msgs/Bool` on
  `/robot/drive/auto` (transient-local QoS). The bridge clears the flag itself (sends `auto=0`)
  when it disarms or the link drops, and never sets it while disarmed.
- `/robot/drive_state` JSON gains `auto_locked: bool` (from STATE bit 16). Bump its `version` to 2.
- `return_home.py`: treat `ps4_estop` like `ps4_takeover` (end the return, do not re-arm).
- Tests: CMD bytes include the flag; flag cleared on disarm/link loss; STATE bit parsed; new
  reason mapped.

### Gateway (`ros2_ws/src/vehicle_dashboard_gateway`)

- Hold the requested drive mode (`manual` | `auto`); name it `drive_mode` to avoid clashing with the
  existing `robot_mode` (`simulation` | `robot`).
- New dashboard command `set_drive_mode {mode}` with the rules above; publish `/robot/drive/auto`.
- Reject `teleop_heartbeat` in Auto and `navigate_goal` in Manual with a clear error.
- Reset to Manual on the fallback events above (driven by `/robot/drive_state`).
- Include `drive_mode` (requested) in the drive state sent to the dashboard alongside the robot's
  `auto_locked`.
- Tests in `test/` (protocol validation of `set_drive_mode`, mode gating, fallback reset).

### Dashboard (`dashboard/`)

- Replace the single `DrivePanel` layout with a mode switch:

```
┌ Robot drive ─────────── Linked · Armed ──[ STOP ]┐
│  [ Manual | Auto ]                     PS4: ●    │
├──────────────────────────────────────────────────┤
│ Manual:  ↖ ↑ ↗     PS4 driving / ready           │
│          ← · →     Hold W/A/S/D/Q/E or the pad   │
│ Auto:    [ map — click to pick a goal ]          │
│          Confirm · Cancel · Set home · Return    │
│          PS4 locked — press ✕ to stop            │
└──────────────────────────────────────────────────┘
```

- The switch sends `set_drive_mode`; Auto is disabled unless linked + armed + not returning home.
- Displayed mode comes from the gateway's `drive_mode`; on the real robot show a warning if
  `drive_mode = auto` but `auto_locked = false` for more than ~0.5 s ("robot not in Auto").
- `stop_reason = ps4_estop` shows "Stopped by PS4 ✕" and the panel returns to Manual.
- `parseDriveState` accepts version 2 with `auto_locked` and `drive_mode`.
- Existing glass styling; tests beside components (`DrivePanel.test.tsx`, `robotDrive.test.ts`).
- README "Driving the robot" section updated.

## Constraints

- ESP32 control loop is 50 Hz, 20 ms deadline; network on core 0 — the lock check must be O(1)
  in the control task, no new blocking.
- PS4 freshness window 125 ms (`Ps4PacketFreshness`); Cross must be read from a fresh packet.
- Firmware and robot_link must be upgraded together (protocol version 2).
- CI runs dashboard checks and firmware native tests; ROS tests run locally in WSL.

## Left to the builder

- STATE layout beyond the new bit 16 (keep everything else unchanged).
- Dashboard visual details inside the existing design system.
- Whether the gateway debounces the `auto_locked` mismatch warning.

## Verification

- `pio test -e native` and `pio run -e s3_serial`.
- `colcon test` for `vehicle_robot_link` and `vehicle_dashboard_gateway`.
- `npm run lint`, `npm test` (if present), `npm run build` in `dashboard/`.
- On-robot bench (hardware-only, by the user): Auto engaged → PS4 sticks do nothing; ✕ stops and
  disarms; unplug Wi-Fi in Auto → robot stops, PS4 drives again; switch Auto → Manual cancels goal.

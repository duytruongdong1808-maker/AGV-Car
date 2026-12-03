# Wi-Fi Controller and RViz Lab — 2026-12-04

## START HERE

Use the reviewed `origin/fix/wifi_controller` branch for this staged bench
procedure on the ORC K2 Mecanum AGV. Record the board firmware identity before
motion and log the physical result of each test.

The 2026-12-01 robot log has no firmware SHA. Its PS4 failure and RViz lag do
not identify a physical root cause. Record the candidate commit and the firmware
identity reported by `/status` for every run.

Use these conditions before any motor command:

- Set the chassis on a stand with every wheel clear of the floor.
- Keep one person at the physical power disconnect throughout each motion test.
- Keep the PS4 paired and in reach; only one person operates the controls.
- There is no separately accepted hardware E-stop. Dashboard STOP and PS4
  Cross are software paths; keep a second person at the battery cutoff.
- Start with `0.10 m/s` or less. Do not move to the floor until every lifted
  wheel check passes.
- Use the RViz panel, or the shared Dashboard when it owns the lease. Do not
  publish raw `/cmd_vel` or bypass commands.


The candidate contains a firmware fix for held PS4 input after a stale LiDAR
scan. That firmware change must be built and separately deployed before the
physical recovery test can validate it. The onboard proximity guard and STOP
remain in force. The RViz Manual adjustment adds clearance above the firmware
baseline.

## Candidate identity and logs

Update the existing checkout from the reviewed branch using a fast-forward pull:

```bash
cd "/mnt/c/Projects/Personal Projects/AGV Car/mecanum-autonomous-robot"
git fetch origin
git switch fix/wifi_controller
git pull --ff-only origin fix/wifi_controller
```

For a fresh checkout with no local branch yet:

```bash
git fetch origin
git switch --track -c fix/wifi_controller origin/fix/wifi_controller
```

In WSL, from the repository root:

```bash
git branch --show-current
git rev-parse HEAD
git status --short
```

The branch must be `fix/wifi_controller` and the tree must be clean for a
same-SHA comparison. Do not describe an uncommitted build as a release
candidate. Record the full source SHA in the run log.

Create a log directory outside the repository so generated logs do not enter a
source commit:

```bash
export ROBOT_IP="<robot IP from the current serial/status readout>"
export LAB_LOG_DIR="/mnt/c/Projects/Personal Projects/AGV Car/test-artifacts/wifi-controller-lab-<run-id>"
mkdir -p "$LAB_LOG_DIR"
```

Save the branch, commit, `git status --short`, host, date, ROS domain, RViz
profile, firmware identity, operator, and hardware power configuration in
`$LAB_LOG_DIR/run-notes.txt`. Never put the drive-link secret in the logs.

### Read-only firmware identity

While the robot is stationary, read the HTTP status endpoint. This is a GET
request; it does not start LiDAR or command motion.

```bash
curl --fail --silent --show-error "http://${ROBOT_IP}/status" \
  | tee "$LAB_LOG_DIR/firmware-status.json" \
  | jq '{protocol, firmware, firmware_control_revision, source_revision, source_dirty, source_dirty_known, build_environment, source_fingerprint, state, fault, stop_reason, control, hardware, active_control, motor_duty}'
```

Require the expected ORC K2 protocol and firmware control revision, and record
`source_revision`, `source_dirty`, `source_dirty_known`, `build_environment`,
and `source_fingerprint`. The fingerprint identifies selected source inputs;
it is not a byte-for-byte binary digest. If the board identity differs from the
reviewed candidate, stop before motion.

The bridge's `/robot/drive_state` is a separate readout. It should include
`linked`, `armed`, `motion_enabled`, `auto_locked`, `lease_age_ms`,
`stop_reason`, `rtt_ms_p95`, `loss`, `state_age_s`, `boot_id`, `control_source`,
`ps4_receiver_ready`, `ps4_connected`, and `ps4_active`. The operator panel also
shows the selected source, actual source, source-switch reason, receiver
availability, connection, activity, firmware stop reason, and the latest
hardware telemetry. The hardware telemetry includes `ps4_packet_bytes` and
`ps4_status_byte` when the firmware publishes them.

`/status.active_control.source` reports the local PS4 activity view; it is not
the selected motion authority. Use `/robot/drive_state.control_source` and the
operator panel's **Selected / Actual** fields as the source-of-authority check.

### Build and test the host candidate

In WSL Ubuntu 24.04 with ROS 2 Jazzy:

```bash
cd "/mnt/c/Projects/Personal Projects/AGV Car/mecanum-autonomous-robot/ros2_ws"
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
colcon test --event-handlers console_direct+
colcon test-result --verbose
```

On Windows PowerShell, build the firmware candidate and run its host tests
without uploading it:

```powershell
Set-Location 'C:\Projects\Personal Projects\AGV Car\mecanum-autonomous-robot\firmware\esp32_mecanum_controller'
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" test -e native
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run -e s3_serial
```

`s3_serial` is the ORC K2 serial firmware environment. A build or native test
does not prove which image is on the robot.

If the candidate firmware is not already installed, stop at the separate
flashing gate. The following commands document a separately authorized lab
stage; they were not run in this chat. They use the current `yolo_uno` board
profile (ESP32-S3, 8 MB flash, `default_8MB.csv`) and esptool 4.9.0 syntax.
Run them only after verifying the physical board, observed port, and actual
flash capacity.

On Windows PowerShell, list ports and choose the observed board port; do not
assume a COM number:

```powershell
Set-Location 'C:\Projects\Personal Projects\AGV Car\mecanum-autonomous-robot\firmware\esp32_mecanum_controller'
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" device list
```

Close the serial monitor and any other named reader. Set the verified port,
then read the chip flash identity. Continue only if it identifies the intended
ESP32-S3 ORC K2 and reports 8 MB, matching the board/partition profile:

```powershell
$Port = '<observed COM port>'
$Python = Join-Path $env:USERPROFILE '.platformio\penv\Scripts\python.exe'
$Esptool = Join-Path $env:USERPROFILE '.platformio\packages\tool-esptoolpy\esptool.py'
& $Python $Esptool version
& $Python $Esptool --chip esp32s3 --port $Port --baud 115200 flash_id
```

Before writing anything, read the full 8 MB image to a private backup location
outside the repository and logs. This image may contain Wi-Fi credentials or
other private NVS data. Restrict access, retain its SHA-256, and do not attach
or upload it. An incomplete/undersized dump is not a rollback backup.

```powershell
$BackupDir = Join-Path $env:LOCALAPPDATA 'AGV-K2-Backups'
New-Item -ItemType Directory -Force -Path $BackupDir | Out-Null
$Backup = Join-Path $BackupDir ('orc-k2-full-' + (Get-Date -Format 'yyyyMMdd-HHmmss') + '.bin')
& $Python $Esptool --chip esp32s3 --port $Port --baud 115200 read_flash --flash_size detect 0x0 ALL $Backup
if ((Get-Item -LiteralPath $Backup).Length -ne 8388608) { throw 'Full 8 MB flash readback size mismatch; stop.' }
Get-FileHash -LiteralPath $Backup -Algorithm SHA256
```

Only after decoding the saved partition table, confirming it matches the
configured 8 MB layout, identifying the active app/OTA slot and size, and
confirming board identity, observed port, exact backup size/hash, rollback
availability, reviewed source SHA, and generated firmware identity, close the
serial monitor and run the checklist's configured PlatformIO upload command.
The PlatformIO environment must confirm the image fits its configured slot:

```powershell
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run -e s3_serial -t upload --upload-port $Port
```

Re-read the board identity and GET /status after upload. Compare
`source_revision`, `source_dirty`, `source_dirty_known`,
`build_environment`, and `source_fingerprint` with the reviewed
candidate before any motion. Never guess flash offsets or use the app-only
firmware binary as a full backup.

Rollback command (only after a separate decision to restore the verified full
backup to the same identified board and port):

```powershell
& $Python $Esptool --chip esp32s3 --port $Port --baud 115200 write_flash --flash_size 8MB --verify 0x0 $Backup
```

## Offline RViz check

This preview checks the operator panel and controls without connecting to the
robot. It is isolated on ROS domain 42 and is not evidence of live LiDAR, Wi-Fi,
PS4, motors, or physical safety.

```bash
cd "/mnt/c/Projects/Personal Projects/AGV Car/mecanum-autonomous-robot"
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
unset ROS_DOMAIN_ID
ros2 launch vehicle_bringup rviz_operator_preview.launch.py
```

Use `robot_mapping.launch.py` for the physical robot. The offline preview and
`runtime_control_center.launch.py` are not live-robot launch paths.

## Live robot launch

First close any earlier launch, standalone radar process, or other host that is
connected to the robot's LiDAR TCP port. The firmware accepts one scan client
at a time. Keep the dashboard and RViz on the same WSL ROS domain.

With the candidate built and sourced, launch the real robot path:

```bash
cd "/mnt/c/Projects/Personal Projects/AGV Car/mecanum-autonomous-robot"
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export ROBOT_IP="<robot IP from the current serial/status readout>"
ros2 launch vehicle_bringup robot_mapping.launch.py \
  robot_host:="${ROBOT_IP}" \
  drive:=true nav2:=false slam:=true rviz:=true gateway:=true \
  explore:=false \
  static_directory:="/mnt/c/Projects/Personal Projects/AGV Car/mecanum-autonomous-robot/dashboard/dist"
```

Choose `ROBOT_IP` from the serial readout or a fresh read-only status check;
do not reuse an address from another run. The launch defaults `robot_host` to
`orc-k2.local`, `robot_port` to 8770, `slam` to true, `rviz` and `gateway` to
true, and `drive` and `nav2` to false. The command above enables the drive and
keeps exploration off.

Manual-first startup intentionally uses `nav2:=false`. Open RViz, claim the
operator lease while disarmed, and start LiDAR before waiting for `/scan`,
`/map`, and TF. Each WSL terminal has a separate environment; repeat the ROS
`source` commands and export the current `ROBOT_IP` and `LAB_LOG_DIR` in every
terminal.

Build the Dashboard first if you want its web interface served from
`static_directory`:

```bash
cd "/mnt/c/Projects/Personal Projects/AGV Car/mecanum-autonomous-robot/dashboard"
npm ci
npm run build
```

Do not pass `telemetry_url` in this launch: the default `drive:=true` path uses
the authenticated drive bridge as the single `/odom` publisher. If you choose
an explicit telemetry URL in a later run, re-check the launch conditions and
confirm exactly one `/odom` publisher.

The launch uses the installed `robot_params_real.yaml` profile when
`lidar_xyz` and `lidar_rpy` are omitted. Its current values are approximately
`0.200 0 0.1005` m and `0 0 0.06` rad. The profile records measured x/y and
estimated z/yaw; do not call the complete mount verified from those defaults.
If the mount has been measured, supply both triplets relative to
`base_footprint`:

```bash
lidar_xyz:="<x> <y> <z>" lidar_rpy:="<roll> <pitch> <yaw>"
```

Use the same verified measurements for the scan TF and the footprint model.
Do not guess a correction from RViz appearance. The launch validates that both
triplets have three finite numbers.

The drive bridge reads the first line of
`~/.config/orc_k2/drive_link_secret` in WSL. It must match the secret compiled
into the reviewed firmware; keep the file private and never print its content.
If `/robot/drive_state` remains unlinked, stop and investigate the secret,
firmware identity, IP, and UDP 8771 path without exposing credentials.

The lab uses the actual provisioned drive-link secret, not a placeholder. A
presence/permission check can be done without reading its value:

```bash
test -s ~/.config/orc_k2/drive_link_secret
stat -c '%a %n' ~/.config/orc_k2/drive_link_secret
```

## Startup checks — no motion

Open the printed gateway URL if the Dashboard was built. Start with the robot
disarmed and wheels still lifted. Claim the operator lease, start LiDAR, then
wait for fresh scan/map/TF before arming or commanding motion.

In another sourced WSL terminal, verify the drive state and rates:

```bash
ros2 topic echo /robot/drive_state --once
ros2 topic echo /robot/hardware_status --once
ros2 topic hz /scan
ros2 topic hz /odom
ros2 topic hz /map
ros2 topic hz /tf
ros2 run tf2_ros tf2_echo map base_footprint
ros2 run tf2_ros tf2_echo base_footprint lidar_link
```

Expected configuration: LiDAR target is 5 Hz (accepted 5–6 Hz), drive
STATE/odometry is about 20 Hz, SLAM map update interval is 1 s, local costmap
updates at 5 Hz and publishes at 2 Hz, and global costmap updates/publishes at
1 Hz. RViz rendering is capped at 24 FPS in both Mapping and Navigation
profiles. Record observed rates separately; an RViz frame cap does not change
ROS topic, TF, watchdog, lease-renewal, or LiDAR rates.

Require:

- `/robot/drive_state` is fresh and `linked: true`; `armed` is false at startup.
- The operator panel reports the same **Selected** and **Actual** source after
  each source switch. A requested change is not a confirmed change.
- `state_age_s` is fresh, `stop_reason` is readable, and `rtt_ms_p95` / `loss`
  are recorded. `ps4_receiver_ready`, `ps4_connected`, and `ps4_active` are not
  `Unavailable` when testing the PS4 path.
- `/scan` has fresh messages and the TF chain is
  `map -> odom -> base_footprint -> lidar_link`.
- Only one radar/scan client owns TCP 8770. If `/status` works but scans do
  not, check the ROS radar and existing TCP owner before changing power or
  wiring.
- A stale or missing scan, stale drive state, or missing required TF keeps the
  ROS motion path stopped. Do not proceed past an unresolved readiness failure.

Before the first LiDAR start, identify what is connected to M4, verify its
rating, and guard it. Current firmware drives the M4 auxiliary output full on
while LiDAR is active (GPIO14/A7 IN1 high, GPIO13/A6 IN2 low); both outputs are
low when LiDAR is stopped. If the M4 load is unknown or cannot be guarded,
mark LiDAR testing `BLOCKED` and do not start it.

Start LiDAR from **LiDAR start** in the RViz panel (or the Dashboard when it
owns the lease). Verify `lidar_status` reports running and `/scan` starts. The
panel's LiDAR Stop is blocked while drive motion or PS4 activity is present;
disarm and neutralize before using that button. For the PS4 stale-scan test,
use the supported Circle release/press toggle in Manual instead. Dashboard
“Running” text alone is not proof of a motor state; use read-only `/status`
telemetry and the fresh ROS scan.

## Exclusive source and STOP checks

The gateway grants one operator lease. A read-only RViz or Dashboard client
cannot move the robot. Source switching uses stop/disarm, a confirmed firmware
source change, and fresh input before motion resumes.

With wheels lifted and the physical cutoff attended:

1. Claim the RViz operator lease. Confirm the panel says the lease is active.
2. Select RViz and wait for `Selected: RViz · Actual: RViz · confirmed`.
3. Select PS4. Confirm the panel shows stop/disarm during handoff and then
   `Selected: PS4 · Actual: PS4 · confirmed`. Do not move the stick while the
   handoff is pending.
4. With PS4 selected, press RViz movement controls; no RViz motion may be
   accepted. Switch back only after releasing PS4 controls and confirming the
   source transition.
5. With RViz selected, move a PS4 stick briefly; the ESP32 must keep RViz as
   actual owner and must not accept PS4 stick output.
6. Press **STOP (Space)** while holding a key or button. Confirm zero output,
   disarm, and the reported firmware stop reason. Release the input, confirm
   neutral, then explicitly arm before a new motion trial.
7. Exercise keyboard focus loss: hold W, move focus out of the panel/window,
   and confirm the command clears. Click the RViz panel before using W/A/S/D/Q/E.
8. Exercise the Wi-Fi link watchdog only with wheels lifted and the cutoff
   attended. Record the last command, the first zero-duty status, disarm time,
   and whether reconnect stays disarmed. Re-arm explicitly; do not expect a
   held command to resume automatically.

For the PS4 Cross (✕) stop, select PS4 and use the release-then-press sequence
shown by the panel/firmware status. Confirm `ps4_estop`, zero output and
disarm. The Cross event is not a physical E-stop. When PS4 is not the selected
source, do not expect it to take ownership.

## P0 PS4 and scan-recovery test

The current firmware requires a fresh LiDAR scan before PS4 motion. The older
2026-11-19 checklist says PS4 can recover while scans are stale; that behavior
is superseded by `runtime_controller.h`'s `scan_fresh` gate. For this candidate,
stale or absent scans must stop PS4 motion too.

1. With PS4 selected, fresh `/scan`, and wheels lifted, verify forward, reverse,
   left/right strafe, both yaw directions, diagonals, release, and STOP.
2. Hold a low-speed translation stick, then use the PS4 Circle release/press
   toggle to stop LiDAR. Keep the chassis on its stand and the cutoff attended.
   Confirm the wheels stop when scan freshness expires.
3. Use Circle (release, press) again to restart LiDAR while keeping the stick
   held. Motion must stay stopped when fresh scans return. Release all controls
   to neutral, wait for a fresh neutral packet, then apply a new direction.
   Record scan and packet times, selected/actual source, LiDAR owner, and the
   firmware stop reason.
4. If Circle does not stop/start LiDAR or the state is unclear, stop and mark
   the test BLOCKED; do not substitute a raw command or bypass. Cross remains
   higher priority than movement.

This checks the software recovery gate. It does not identify the cause of the
2026-12-01 physical PS4 failure because that run did not record a firmware SHA.
If the board does not report the reviewed firmware identity, mark this test
`BLOCKED: wrong or unknown firmware image`.

## P1 RViz Manual supplemental clearance

The ESP32 directional proximity guard remains the baseline for both PS4 and
remote motion. Its minimum translation stop distance is 0.40 m and increases
with speed. The RViz setting is a requested minimum floor from the configured
footprint edge, limited to 0.40–0.60 m. The gateway uses the active robot
footprint profile with the existing 0.02 m padding, a scan transformed into
`base_footprint` at its acquisition stamp, and the commanded direction. Pure
yaw uses the configured swept footprint plus only the selected supplemental
delta above 0.40 m.

The 0.40 m default adds no host-side obstacle gate. A value above 0.40 m adds
clearance only for **RViz Manual**; it does not alter PS4-local output or Auto
Navigation. The firmware guard stays active at every setting. The value is
memory-only and returns to 0.40 m after restart, STOP, disarm, Auto entry,
source/owner loss, fault, or stale/invalid scan or TF.

With the lease held, the robot armed, Manual selected, actual source RViz, fresh
LiDAR, and `base_footprint <- lidar_link` available:

1. Confirm the panel reports baseline `0.40 m`, supplemental inactive, and
   fresh scan/TF.
2. Set `0.60 m` in **RViz Manual minimum clearance**. Confirm the operator
   state reports `supplemental_active: true` and the selected value.
3. On the stand, use a padded obstacle at a measured distance from the
   configured footprint. Move toward it at low speed and confirm the gateway
   holds the command inside the selected clearance; move away and confirm the
   directional guard permits escape. Check forward/reverse, both strafes,
   both yaw directions, and a diagonal.
4. Press STOP. Confirm the value returns to 0.40 m, `supplemental_active`
   becomes false, output is zero, and a fresh command is required after
   explicit re-arm.
5. Re-arm and set 0.60 m again. Switch to Auto, switch source to PS4, lose the
   operator lease, and separately make scan/TF stale. Each event must clear
   the supplemental value and stop any cached RViz command. After scan/TF
   returns, confirm no old target is replayed.
6. Try an out-of-range value only through the validated operator interface in
   a software test, not by sending ad-hoc messages to the robot.

If the panel says clearance is unavailable, do not bypass the gate. Check the
profile footprint, fresh `/scan`, scan stamp, and timestamped TF, then record
the exact reason.

## P1 ten-minute RViz performance comparison

The Mapping and Navigation RViz profiles now cap rendering at 24 FPS instead
of 30. This reduces the configured redraw budget by 20%; it does not prove that
RViz will be faster on a particular WSLg/GPU setup. The profiles keep map,
scan, TF, operator status, costmaps, and Navigation tools available. No ROS
producer rate, TF authority, watchdog, lease timer, Collision Monitor, or
keyboard STOP period is changed.

Measure a baseline and the candidate on the same workstation, ROS domain,
world/map, robot pose, launch arguments, RViz profile, and Wi-Fi. Record each
SHA and profile separately. Run the following for ten minutes with the robot
stationary or safely on its stand:

```bash
export RVIZ_PID="$(pgrep -n rviz2)"
test -n "$RVIZ_PID"
top -b -d 1 -n 600 -p "$RVIZ_PID" > "$LAB_LOG_DIR/rviz-top.log"
```

In separate terminals, capture the producer rates for the same ten minutes:

```bash
timeout 600 ros2 topic hz /scan 2>&1 | tee "$LAB_LOG_DIR/hz-scan.log"
timeout 600 ros2 topic hz /map 2>&1 | tee "$LAB_LOG_DIR/hz-map.log"
timeout 600 ros2 topic hz /tf 2>&1 | tee "$LAB_LOG_DIR/hz-tf.log"
timeout 600 ros2 topic hz /local_costmap/costmap 2>&1 | tee "$LAB_LOG_DIR/hz-local-costmap.log"
timeout 600 ros2 topic hz /global_costmap/costmap 2>&1 | tee "$LAB_LOG_DIR/hz-global-costmap.log"
```

When a costmap topic is not active in the selected mode, record it as
`unavailable` rather than substituting another topic. Record the configured
24 FPS cap and observed RViz frame rate separately; if the display does not
expose a reliable live rate, write `unavailable`. Record `free -h` and GPU
telemetry from `nvidia-smi` if installed; otherwise record GPU telemetry as
unavailable.

For STOP latency, run a read-only ESP32 status sampler in one terminal and use
the RViz STOP button in another. The sampler prints host monotonic time and the
firmware's last command, stop reason, control state, and wheel duties:

```bash
python3 - <<'PY' | tee "$LAB_LOG_DIR/esp32-status-sample.jsonl"
import json
import os
import time
import urllib.request

url = f"http://{os.environ['ROBOT_IP']}/status"
while True:
    stamp_ns = time.monotonic_ns()
    try:
        with urllib.request.urlopen(url, timeout=0.5) as response:
            status = json.load(response)
        fields = {key: status.get(key) for key in (
            'source_revision', 'state', 'fault', 'stop_reason', 'control',
            'active_control', 'command', 'motor_duty',
        )}
        print(json.dumps({'monotonic_ns': stamp_ns, **fields}), flush=True)
    except Exception as error:
        print(json.dumps({'monotonic_ns': stamp_ns, 'read_error': type(error).__name__}),
              flush=True)
    time.sleep(0.1)
PY
```

Measure from the release/STOP event to the first status sample with all four
`motor_duty` values at zero. The 100 ms sampler limits timing precision; use a
video/time marker if you need finer resolution. The bench target is last
command to zero at or below 250 ms, the firmware watchdog stop is configured
at 200 ms, and disarm is configured at 1 s. Record command timing and actual
wheel stop/stop distance separately; commanded zero is not proof that a wheel
stopped physically.

`PASS` requires no visible freeze, no producer cadence regression against the
matched baseline, no worse measured STOP latency, and no lost operator status.
If rendering looks less fluid at 24 FPS or response worsens, report the data
and do not claim a performance improvement.

The Manual-first run uses the Mapping profile and has no Nav2 costmap topics.
For a separate Navigation profile/costmap comparison, stop that launch
completely and make this separate run:

```bash
export ROBOT_IP="<current robot IP>"
ros2 launch vehicle_bringup robot_mapping.launch.py \
  robot_host:="$ROBOT_IP" \
  drive:=true nav2:=true slam:=true rviz:=true gateway:=true \
  explore:=false readiness_timeout:=120 \
  static_directory:="/mnt/c/Projects/Personal Projects/AGV Car/mecanum-autonomous-robot/dashboard/dist"
```

RViz is launched while the Navigation readiness gate waits. Claim the lease
and start LiDAR from that visible panel while the robot is disarmed and before
the 120 s gate expires. Keep Manual selected and send no goal. Only after the
gate is ready capture the local and global costmap rates. If readiness does
not complete, record costmaps as unavailable and do not interpret the run as
a performance result.

## Motion log and acceptance table

Record every attempt; do not convert a software/source result into a physical
pass.

| Gate | Record | PASS condition |
| --- | --- | --- |
| Identity | Host SHA, firmware revision/fingerprint/dirty status, build environment | Reviewed host candidate and expected firmware image match |
| Link | IP, `linked`, state age, RTT p95, loss, `control_source` | Fresh link and matching selected/actual source |
| LiDAR | TCP owner, start/stop status, scan rate and age, frame and TF | One owner, fresh `/scan`, valid `base_footprint <- lidar_link` |
| PS4 | Receiver ready, connected, packet bytes/status byte, axes and stop reason | All requested directions behave as tested; stale scan holds; fresh neutral is required after recovery |
| RViz | Keyboard focus, each axis, release, source switch, STOP, Cross | No command from a read-only or non-selected source; STOP clears and disarms |
| Manual clearance | Selected floor, obstacle gap/direction, scan/TF age, reset reason | 0.40 m default preserved; 0.60 m supplement holds toward obstacles and clears on every reset/fault |
| Response | 10-minute CPU/RAM/GPU/rates, last-command-to-zero, physical stop observation | No freeze or cadence regression; latency and physical cutoff checks recorded |
| Floor | Low-speed run, surface/load, stop distance, operator/cutoff | Start only after all lifted-wheel gates pass |

### Symptom interpretation

| Symptom | Check next |
| --- | --- |
| `linked: false` or state age grows | Read firmware identity, bridge secret-file presence/permissions without printing its value, IP, and UDP 8771 reachability |
| Selected and actual source differ | Read the switch status/reason; wait for zero/disarm confirmation and neutral input before retrying |
| PS4 receiver unavailable/disconnected | Record receiver readiness, packet byte count, raw status byte, and board identity; pairing or I²C diagnosis needs separate evidence |
| PS4 Manual stopped with stale `/scan` | This is the current `scan_fresh` policy; restore LiDAR, release to neutral, then send a new command |
| `/status` works but `/scan` is absent | Check the single TCP 8770 owner, radar process, scan node, scan timestamp, and TF before power cycling |
| Manual clearance unavailable | Check owner lease, armed RViz Manual source, robot profile geometry, scan acquisition age, and exact-time TF |
| Motion stops inside the selected gap | Record `manual_clearance.reason`, selected value, command direction, and scan timestamp; do not lower the baseline |
| RViz lag remains | Compare matching 30 FPS baseline and 24 FPS candidate CPU/RAM/GPU, actual render rate, topic rates, and STOP timing |

## Remaining evidence and backlog

These gates require their own owner and evidence:

| Owner | Evidence still needed | Next step and pass condition |
| --- | --- | --- |
| Lab operator | Physical PS4 receiver/pairing, axes, stale-scan recovery, RViz keyboard focus, Wi-Fi loss and STOP latency | Run the startup, source handoff, STOP, and PS4 recovery checks on the candidate firmware and record each result |
| Lab operator / Duy | Measured LiDAR mount, physical footprint, stop distance, physical cutoff/E-stop, and odometry acceptance | Measure asymmetric landmarks and the robot envelope; accept the mount/geometry before floor motion |
| Release owner | GitHub CI and full simulation acceptance | Check workflow results against the exact candidate SHA and retain logs |
| Phase 1 owner | Gazebo Corner/Frontier and Auto Mapping/Navigation/Return Home | The current candidate snapshot has two Corner goal checks passing; Frontier remains a known failure with no distinct safe goal. Keep Auto promotion blocked pending the recorded same-SHA run and separate acceptance |

Do not claim hardware or floor acceptance from pytest, PlatformIO native tests,
builds, a dashboard, an offline preview, a firmware status response, or a
successful ROS topic replay. Attach the actual logs and physical observations
to the reviewed candidate SHA.

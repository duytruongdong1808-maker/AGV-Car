# Wi-Fi drive — robot test checklist (2026-11-19)

First on-robot run of P0–P3 (`docs/superpowers/plans/2026-11-18-ros-wifi-drive.md`).
Stop at the first failed step, write down what happened, and do not continue to
the floor until every lifted-wheel step passes.

## Safety rules for the whole session

- One person stands at the robot's power switch whenever the wheels can turn.
- Wheels lifted (chassis on a stand) for sections 3–5. Floor only from section 6,
  in a clear area, at the bench speed envelope (0.10 m/s, 0.30 rad/s).
- The PS4 is paired and in hand: any stick/button/trigger must take over.
- A physical E-stop is not part of this session's scope yet; P4 (onboard retrace)
  stays disabled until one exists.

## 1. Prepare (laptop)

- [ ] Choose a drive-link secret (≥ 32 ASCII characters, random). Put it in
      `firmware/esp32_mecanum_controller/include/wifi_secrets.h` as
      `#define ORC_DRIVE_LINK_SECRET "<secret>"` next to the Wi-Fi SSID.
- [ ] In WSL: `mkdir -p ~/.config/orc_k2`, write the same secret as the first line
      of `~/.config/orc_k2/drive_link_secret`, `chmod 600` it.
- [ ] `cd firmware/esp32_mecanum_controller && pio test -e native && pio run -e s3_serial`.
- [ ] `cd dashboard && npm ci && npm run build`.
- [ ] In WSL: `cd ros2_ws && colcon build --symlink-install && source install/setup.bash`.
- [ ] Measure the LiDAR mount (x, y, z from `base_footprint`, yaw) or use the Fusion
      estimate `0.190 0 0.0655` / `0 0 0` and note it as an estimate.

## 2. Flash and link up (no motion)

- [ ] Close any serial monitor and the standalone radar; flash `s3_serial` over USB.
- [ ] Serial log shows the Wi-Fi IP and no "Drive link disabled" line.
- [ ] Unplug USB, power the robot from its battery only; dashboard battery > 0 V later.
- [ ] Launch (robot IP from the serial log):

      ros2 launch vehicle_bringup robot_mapping.launch.py \
        robot_host:=<IP> lidar_xyz:="<x y z>" lidar_rpy:="<r p y>" \
        static_directory:=/mnt/d/mecanum-autonomous-robot/dashboard/dist \
        drive:=true nav2:=true rviz:=false

- [ ] Open the printed `http://127.0.0.1:8765/#token=…` URL (one tab only).
- [ ] Overview: hardware health shows IMU, motor driver, battery before LiDAR starts.
- [ ] Drive panel shows "Linked · Disarmed"; `ros2 topic hz /odom` ≈ 20 Hz;
      `/robot/drive_state` `loss` near 0 and `rtt_ms_p95` noted: ______ ms.

## 3. LiDAR and map (wheels lifted)

- [ ] Start LiDAR on Overview → "Running · started from dashboard", map appears.
- [ ] Save map → four files in `~/maps` (`.pgm`, `.yaml`, `.posegraph`, `.data`).
- [ ] Close the dashboard tab for 10 s with the robot **disarmed** → LiDAR motor
      stops within ~5 s; reopen the URL.

## 4. Arm and drive (wheels lifted, someone at the power switch)

- [ ] Arm → "Linked · Armed". If arming is refused with `ps4_takeover` while nobody
      touches the PS4, note the trigger values (analog trigger resting above zero).
- [ ] Hold W: wheels spin forward; S back; A/D strafe; Q/E rotate. Note any wrong
      sign per wheel: ______
- [ ] Release → wheels stop immediately.
- [ ] Measure last-command-to-stop when releasing (target ≤ 250 ms): ______
- [ ] Hold W and touch a PS4 stick → remote disarms at once, PS4 drives.
- [ ] Stop button while holding W → stop + "Linked · Disarmed".

## 5. Failure cases (wheels lifted, armed, holding W)

- [ ] Turn the laptop Wi-Fi off → wheels stop within ~200 ms; after 1 s the robot
      disarms; Wi-Fi back on → stays disarmed until Arm.
- [ ] Suspend WSL (`wsl --shutdown` from PowerShell) → wheels stop; robot disarms.
- [ ] Reboot the robot while armed → comes back disarmed.
- [ ] Close the dashboard while armed and **not** holding a key: after 5 s the
      return-home supervisor triggers (on lifted wheels the robot "drives" in
      place) — confirm, then Stop from a reopened dashboard or the PS4.

## 6. Floor (clear area, supervised)

- [ ] Teleop around the room at 0.10 m/s while mapping; map grows; Save map.
- [ ] Click a goal 1–2 m away, confirm → Nav2 drives there; Cancel works mid-way.
- [ ] Place an obstacle on the path → Collision Monitor / Nav2 stops or detours.
- [ ] Set home, drive away, Return home → robot drives back at half speed.
- [ ] Close the dashboard while armed → after 5 s robot returns home.
- [ ] PS4 stick during a return → return ends, PS4 drives, no automatic resume.

## Record

Firmware commit: ______  ROS/dashboard commit: ______  Robot IP: ______
Issues found:

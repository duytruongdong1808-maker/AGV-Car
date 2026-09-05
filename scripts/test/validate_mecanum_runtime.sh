#!/usr/bin/env bash
set -euo pipefail
pass() { printf '[PASS] %s\n' "$1"; }
fail() { printf '[FAIL] %s\n' "$1" >&2; exit 1; }

wait_for_controller() {
  local controller="$1"
  local timeout_seconds="${CONTROLLER_TIMEOUT:-60}"
  local deadline=$((SECONDS + timeout_seconds))
  while (( SECONDS < deadline )); do
    if ros2 control list_controllers 2>/dev/null \
      | awk -v controller="$controller" '$1 == controller && $NF == "active" { found = 1 } END { exit !found }'; then
      return 0
    fi
    sleep 1
  done
  fail "${controller} inactive after ${timeout_seconds}s"
}

wait_for_controller 'joint_state_broadcaster'
pass 'joint_state_broadcaster active'
wait_for_controller 'mecanum_drive_controller'
pass 'mecanum_drive_controller active'
for topic in /scan /odom /joint_states /tf; do ros2 topic list | grep -qx "$topic" || fail "$topic missing"; pass "$topic exists"; done
test "$(ros2 topic type /scan)" = sensor_msgs/msg/LaserScan || fail '/scan type'
test "$(ros2 topic type /odom)" = nav_msgs/msg/Odometry || fail '/odom type'
timeout 5 ros2 topic echo /scan --once >/dev/null || fail '/scan has no data'
timeout 5 ros2 topic echo /odom --once >/dev/null || fail '/odom has no data'
pass 'scan and odometry receiving data'

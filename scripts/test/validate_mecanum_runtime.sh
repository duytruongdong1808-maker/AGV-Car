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
# A controller reporting "active" is not the same instant as its topics being
# advertised and discovered. The one-shot check that used to live here passed
# on a fast workstation and failed CI at "/odom missing" immediately after
# mecanum_drive_controller went active, so the topics get the same bounded wait
# the controllers already had.
#
# The list is captured into a variable rather than piped into `grep -q`: grep
# exits on the first match and SIGPIPEs `ros2 topic list` mid-write, which
# printed two BrokenPipeError tracebacks into the CI log for every successful
# check. Noise that looks exactly like a real fault.
wait_for_topic() {
  local topic="$1"
  local timeout_seconds="${TOPIC_TIMEOUT:-30}"
  local deadline=$((SECONDS + timeout_seconds))
  local topics
  while (( SECONDS < deadline )); do
    topics="$(ros2 topic list 2>/dev/null)"
    if grep -qx -- "$topic" <<<"$topics"; then
      return 0
    fi
    sleep 1
  done
  fail "$topic missing after ${timeout_seconds}s"
}

for topic in /scan /odom /joint_states /tf; do
  wait_for_topic "$topic"
  pass "$topic exists"
done
test "$(ros2 topic type /scan)" = sensor_msgs/msg/LaserScan || fail '/scan type'
test "$(ros2 topic type /odom)" = nav_msgs/msg/Odometry || fail '/odom type'
# GPU lidar startup under server-only software GL can take longer than the
# controller discovery path. A bounded 20 s wait is still fail-fast, while
# avoiding a false failure from an advertised-but-not-yet-rendered first scan.
timeout 20 ros2 topic echo /scan --once >/dev/null || fail '/scan has no data'
timeout 20 ros2 topic echo /odom --once >/dev/null || fail '/odom has no data'
pass 'scan and odometry receiving data'

#!/usr/bin/env bash
set -euo pipefail
pass() { printf '[PASS] %s\n' "$1"; }
fail() { printf '[FAIL] %s\n' "$1" >&2; exit 1; }
ros2 control list_controllers | grep -q 'joint_state_broadcaster.*active' || fail 'joint_state_broadcaster inactive'
pass 'joint_state_broadcaster active'
ros2 control list_controllers | grep -q 'mecanum_drive_controller.*active' || fail 'mecanum_drive_controller inactive'
pass 'mecanum_drive_controller active'
for topic in /scan /odom /joint_states /tf; do ros2 topic list | grep -qx "$topic" || fail "$topic missing"; pass "$topic exists"; done
test "$(ros2 topic type /scan)" = sensor_msgs/msg/LaserScan || fail '/scan type'
test "$(ros2 topic type /odom)" = nav_msgs/msg/Odometry || fail '/odom type'
timeout 5 ros2 topic echo /scan --once >/dev/null || fail '/scan has no data'
timeout 5 ros2 topic echo /odom --once >/dev/null || fail '/odom has no data'
pass 'scan and odometry receiving data'

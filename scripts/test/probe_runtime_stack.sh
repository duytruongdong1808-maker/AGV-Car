#!/usr/bin/env bash
# Copyright 2026 Truong Dong Duy
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.

# Bounded, isolated evidence collection for the Gazebo drivetrain stack.
set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"
WORKSPACE="${REPO_ROOT}/ros2_ws"
LOG_DIR="${REPO_ROOT}/logs/ci"
mkdir -p "${LOG_DIR}"
RUN_ID="runtime-probe-$(date -u +%Y%m%dT%H%M%SZ)-$$"
REPORT="${LOG_DIR}/${RUN_ID}.log"
LAUNCH_LOG="${LOG_DIR}/${RUN_ID}-launch.log"
launch_pid=""
launch_pgid=""

set +u
source /opt/ros/jazzy/setup.bash
source "${WORKSPACE}/install/setup.bash"
set -u
export QT_QPA_PLATFORM=offscreen
export LIBGL_ALWAYS_SOFTWARE=1
export MESA_GL_VERSION_OVERRIDE=3.3
export RCUTILS_LOGGING_BUFFERED_STREAM=1

cleanup() {
  set +e
  if [[ -n "${launch_pgid}" ]] && kill -0 -- "-${launch_pgid}" 2>/dev/null; then
    kill -INT -- "-${launch_pgid}" 2>/dev/null
    for _ in $(seq 1 10); do
      kill -0 -- "-${launch_pgid}" 2>/dev/null || break
      sleep 1
    done
    kill -TERM -- "-${launch_pgid}" 2>/dev/null
  fi
  wait "${launch_pid}" 2>/dev/null
}
trap cleanup EXIT INT TERM

report() { printf '%s\n' "$*" | tee -a "${REPORT}"; }
run() {
  report "\n$ $*"
  set +e
  "$@" >>"${REPORT}" 2>&1
  status=$?
  set -e
  report "exit=${status}"
  return 0
}

report "run_id=${RUN_ID}"
report "repo=${REPO_ROOT}"
report "ros2=$(command -v ros2)"
report "prefix_description=$(ros2 pkg prefix vehicle_description)"
report "prefix_simulation=$(ros2 pkg prefix vehicle_simulation)"
report "domain=${ROS_DOMAIN_ID:-0}"
setsid ros2 launch vehicle_bringup drivetrain.launch.py headless:=true rviz:=false \
  >"${LAUNCH_LOG}" 2>&1 &
launch_pid=$!
launch_pgid="$(ps -o pgid= -p "${launch_pid}" | tr -d ' ')"
report "launch_pid=${launch_pid} launch_pgid=${launch_pgid}"

for _ in $(seq 1 45); do
  if ros2 control list_controllers 2>/dev/null | awk '$1 == "mecanum_drive_controller" && $NF == "active" { found=1 } END { exit !found }'; then
    break
  fi
  sleep 1
done
run ros2 control list_controllers
run ros2 topic list
run ros2 topic info /clock -v
run ros2 topic info /scan -v
run ros2 topic info /odom -v
run timeout 8 ros2 topic echo /clock --once
run timeout 8 ros2 topic echo /scan --once
run timeout 8 ros2 topic echo /odom --once
run timeout 8 ros2 topic echo /joint_states --once
run timeout 8 ros2 run tf2_ros tf2_echo odom base_footprint
run gz topic -l
SCAN_GZ_TOPIC="$(gz topic -l 2>/dev/null | grep '/scan$' | head -n 1 || true)"
report "gazebo_scan_topic=${SCAN_GZ_TOPIC:-missing}"
if [[ -n "${SCAN_GZ_TOPIC}" ]]; then
  run timeout 8 gz topic -e -t "${SCAN_GZ_TOPIC}" -n 1
fi
ros2 topic pub -r 10 /cmd_vel_teleop geometry_msgs/msg/Twist \
  '{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}' \
  >/dev/null 2>&1 &
zero_pid=$!
sleep 2
run timeout 8 ros2 topic echo /odom --once
kill "${zero_pid}" 2>/dev/null || true
wait "${zero_pid}" 2>/dev/null || true
sleep 1
run ros2 topic info /cmd_vel_teleop -v
report "launch_tail:"
tail -n 120 "${LAUNCH_LOG}" >>"${REPORT}" || true
report "report=${REPORT}"

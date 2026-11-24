#!/usr/bin/env bash
# Exercise the same SLAM goal with an independently moving obstacle.
set -Eeuo pipefail

# shellcheck source=scripts/test/acceptance_headless.sh
source "$(dirname -- "${BASH_SOURCE[0]}")/acceptance_headless.sh"
prepare_environment
install_cleanup_traps

WORLD="$(ros2 pkg prefix vehicle_simulation)/share/vehicle_simulation/worlds/test_world_dynamic.sdf"
if [[ ! -f "${WORLD}" ]]; then
  echo "dynamic world not installed at ${WORLD}. Run colcon build first." >&2
  exit 1
fi
export VEHICLE_TEST_WORLD="${WORLD}"

bridge_pid=""
finish_dynamic() {
  if [[ -n "${bridge_pid}" ]]; then
    kill -TERM "${bridge_pid}" 2>/dev/null || true
    for _ in $(seq 1 5); do
      kill -0 "${bridge_pid}" 2>/dev/null || break
      sleep 1
    done
    kill -KILL "${bridge_pid}" 2>/dev/null || true
    wait "${bridge_pid}" 2>/dev/null || true
  fi
  cleanup
}
trap finish_dynamic EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

echo "=== moving-obstacle navigation acceptance ==="
start_stack dynamic-obstacle vehicle_bringup bringup.launch.py \
  slam:=true nav2:=true headless:=true rviz:=false \
  world:="${WORLD}" readiness_timeout:=120.0

# Track the bridge binary directly so cleanup can reap it as well as Gazebo.
BRIDGE="$(ros2 pkg prefix ros_gz_bridge)/lib/ros_gz_bridge/parameter_bridge"
"${BRIDGE}" '/moving_obstacle/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry' \
  --ros-args -p use_sim_time:=true >"${LOG_DIR}/dynamic-obstacle-bridge.log" 2>&1 &
bridge_pid=$!

wait_for_action /navigate_to_pose 180
python3 "${REPO_ROOT}/scripts/test/validate_map_tf.py" \
  --min-width 50 --min-height 50 --timeout 45

# The dynamic model's 0.40 m square footprint matches test_world_dynamic.sdf.
python3 "${REPO_ROOT}/scripts/test/validate_nav_goal.py" \
  --goal-x 2.8 --goal-y 1.0 --timeout 180 --max-error 0.35 \
  --dynamic-obstacle-topic /moving_obstacle/odom --dynamic-obstacle-size 0.40 0.40

echo 'MOVING-OBSTACLE ACCEPTANCE PASSES'

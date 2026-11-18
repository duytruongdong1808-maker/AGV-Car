#!/usr/bin/env bash
# Headless acceptance for a MOVING obstacle.
#
# The three stages in acceptance_headless.sh all run against test_world.sdf,
# whose every model is <static>true</static>. They prove the robot plans around
# furniture; they say nothing about the "tránh chướng ngại vật động" half of the
# requirement. This stage covers that gap and is deliberately a separate script
# and a separate world:
#
#   * demo_map.pgm is generated from test_world.sdf, and validate_nav_goal.py
#     reads that same file to build its static collision envelope. Dropping a
#     moving model into it would bake the obstacle into the map at its spawn
#     pose and then treat it as furniture forever.
#   * A dynamic test has more ways to be flaky than a static one. Keeping it out
#     of the main script means a flake here cannot take the proven stages down
#     with it.
#
# The moving obstacle needs no driver process: <initial_linear> plus
# <initial_angular> on VelocityControl sustains the loop for the whole run. That
# was measured, not assumed - an earlier version republished a twist every
# second before a probe showed it made no difference once the obstacle was
# clear of the static furniture it had been wedged against.
set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"
WORKSPACE="${REPO_ROOT}/ros2_ws"
LOG_DIR="${CI_LOG_DIR:-${REPO_ROOT}/logs/ci}"
mkdir -p "${LOG_DIR}"

set +u
source /opt/ros/jazzy/setup.bash
source "${WORKSPACE}/install/setup.bash"
set -u

export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-offscreen}"
export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
export MESA_GL_VERSION_OVERRIDE="${MESA_GL_VERSION_OVERRIDE:-3.3}"
export RCUTILS_LOGGING_BUFFERED_STREAM=1

OBSTACLE_TOPIC="/moving_obstacle/odom"
# Must match the box in test_world_dynamic.sdf. Kept here rather than parsed
# because the parser deliberately refuses to treat the moving model as geometry.
OBSTACLE_SIZE_X=0.40
OBSTACLE_SIZE_Y=0.40

WORLD="$(ros2 pkg prefix vehicle_simulation)/share/vehicle_simulation/worlds/test_world_dynamic.sdf"
if [[ ! -f "${WORLD}" ]]; then
  echo "dynamic world not installed at ${WORLD}; run colcon build first" >&2
  exit 1
fi

launch_pid=""
launch_pgid=""
bridge_pid=""

# Every wait here is bounded. An unbounded `wait` on the bridge hung this
# function forever the first time it ran: parameter_bridge ignored SIGINT, the
# EXIT trap never returned, and the whole stack - Gazebo included - stayed up
# publishing /clock into whatever ran next.
wait_for_exit() {
  local pid="$1"
  local seconds="$2"
  for _ in $(seq 1 "${seconds}"); do
    kill -0 "${pid}" 2>/dev/null || return 0
    sleep 1
  done
  return 1
}

signal_launch_group_members() {
  local signal="$1"
  local pid
  [[ -n "${launch_pgid}" ]] || return 0
  for pid in $(ps -eo pid=,pgid= | awk -v group="${launch_pgid}" '$2 == group {print $1}'); do
    kill -s "${signal}" "${pid}" 2>/dev/null || true
  done
}

stop_stack() {
  set +e
  if [[ -n "${bridge_pid}" ]] && kill -0 "${bridge_pid}" 2>/dev/null; then
    kill -INT "${bridge_pid}" 2>/dev/null
    wait_for_exit "${bridge_pid}" 5 || kill -KILL "${bridge_pid}" 2>/dev/null
  fi
  # Reap the tracked bridge so Bash does not report its intentional KILL as a
  # spurious failed background job after an otherwise successful acceptance.
  if [[ -n "${bridge_pid}" ]]; then
    wait "${bridge_pid}" 2>/dev/null || true
  fi
  if [[ -n "${launch_pgid}" ]] && kill -0 -- "-${launch_pgid}" 2>/dev/null; then
    kill -INT -- "-${launch_pgid}" 2>/dev/null
    for _ in $(seq 1 30); do
      kill -0 -- "-${launch_pgid}" 2>/dev/null || break
      sleep 1
    done
    kill -KILL -- "-${launch_pgid}" 2>/dev/null
    signal_launch_group_members KILL
  fi
  bridge_pid=""
  launch_pid=""
  launch_pgid=""
  set -e
}
trap stop_stack EXIT INT TERM

echo "=== moving-obstacle navigation acceptance ==="
LAUNCH_LOG="${LOG_DIR}/dynamic-obstacle.log"
setsid ros2 launch vehicle_bringup bringup.launch.py \
  slam:=true nav2:=true headless:=true rviz:=false \
  world:="${WORLD}" readiness_timeout:=120.0 >"${LAUNCH_LOG}" 2>&1 &
launch_pid=$!
launch_pgid="$(ps -o pgid= -p "${launch_pid}" | tr -d ' ')"

# The obstacle's ground truth is bridged here rather than in sim.launch.py so
# the static stages keep exactly the bridge they already have.
ros2 run ros_gz_bridge parameter_bridge \
  "${OBSTACLE_TOPIC}@nav_msgs/msg/Odometry[gz.msgs.Odometry" \
  --ros-args -p use_sim_time:=true >"${LOG_DIR}/dynamic-obstacle-bridge.log" 2>&1 &
bridge_pid=$!

# `ros2 action list` shows the name as soon as any endpoint is discovered, which
# is earlier than the server being able to accept a goal: the first run of this
# stage listed the action and then failed with "action server not available"
# 15 s later. Wait for an actual action server count instead.
deadline=$((SECONDS + 180))
until ros2 action info /navigate_to_pose 2>/dev/null \
  | grep -qE 'Action servers: [1-9]'; do
  if (( SECONDS >= deadline )); then
    echo "timed out waiting for /navigate_to_pose" >&2
    tail -n 160 "${LAUNCH_LOG}" >&2 || true
    exit 1
  fi
  if ! kill -0 "${launch_pid}" 2>/dev/null; then
    echo "launch exited before Nav2 came up" >&2
    tail -n 160 "${LAUNCH_LOG}" >&2 || true
    exit 1
  fi
  sleep 2
done

# The simulated LDS02RR reaches 6 m, so the stationary start pose maps only its
# surroundings (see acceptance_headless.sh); the goal below is the real check.
python3 "${REPO_ROOT}/scripts/test/validate_map_tf.py" \
  --min-width 50 --min-height 50 --timeout 45

# Same goal as the static mapping stage, so a failure here points at the moving
# obstacle rather than at a goal the robot could never reach anyway.
python3 "${REPO_ROOT}/scripts/test/validate_nav_goal.py" \
  --goal-x 2.8 --goal-y 1.0 --timeout 180 --max-error 0.35 \
  --dynamic-obstacle-topic "${OBSTACLE_TOPIC}" \
  --dynamic-obstacle-size "${OBSTACLE_SIZE_X}" "${OBSTACLE_SIZE_Y}"

echo 'MOVING-OBSTACLE ACCEPTANCE PASSES'

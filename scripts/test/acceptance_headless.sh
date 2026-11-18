#!/usr/bin/env bash
# Full headless simulation acceptance for CI.
set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"
WORKSPACE="${REPO_ROOT}/ros2_ws"
LOG_DIR="${CI_LOG_DIR:-${REPO_ROOT}/logs/ci}"
mkdir -p "${LOG_DIR}"

# ROS setup scripts may reference intentionally unset trace variables. Source
# them before restoring nounset so the acceptance runner remains strict after
# the environment is ready.
set +u
source /opt/ros/jazzy/setup.bash
source "${WORKSPACE}/install/setup.bash"
set -u

# Gazebo still renders the GPU lidar in server-only mode. Software GL keeps the
# acceptance job deterministic on GitHub-hosted runners without WSLg/X11.
export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-offscreen}"
export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
export MESA_GL_VERSION_OVERRIDE="${MESA_GL_VERSION_OVERRIDE:-3.3}"
export RCUTILS_LOGGING_BUFFERED_STREAM=1

launch_pid=""
launch_pgid=""
launch_log=""
runner_pgid="$(ps -o pgid= -p "$$" | tr -d ' ')"
cleanup_in_progress=0

has_safe_launch_group() {
  [[ -n "${launch_pgid}" && -n "${runner_pgid}" && "${launch_pgid}" != "${runner_pgid}" ]]
}

signal_process_tree() {
  local pid="$1"
  local signal="$2"
  local child
  for child in $(pgrep -P "${pid}" 2>/dev/null); do
    signal_process_tree "${child}" "${signal}"
  done
  kill -s "${signal}" "${pid}" 2>/dev/null || true
}

launch_is_running() {
  if has_safe_launch_group; then
    kill -0 -- "-${launch_pgid}" 2>/dev/null
  else
    kill -0 "${launch_pid}" 2>/dev/null
  fi
}

signal_launch() {
  local signal="$1"
  if has_safe_launch_group; then
    kill -s "${signal}" -- "-${launch_pgid}" 2>/dev/null || true
  else
    # setsid can leave the launch in this runner's group; only signal its tree.
    signal_process_tree "${launch_pid}" "${signal}"
  fi
}

signal_launch_group_members() {
  local signal="$1"
  local pid
  has_safe_launch_group || return 0
  # A launcher may exit before Gazebo has reaped every descendant. Target only
  # members of this run's dedicated setsid PGID; never sweep other ROS/Gazebo
  # sessions on the host.
  for pid in $(ps -eo pid=,pgid= | awk -v group="${launch_pgid}" '$2 == group {print $1}'); do
    kill -s "${signal}" "${pid}" 2>/dev/null || true
  done
}

stop_stack() {
  if [[ -n "${launch_pid}" ]] && launch_is_running; then
    signal_launch INT
    for _ in $(seq 1 30); do
      launch_is_running || break
      sleep 1
    done
    signal_launch TERM
    for _ in $(seq 1 10); do
      launch_is_running || break
      sleep 1
    done
    signal_launch KILL
    signal_launch_group_members KILL
    # ros2 launch normally remains in that group, but kill the tracked leader
    # explicitly as a final guard if it detached while reaping a child.
    if kill -0 "${launch_pid}" 2>/dev/null; then
      kill -KILL "${launch_pid}" 2>/dev/null || true
    fi
  fi
  # A signaled launch may return nonzero, or exit before shutdown starts.
  # Reap it without changing the caller's errexit setting.
  if [[ -n "${launch_pid}" ]]; then
    wait "${launch_pid}" 2>/dev/null || true
  fi
  launch_pid=""
  launch_pgid=""
}

cleanup() {
  if (( cleanup_in_progress )); then
    return
  fi
  cleanup_in_progress=1
  trap - EXIT INT TERM
  stop_stack
}
trap cleanup EXIT
trap 'cleanup; exit 130' INT
trap 'cleanup; exit 143' TERM

start_stack() {
  local label="$1"
  local pgid
  shift
  launch_log="${LOG_DIR}/${label}.log"
  echo "=== starting ${label} ==="
  # Put every launch child, including Gazebo, in one process group so a failed
  # case cannot leave a simulator publishing a second /clock into the next one.
  setsid ros2 launch "$@" >"${launch_log}" 2>&1 &
  launch_pid=$!
  launch_pgid=""
  # The background child initially inherits our PGID, before setsid runs.
  # Recording it immediately can make shutdown kill the acceptance runner.
  for _ in $(seq 1 40); do
    pgid="$(ps -o pgid= -p "${launch_pid}" | tr -d ' ')" || true
    if [[ "${pgid}" == "${launch_pid}" && "${pgid}" != "${runner_pgid}" ]]; then
      launch_pgid="${pgid}"
      return 0
    fi
    kill -0 "${launch_pid}" 2>/dev/null || break
    sleep 0.05
  done
  echo "launch did not establish a dedicated process group for ${label}" >&2
  return 1
}

wait_for_topic() {
  local topic="$1"
  local timeout_seconds="${2:-90}"
  local deadline=$((SECONDS + timeout_seconds))
  while (( SECONDS < deadline )); do
    if ! kill -0 "${launch_pid}" 2>/dev/null; then
      echo "launch exited while waiting for ${topic}" >&2
      tail -n 120 "${launch_log}" >&2 || true
      return 1
    fi
    if ros2 topic list 2>/dev/null | grep -Fxq "${topic}"; then
      return 0
    fi
    sleep 1
  done
  echo "timed out waiting for ${topic}" >&2
  tail -n 120 "${launch_log}" >&2 || true
  return 1
}

wait_for_action() {
  local action="$1"
  local timeout_seconds="${2:-120}"
  local deadline=$((SECONDS + timeout_seconds))
  while (( SECONDS < deadline )); do
    if ! kill -0 "${launch_pid}" 2>/dev/null; then
      echo "launch exited while waiting for ${action}" >&2
      tail -n 160 "${launch_log}" >&2 || true
      return 1
    fi
    if ros2 action list 2>/dev/null | grep -Fxq "${action}"; then
      return 0
    fi
    sleep 1
  done
  echo "timed out waiting for ${action}" >&2
  tail -n 160 "${launch_log}" >&2 || true
  return 1
}

echo "=== drivetrain, mux and motion ==="
# An obstacle-free arena on purpose. This stage measures drivetrain kinematics
# and runs its six velocity cases back to back without resetting the robot
# pose, so position accumulates; on a slow runner the sampling windows stretch
# and that drift reaches the box at (1.4, 0). The robot stalls against it and
# the measured average velocity falls under threshold - which is exactly how
# the diagonal case failed CI at vx=0.124 against a 0.130 limit. Obstacle
# avoidance is covered by the three stages that follow.
OPEN_WORLD="$(ros2 pkg prefix vehicle_simulation)/share/vehicle_simulation/worlds/test_world_open.sdf"
start_stack drivetrain vehicle_bringup drivetrain.launch.py \
  headless:=true rviz:=false world:="${OPEN_WORLD}"
wait_for_topic /scan
"${REPO_ROOT}/scripts/test/validate_mecanum_runtime.sh"
"${REPO_ROOT}/scripts/test/validate_mecanum_motion.sh"
ros2 run vehicle_bringup validate_twist_mux.py --timeout 0.5
stop_stack
echo "=== drivetrain stack stopped ==="

echo "=== online mapping and navigation ==="
start_stack mapping vehicle_bringup bringup.launch.py \
  slam:=true nav2:=true headless:=true rviz:=false readiness_timeout:=120.0
wait_for_action /navigate_to_pose 150
# The simulated LiDAR models the real LDS02RR (6 m range), so the map the
# stationary robot builds before its first goal spans only what it sees from
# the start pose (~62 x 63 cells at 0.05 m). Require a map from live scans
# here; the Nav2 goal below is the real mapping-and-navigation check.
python3 "${REPO_ROOT}/scripts/test/validate_map_tf.py" \
  --min-width 50 --min-height 50 --timeout 45
python3 "${REPO_ROOT}/scripts/test/validate_nav_goal.py" \
  --goal-x 2.8 --goal-y 1.0 --timeout 120 --max-error 0.35
stop_stack
echo "=== mapping stack stopped ==="

echo "=== map restart, AMCL localization and navigation ==="
MAP_FILE="${WORKSPACE}/src/vehicle_navigation/maps/demo_map.yaml"
start_stack localization vehicle_bringup bringup.launch.py \
  slam:=false nav2:=true map:="${MAP_FILE}" \
  initial_pose_x:=0.0 initial_pose_y:=-1.0 initial_pose_yaw:=0.0 \
  headless:=true rviz:=false readiness_timeout:=120.0
wait_for_action /navigate_to_pose 150
python3 "${REPO_ROOT}/scripts/test/validate_map_tf.py" \
  --min-width 250 --min-height 250 --timeout 45
python3 "${REPO_ROOT}/scripts/test/validate_nav_goal.py" \
  --goal-x -2.0 --goal-y -2.0 --timeout 120 --max-error 0.35
stop_stack
echo "=== localization stack stopped ==="

echo 'ALL HEADLESS ACCEPTANCE CASES PASS'

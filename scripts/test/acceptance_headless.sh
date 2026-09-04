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

stop_stack() {
  set +e
  if [[ -n "${launch_pid}" ]] && {
    kill -0 "${launch_pid}" 2>/dev/null ||
      [[ -n "${launch_pgid}" ]] && kill -0 -- "-${launch_pgid}" 2>/dev/null
  }; then
    if [[ -n "${launch_pgid}" ]] && kill -0 -- "-${launch_pgid}" 2>/dev/null; then
      kill -INT -- "-${launch_pgid}" 2>/dev/null
    else
      kill -INT "${launch_pid}" 2>/dev/null
    fi
    for _ in $(seq 1 30); do
      if [[ -n "${launch_pgid}" ]]; then
        kill -0 -- "-${launch_pgid}" 2>/dev/null || break
      else
        kill -0 "${launch_pid}" 2>/dev/null || break
      fi
      sleep 1
    done
    if [[ -n "${launch_pgid}" ]] && kill -0 -- "-${launch_pgid}" 2>/dev/null; then
      kill -TERM -- "-${launch_pgid}" 2>/dev/null
    else
      kill -TERM "${launch_pid}" 2>/dev/null
    fi
    for _ in $(seq 1 10); do
      if [[ -n "${launch_pgid}" ]]; then
        kill -0 -- "-${launch_pgid}" 2>/dev/null || break
      else
        kill -0 "${launch_pid}" 2>/dev/null || break
      fi
      sleep 1
    done
    if [[ -n "${launch_pgid}" ]] && kill -0 -- "-${launch_pgid}" 2>/dev/null; then
      kill -KILL -- "-${launch_pgid}" 2>/dev/null
    fi
    # ros2 launch normally remains in that group, but kill the tracked leader
    # explicitly as a final guard if it detached while reaping a child.
    if kill -0 "${launch_pid}" 2>/dev/null; then
      kill -KILL "${launch_pid}" 2>/dev/null
    fi
    wait "${launch_pid}" 2>/dev/null
  fi
  launch_pid=""
  launch_pgid=""
  set -e
}

cleanup() {
  stop_stack
}
trap cleanup EXIT INT TERM

start_stack() {
  local label="$1"
  shift
  launch_log="${LOG_DIR}/${label}.log"
  echo "=== starting ${label} ==="
  # Put every launch child, including Gazebo, in one process group so a failed
  # case cannot leave a simulator publishing a second /clock into the next one.
  setsid ros2 launch "$@" >"${launch_log}" 2>&1 &
  launch_pid=$!
  launch_pgid="$(ps -o pgid= -p "${launch_pid}" | tr -d ' ')"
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
start_stack drivetrain vehicle_bringup drivetrain.launch.py headless:=true rviz:=false
wait_for_topic /scan
"${REPO_ROOT}/scripts/test/validate_mecanum_runtime.sh"
"${REPO_ROOT}/scripts/test/validate_mecanum_motion.sh"
ros2 run vehicle_bringup validate_twist_mux.py --timeout 0.5
stop_stack

echo "=== online mapping and navigation ==="
start_stack mapping vehicle_bringup bringup.launch.py \
  slam:=true nav2:=true headless:=true rviz:=false readiness_timeout:=120.0
wait_for_action /navigate_to_pose 150
python3 "${REPO_ROOT}/scripts/test/validate_map_tf.py" \
  --min-width 250 --min-height 250 --timeout 45
python3 "${REPO_ROOT}/scripts/test/validate_nav_goal.py" \
  --goal-x 2.8 --goal-y 1.0 --timeout 120 --max-error 0.35
stop_stack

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

echo 'ALL HEADLESS ACCEPTANCE CASES PASS'

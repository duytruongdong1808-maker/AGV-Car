#!/usr/bin/env bash
# Full headless simulation acceptance for CI.

prepare_environment() {
  local script_dir setup_status=0 shell_options="$-"
  script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)" || return
  REPO_ROOT="$(cd -- "${script_dir}/../.." && pwd)" || return
  WORKSPACE="${REPO_ROOT}/ros2_ws"
  LOG_DIR="${CI_LOG_DIR:-${REPO_ROOT}/logs/ci}"
  mkdir -p "${LOG_DIR}" || return

  # ROS setup scripts may reference intentionally unset trace variables.
  set +u
  source /opt/ros/jazzy/setup.bash && source "${WORKSPACE}/install/setup.bash" || setup_status=$?
  if [[ "${shell_options}" == *u* ]]; then
    set -u
  fi
  if (( setup_status != 0 )); then
    return "${setup_status}"
  fi

  # Gazebo still renders the GPU lidar in server-only mode. Software GL keeps the
  # acceptance job deterministic on GitHub-hosted runners without WSLg/X11.
  export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-offscreen}"
  export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
  export MESA_GL_VERSION_OVERRIDE="${MESA_GL_VERSION_OVERRIDE:-3.3}"
  export RCUTILS_LOGGING_BUFFERED_STREAM=1
}

launch_pid=""
launch_pgid=""
launch_log=""
runner_pgid=""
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
  if [[ "${signal}" == INT ]]; then
    # Let ros2 launch handle SIGINT and coordinate its children before the
    # bounded group-wide TERM/KILL fallback.
    kill -s INT "${launch_pid}" 2>/dev/null || true
  elif has_safe_launch_group; then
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

install_cleanup_traps() {
  runner_pgid="$(ps -o pgid= -p "$$" | tr -d ' ')"
  trap cleanup EXIT
  trap 'cleanup; exit 130' INT
  trap 'cleanup; exit 143' TERM
}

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
  wait_for_graph_match "${topic}" "${timeout_seconds}" "${topic}" topic list
}

wait_for_action() {
  local action="$1"
  local timeout_seconds="${2:-120}"
  local deadline=$((SECONDS + timeout_seconds)) remaining
  wait_for_graph_match "${action}" "${timeout_seconds}" 'Action servers: [1-9][0-9]*' \
    action info "${action}" || return
  if [[ "${action}" != /navigate_to_pose ]]; then
    return 0
  fi
  remaining=$((deadline - SECONDS))
  (( remaining > 0 )) || return 1
  # Nav2 creates this action endpoint while configuring BT Navigator, before
  # the lifecycle manager activates it. Do not send goals during that window.
  wait_for_graph_match "${action} lifecycle readiness" "${remaining}" \
    'active \[3\]' lifecycle get /bt_navigator
}

wait_for_graph_match() {
  local name="$1" timeout_seconds="$2" pattern="$3"
  shift 3
  local deadline=$((SECONDS + timeout_seconds)) remaining output
  while (( SECONDS < deadline )); do
    if ! kill -0 "${launch_pid}" 2>/dev/null; then
      echo "launch exited while waiting for ${name}" >&2
      tail -n 160 "${launch_log}" >&2 || true
      return 1
    fi
    remaining=$(( deadline - SECONDS ))
    (( remaining > 0 )) || break
    if output="$(timeout -k 1 "${remaining}" ros2 "$@" 2>/dev/null)" &&
        grep -Exq "${pattern}" <<<"${output}"; then
      return 0
    fi
    if (( SECONDS < deadline )); then
      sleep 1
    fi
  done
  echo "timed out waiting for ${name}" >&2
  tail -n 160 "${launch_log}" >&2 || true
  return 1
}

run_check() {
  local label="$1" status
  shift
  if "$@"; then
    return 0
  else
    status=$?
    echo "[FAIL] ${label} (exit ${status})" >&2
    acceptance_failures=$((acceptance_failures + 1))
  fi
}

run_drivetrain() {
  local simulation_prefix
  # The six kinematics cases run back to back and accumulate travel.
  simulation_prefix="$(ros2 pkg prefix vehicle_simulation)" || return
  start_stack drivetrain vehicle_bringup drivetrain.launch.py \
    headless:=true rviz:=false \
    world:="${simulation_prefix}/share/vehicle_simulation/worlds/test_world_open.sdf" || return
  run_check 'drivetrain runtime' "${REPO_ROOT}/scripts/test/validate_mecanum_runtime.sh"
  run_check 'mecanum motion' "${REPO_ROOT}/scripts/test/validate_mecanum_motion.sh"
  run_check 'twist mux' ros2 run vehicle_bringup validate_twist_mux.py --timeout 0.5
}

run_mapping() {
  local readiness=0
  start_stack mapping vehicle_bringup bringup.launch.py \
    slam:=true nav2:=true headless:=true rviz:=false readiness_timeout:=120.0 || return
  wait_for_action /navigate_to_pose 150 || readiness=$?
  # The initial map must contain live returns from the simulated 6 m LiDAR.
  run_check 'online map and TF' python3 "${REPO_ROOT}/scripts/test/validate_map_tf.py" \
    --min-width 50 --min-height 50 --timeout 45
  (( readiness == 0 )) || return "${readiness}"
  run_check 'online mapping navigation' python3 "${REPO_ROOT}/scripts/test/validate_nav_goal.py" \
    --goal-x 2.8 --goal-y 1.0 --timeout 120 --max-error 0.35
}

run_localization() {
  local map_file="${WORKSPACE}/src/vehicle_navigation/maps/demo_map.yaml" readiness=0
  start_stack localization vehicle_bringup bringup.launch.py \
    slam:=false nav2:=true map:="${map_file}" \
    initial_pose_x:=0.0 initial_pose_y:=-1.0 initial_pose_yaw:=0.0 \
    headless:=true rviz:=false readiness_timeout:=120.0 || return
  wait_for_action /navigate_to_pose 150 || readiness=$?
  run_check 'restarted map and TF' python3 "${REPO_ROOT}/scripts/test/validate_map_tf.py" \
    --min-width 250 --min-height 250 --timeout 45
  (( readiness == 0 )) || return "${readiness}"
  run_check 'AMCL navigation' python3 "${REPO_ROOT}/scripts/test/validate_nav_goal.py" \
    --goal-x -2.0 --goal-y -2.0 --timeout 120 --max-error 0.35
}

run_acceptance() {
  local acceptance_failures=0
  prepare_environment || return
  install_cleanup_traps

  echo "=== drivetrain, mux and motion ==="
  run_check 'drivetrain setup' run_drivetrain
  stop_stack
  echo "=== drivetrain stack stopped ==="

  echo "=== online mapping and navigation ==="
  run_check 'mapping setup' run_mapping
  stop_stack
  echo "=== mapping stack stopped ==="

  echo "=== map restart, AMCL localization and navigation ==="
  run_check 'localization setup' run_localization
  stop_stack
  echo "=== localization stack stopped ==="

  if (( acceptance_failures > 0 )); then
    echo "${acceptance_failures} HEADLESS ACCEPTANCE CHECK(S) FAILED"
    return 1
  fi
  echo 'ALL HEADLESS ACCEPTANCE CASES PASS'
}

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  set -Eeuo pipefail
  run_acceptance
fi

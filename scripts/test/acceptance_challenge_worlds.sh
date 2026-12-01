#!/usr/bin/env bash
# Navigate the three static mecanum challenge worlds with online SLAM.
set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"

usage() {
  echo "Usage: $0 [all|slalom|corner|docking]"
}

if (( $# > 1 )); then
  usage >&2
  exit 2
fi
course="${1:-all}"
case "${course}" in
  all) courses=(slalom corner docking) ;;
  slalom|corner|docking) courses=("${course}") ;;
  -h|--help) usage; exit 0 ;;
  *) usage >&2; exit 2 ;;
esac

CI_LOG_DIR="${CI_LOG_DIR:-${REPO_ROOT}/logs/ci/challenge_worlds}"
source "${SCRIPT_DIR}/acceptance_headless.sh"
prepare_environment
install_cleanup_traps
WORLD_DIR="$(ros2 pkg prefix vehicle_simulation)/share/vehicle_simulation/worlds"

validate_map_extent() {
  local label="$1" min_width_m="$2" min_height_m="$3" quality="${4:-false}"
  local arguments=(
    --min-width 0 --min-height 0 \
    --min-width-m "${min_width_m}" --min-height-m "${min_height_m}" \
    --timeout 45
  )
  if [[ "${quality}" == true ]]; then
    arguments+=(--require-map-quality)
  fi
  python3 "${SCRIPT_DIR}/validate_map_tf.py" \
    "${arguments[@]}" 2>&1 | tee "${LOG_DIR}/${label}.log"
}

validate_goal() {
  local world="$1" label="$2" x="$3" y="$4" max_error="$5"
  VEHICLE_TEST_WORLD="${world}" python3 "${SCRIPT_DIR}/validate_nav_goal.py" \
    --goal-x "${x}" --goal-y "${y}" --timeout 150 --max-error "${max_error}" \
    2>&1 | tee "${LOG_DIR}/${label}.log"
}

run_course() {
  local name="$1"
  local world="${WORLD_DIR}/mecanum_${name}.sdf"
  if [[ ! -f "${world}" ]]; then
    echo "world not installed at ${world}, run colcon build first" >&2
    return 1
  fi

  start_stack "${name}-launch" vehicle_bringup bringup.launch.py \
    world:="${world}" slam:=true nav2:=true nav_motion_model:=Omni \
    headless:=true rviz:=false readiness_timeout:=120.0 || return
  wait_for_action /navigate_to_pose 150 || return
  validate_map_extent "${name}-map-tf" 1.80 0.90 || return
  case "${name}" in
    slalom) validate_goal "${world}" slalom-goal 4.95 0.00 0.35 ;;
    corner)
      validate_goal "${world}" corner-turn 3.20 0.00 0.35 || return
      # Wait for the turn to reveal the north aisle on the live map.
      validate_map_extent corner-expanded-map-tf 1.80 3.51 true || return
      validate_goal "${world}" corner-goal 3.20 2.50 0.35
      ;;
    docking) validate_goal "${world}" docking-goal 3.70 0.62 0.22 ;;
  esac
}

failed_courses=()
for name in "${courses[@]}"; do
  if ! run_course "${name}"; then
    failed_courses+=("${name}")
  fi
  stop_stack
done
if (( ${#failed_courses[@]} > 0 )); then
  echo "CHALLENGE WORLD ACCEPTANCE FAILED (${failed_courses[*]})" >&2
  exit 1
fi
echo "CHALLENGE WORLD ACCEPTANCE PASSED (${course})"

#!/usr/bin/env bash
# Run Gateway-owned Auto Mapping through its dashboard WebSocket in Gazebo.
set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# Reuse the same headless setup, dedicated launch process group, and bounded
# teardown used by the existing Gazebo acceptance suites.
source "${SCRIPT_DIR}/acceptance_headless.sh"
prepare_environment
install_cleanup_traps
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"

SIM_SHARE="$(ros2 pkg prefix vehicle_simulation)/share/vehicle_simulation"
WORLD="${VEHICLE_TEST_WORLD:-${SIM_SHARE}/worlds/frontier_exploration.sdf}"
MAPS_DIRECTORY="${1:-${LOG_DIR}/frontier/maps}"
mkdir -p -- "${MAPS_DIRECTORY}"

if [[ ! -f "${WORLD}" ]]; then
  echo "frontier world not found: ${WORLD}" >&2
  exit 1
fi
export VEHICLE_TEST_WORLD="${WORLD}"

start_stack frontier-exploration.launch vehicle_bringup frontier_exploration.launch.py \
  world:="${WORLD}" headless:=true rviz:=false \
  maps_directory:="${MAPS_DIRECTORY}" readiness_timeout:=120.0
wait_for_action /navigate_to_pose 180
wait_for_topic /map 60

python3 -u "${SCRIPT_DIR}/acceptance_frontier_exploration.py" \
  --world "${WORLD}" --maps-directory "${MAPS_DIRECTORY}" \
  2>&1 | tee "${LOG_DIR}/frontier-exploration.acceptance.log"

echo 'FRONTIER EXPLORATION ACCEPTANCE PASSES'

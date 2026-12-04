#!/usr/bin/env bash
# Only the Gazebo stack is started. Never join a running robot's DDS graph.
set -Eeuo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/acceptance_headless.sh"
export ROS_DOMAIN_ID=187
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="agv_minimal_nav_$$_${RANDOM}"
prepare_environment
install_cleanup_traps
start_stack minimal-nav vehicle_bringup bringup.launch.py \
  sim:=true slam:=true nav2:=true fixed_path:=true headless:=true rviz:=false \
  world:="${REPO_ROOT}/scripts/test/fixtures/minimal_nav_world.sdf" readiness_timeout:=120.0
wait_for_action /navigate_to_pose 150
timeout -k 5 210 python3 "${REPO_ROOT}/scripts/test/validate_minimal_nav.py" \
  "${LOG_DIR}/minimal-nav.jsonl"

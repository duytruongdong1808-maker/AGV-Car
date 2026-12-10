#!/usr/bin/env bash
# Exercise the safety chain only on an isolated, headless Gazebo graph.
set -Eeuo pipefail
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$script_dir/acceptance_headless.sh"
export ROS_DOMAIN_ID=187 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
unset ROS_STATIC_PEERS ROS_DISCOVERY_SERVER
root="${CI_LOG_DIR:-$(mktemp -d /tmp/agv-sensor-faults.XXXXXX)}"
echo "Sensor acceptance logs: $root"
original_pythonpath="${PYTHONPATH:-}"
failed=0
modes=(drop tf-skew)
if (( $# > 0 )); then
  if (( $# != 1 )) || [[ "$1" != tf-delay ]]; then
    echo "Usage: $0 [tf-delay]" >&2
    exit 2
  fi
  modes=("$1")
fi
for mode in "${modes[@]}"; do
  export GZ_PARTITION="agv_minimal_nav_${mode}_$$_${RANDOM}"
  export CI_LOG_DIR="$root/$mode" ROS_HOME="$root/$mode/ros-home"
  mkdir -p "$ROS_HOME"
  export PYTHONPATH="$original_pythonpath"
  prepare_environment
  # Scope the publisher remap to the isolated ros2 launch process only.
  export AGV_SENSOR_FAULT_CASE="$mode"
  export PYTHONPATH="$script_dir/fixtures/sensor_fault_overlay:${PYTHONPATH:-}"
  install_cleanup_traps
  start_stack "sensor-$mode" vehicle_bringup bringup.launch.py \
    sim:=true slam:=true nav2:=true fixed_path:=true headless:=true rviz:=false \
    "world:=$REPO_ROOT/scripts/test/fixtures/minimal_nav_world.sdf" readiness_timeout:=120.0
  if ! timeout -k 5 155 python3 "$script_dir/validate_sensor_faults.py" \
      "$mode" "$CI_LOG_DIR/evidence.jsonl"; then
    failed=1
  fi
  stop_stack
done
exit "$failed"

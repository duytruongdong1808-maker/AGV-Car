#!/usr/bin/env bash
# Exercise the guarded Nav2 lane with a real smoother replacement in Gazebo.
set -Eeuo pipefail
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$script_dir/acceptance_headless.sh"
export ROS_DOMAIN_ID=188 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
unset ROS_STATIC_PEERS ROS_DISCOVERY_SERVER
root="${CI_LOG_DIR:-$(mktemp -d /tmp/agv-smoother-restart.XXXXXX)}"
echo "Smoother restart evidence: $root"
original_pythonpath="${PYTHONPATH:-}"
install_cleanup_traps
failed=0

for phase in replacement recovery; do
  export GZ_PARTITION="agv_smoother_restart_${phase}_$$_${RANDOM}"
  export CI_LOG_DIR="$root/$phase" ROS_HOME="$root/$phase/ros-home"
  mkdir -p "$ROS_HOME"
  export PYTHONPATH="$original_pythonpath"
  prepare_environment
  export PYTHONPATH="$script_dir/fixtures/smoother_restart_overlay:${PYTHONPATH:-}"
  start_stack "smoother-$phase" "$script_dir/fixtures/smoother_restart.launch.py" \
    "world:=$REPO_ROOT/scripts/test/fixtures/minimal_nav_world.sdf"
  if ! timeout -k 5 290 python3 "$script_dir/validate_smoother_restart.py" \
    "$phase" "$CI_LOG_DIR/evidence.jsonl" "$launch_pid"; then
    failed=1
  fi
  previous_group="$launch_pgid"
  stop_stack
  if ps -eo pgid=,stat= | awk -v pgid="$previous_group" '
    $1 == pgid && $2 !~ /^Z/ { live = 1 }
    END { exit !live }
  '; then
    echo "Isolated launch group $previous_group still has live processes" >&2
    exit 1
  fi
done
exit "$failed"

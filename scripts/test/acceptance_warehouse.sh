#!/usr/bin/env bash
# Run the warehouse approach, cart yield and delivery at three cart spawn phases.
set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export CI_LOG_DIR="${CI_LOG_DIR:-${SCRIPT_DIR}/../../logs/ci/warehouse}"
source "${SCRIPT_DIR}/acceptance_headless.sh"
prepare_environment
install_cleanup_traps

export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
export GZ_PARTITION="${GZ_PARTITION:-warehouse_$$}"

WORLD="$(ros2 pkg prefix vehicle_simulation)/share/vehicle_simulation/worlds/warehouse_demo.sdf"
MAP_DIR="$(realpath "${LOG_DIR}")"
# Localize against the warehouse's static geometry. The moving cart stays
# visible to live LiDAR and costmaps without becoming part of the saved map.
python3 "${REPO_ROOT}/tools/simulation/generate_map_from_world.py" \
  --world "${WORLD}" --pgm "${MAP_DIR}/warehouse.pgm" --yaml "${MAP_DIR}/warehouse.yaml"

phases=("$@")
if (( ${#phases[@]} == 0 )); then
  phases=(0 120 240)
fi

failed=0
for phase in "${phases[@]}"; do
  if [[ ! "${phase}" =~ ^(0|[1-9][0-9]{0,2})$ ]] || (( phase >= 360 )); then
    echo "cart spawn phase must be an integer from 0 to 359 degrees" >&2
    exit 2
  fi
  label="warehouse-${phase}deg"
  output="${LOG_DIR}/${label}"
  mkdir -p "${output}"
  phase_world="$(realpath "${output}")/warehouse_demo.sdf"

  # Change the cart's starting point and tangent while preserving its orbit.
  python3 - "${WORLD}" "${phase_world}" "${phase}" <<'PY'
import math
import sys
import xml.etree.ElementTree as ET

source, destination, phase = sys.argv[1:]
tree = ET.parse(source)
cart = tree.find("./world/model[@name='warehouse_cart']")
velocity = cart.find("plugin[@filename='gz-sim-velocity-control-system']")
radius = float(velocity.findtext('initial_linear').split()[0]) / float(
    velocity.findtext('initial_angular').split()[2])
pose = cart.find('pose')
x, y, z, roll, pitch, yaw = map(float, pose.text.split())
heading = yaw + math.radians(int(phase))
x += radius * (math.sin(heading) - math.sin(yaw))
y += radius * (math.cos(yaw) - math.cos(heading))
pose.text = f'{x:.9f} {y:.9f} {z} {roll} {pitch} {math.remainder(heading, math.tau):.9f}'
tree.write(destination, encoding='utf-8', xml_declaration=True)
PY

  echo "=== warehouse cart spawn phase ${phase} degrees ==="
  start_stack "${label}" vehicle_bringup bringup.launch.py \
    world:="${phase_world}" slam:=false map:="${MAP_DIR}/warehouse.yaml" \
    nav2:=true nav_motion_model:=DiffDrive \
    headless:=true rviz:=false readiness_timeout:=120.0
  if wait_for_action /navigate_to_pose 150 && \
      python3 "${SCRIPT_DIR}/validate_map_tf.py" --timeout 45 && \
      python3 -u "${SCRIPT_DIR}/validate_warehouse_yield.py" "${phase_world}" "${output}" \
        2>&1 | tee "${output}/result.log"; then
    echo "[PASS] warehouse phase ${phase} degrees"
  else
    echo "[FAIL] warehouse phase ${phase} degrees (launch log ${LOG_DIR}/${label}.log)" >&2
    failed=1
  fi
  stop_stack
done
exit "${failed}"

#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo_root="$(cd -- "${script_dir}/../.." && pwd)"
static_dir="${repo_root}/dashboard/dist"
workspace="${repo_root}/ros2_ws"

if [[ ! -f "${static_dir}/index.html" ]]; then
  echo "Dashboard build missing: ${static_dir}/index.html" >&2
  echo "Run 'npm run build' in ${repo_root}/dashboard first." >&2
  exit 1
fi
if [[ ! -f "${workspace}/install/setup.bash" ]]; then
  echo "ROS workspace is not built. Run colcon build in ${workspace}." >&2
  exit 1
fi

# shellcheck disable=SC1091
set +u
source "${workspace}/install/setup.bash"
set -u
exec ros2 launch vehicle_dashboard_gateway dashboard_gateway.launch.py \
  static_directory:="${static_dir}" \
  "$@"

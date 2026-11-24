#!/usr/bin/env bash
# Mecanum acceptance for an already-running Gazebo simulation.
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec python3 "${SCRIPT_DIR}/validate_mecanum_motion.py" "$@"

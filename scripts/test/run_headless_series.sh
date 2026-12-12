#!/usr/bin/env bash
# Copyright 2026 Truong Dong Duy
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.

# Execute drivetrain and Live SLAM acceptance cold runs serially.
set -Eeuo pipefail
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"
COUNT="${1:-5}"
PREFIX="${2:-headless-series}"

for run in $(seq 1 "${COUNT}"); do
  run_id="${PREFIX}-${run}"
  set +e
  bash "${SCRIPT_DIR}/run_headless_record.sh" "${run_id}"
  status=$?
  set -e
  if [[ "${status}" -ne 0 ]]; then
    echo "${run_id} failed with exit ${status}" >&2
    exit "${status}"
  fi
done

mkdir -p "${REPO_ROOT}/logs/ci"

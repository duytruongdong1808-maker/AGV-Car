#!/usr/bin/env bash
# Copyright 2026 Truong Dong Duy
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.

# Execute cold dynamic-acceptance runs serially with one log and exit code per run.
set -Eeuo pipefail
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"
COUNT="${1:-5}"
PREFIX="${2:-dynamic-series}"
LOG_DIR="${REPO_ROOT}/logs/ci"
mkdir -p "${LOG_DIR}"

for run in $(seq 1 "${COUNT}"); do
  run_id="${PREFIX}-${run}"
  set +e
  bash "${SCRIPT_DIR}/acceptance_dynamic_obstacle.sh" \
    >"${LOG_DIR}/${run_id}.stdout.log" 2>"${LOG_DIR}/${run_id}.stderr.log"
  status=$?
  set -e
  printf '%s\n' "${status}" >"${LOG_DIR}/${run_id}.exit"
  if [[ "${status}" -ne 0 ]]; then
    echo "${run_id} failed with exit ${status}" >&2
    exit "${status}"
  fi
done

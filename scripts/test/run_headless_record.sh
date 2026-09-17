#!/usr/bin/env bash
# Copyright 2026 Truong Dong Duy
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.

# Persist the true runner exit code for detached WSL execution.
set -u
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"
RUN_ID="${1:?run id required}"
LOG_DIR="${REPO_ROOT}/logs/ci"
mkdir -p "${LOG_DIR}"
set +e
bash "${SCRIPT_DIR}/acceptance_headless.sh" \
  >"${LOG_DIR}/${RUN_ID}.stdout.log" 2>"${LOG_DIR}/${RUN_ID}.stderr.log"
status=$?
printf '%s\n' "${status}" >"${LOG_DIR}/${RUN_ID}.exit"
exit "${status}"

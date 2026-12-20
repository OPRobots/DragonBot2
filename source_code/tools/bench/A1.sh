#!/usr/bin/env bash
# A1 — agregado y diagnóstico del baseline (odometry-reliability F1).
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=tools/bench/_odometry_bench.sh
source "${SCRIPT_DIR}/_odometry_bench.sh"
odometry_bench_main "A1" "/tmp/opencode/odometry-reliability-bench/A1" "$@"

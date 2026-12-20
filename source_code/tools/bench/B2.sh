#!/usr/bin/env bash
# B2 — baseline vuelta 2/3 en exotic (misma marca de START y binario).
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=tools/bench/_odometry_bench.sh
source "${SCRIPT_DIR}/_odometry_bench.sh"
odometry_bench_main "B2" "/tmp/opencode/odometry-reliability-bench/B2" "$@"

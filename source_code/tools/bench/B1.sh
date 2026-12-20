#!/usr/bin/env bash
# B1 — baseline vuelta 1/3 en exotic (odometry-reliability F1).
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=tools/bench/_odometry_bench.sh
source "${SCRIPT_DIR}/_odometry_bench.sh"
odometry_bench_main "B1" "/tmp/opencode/odometry-reliability-bench/B1" "$@"

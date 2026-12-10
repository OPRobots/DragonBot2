#!/usr/bin/env bash
# P1 — BMP280 raw y timing con el ventilador (presión de succión, F1).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=tools/bench/_pressure_bench.sh
source "${SCRIPT_DIR}/_pressure_bench.sh"

bench_main "P1" "evidence/pressure/F1/P1" "$@"

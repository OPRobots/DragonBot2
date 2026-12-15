#!/usr/bin/env bash
# S2 — captura real en la pista exotic (debug_dashboard F2).
set -euo pipefail
# Opciones F2: --require-rtmap, --feature-label, --output y --from-file
# (revalidación offline de un raw existente; vía _dashboard_bench.sh).

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=tools/bench/_dashboard_bench.sh
source "${SCRIPT_DIR}/_dashboard_bench.sh"

bench_main "exotic" "S2" "evidence/dashboard/F2/S2" "$@"

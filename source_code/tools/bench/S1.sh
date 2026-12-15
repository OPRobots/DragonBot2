#!/usr/bin/env bash
# S1 — captura real en la pista OPR (debug_dashboard F2).
set -euo pipefail
# Opciones F2: --require-rtmap, --feature-label, --output y --from-file
# (revalidación offline de un raw existente; vía _dashboard_bench.sh).

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=tools/bench/_dashboard_bench.sh
source "${SCRIPT_DIR}/_dashboard_bench.sh"

bench_main "opr" "S1" "evidence/dashboard/F2/S1" "$@"

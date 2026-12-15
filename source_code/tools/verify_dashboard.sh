#!/usr/bin/env bash
# Pruebas host/e2e del dashboard de debug (F1).
#
# Uso: tools/verify_dashboard.sh [host|e2e|all|rtmap] [EVIDENCIA [ARTEFACTOS]]
#   host  H1-H3 (self-tests) + H5 (compatibilidad con .txt filtrado y --raw)
#   e2e   H4 (fixture: default, --split --png (PNG combinado + SVG split),
#         --no-dashboard) + overlays intactos
#   all   host y e2e
#   rtmap R4: fixture RTMAP, default + --split --png (SVG split; PNG combinado)
#             + verify condicional
#
# Por defecto: EVIDENCIA=evidence/dashboard/F1 y ARTEFACTOS=$EVIDENCIA/H4.
# Con rtmap: EVIDENCIA=evidence/dashboard/rtmap/F1/R4 y ARTEFACTOS=$EVIDENCIA/artifacts.
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."

MODE="${1:-all}"
case "$MODE" in
  host|e2e|all|rtmap) ;;
  *)
    echo "uso: tools/verify_dashboard.sh [host|e2e|all|rtmap] [EVIDENCIA [ARTEFACTOS]]" >&2
    exit 2
    ;;
esac

if [ "$MODE" = "rtmap" ]; then
  EVIDENCE="${2:-evidence/dashboard/rtmap/F1/R4}"
  ARTEFACTOS="${3:-$EVIDENCE/artifacts}"
else
  EVIDENCE="${2:-evidence/dashboard/F1}"
  ARTEFACTOS="${3:-$EVIDENCE/H4}"
fi
HOST_LOG="$EVIDENCE/host.txt"
E2E_LOG="$EVIDENCE/e2e.txt"
R4_LOG="$EVIDENCE/rtmap.txt"
H5_DIR="$EVIDENCE/H5"
OVERLAY="tools/robotracer_overlay.py"
DEBUG_FIXTURE="tools/fixtures/debug_stream.txt"
RTMAP_FIXTURE="tools/fixtures/rtmap_stream.txt"
LEGACY_FIXTURE="tools/fixtures/overlay_stream.txt"
mkdir -p "$EVIDENCE"

run_step() {
  local log="$1"
  shift
  echo "\$ $*" | tee -a "$log"
  "$@" 2>&1 | tee -a "$log"
}

record() {
  local log="$1"
  shift
  printf '%s\n' "$*" | tee -a "$log"
}

parse_summary() {
  local out="$1"
  local field="$2"
  printf '%s\n' "$out" | sed -n "s/.*[ ,]${field}=\\([^,]*\\).*/\\1/p"
}

host_suite() {
  local ok=0
  : > "$HOST_LOG"

  record "$HOST_LOG" "## H1 — parser completo"
  run_step "$HOST_LOG" python3 tools/debug_log.py --self-test || ok=1

  record "$HOST_LOG" "## H2 — dashboard"
  run_step "$HOST_LOG" python3 tools/plot_debug_dashboard.py --self-test || ok=1

  record "$HOST_LOG" "## H3 — entrypoint y verify"
  run_step "$HOST_LOG" python3 "$OVERLAY" --self-test || ok=1

  record "$HOST_LOG" "## H5 — compatibilidad (filtrado, raw, no-dashboard)"
  h5_suite || ok=1

  if [ "$ok" -eq 0 ]; then
    record "$HOST_LOG" "VERIFY: PASS (host)"
    return 0
  fi
  record "$HOST_LOG" "VERIFY: FAIL (host)"
  return 1
}

h5_suite() {
  local ok=0
  local out txt overlay dash
  rm -rf "$H5_DIR"
  mkdir -p "$H5_DIR/filtered" "$H5_DIR/rerun" "$H5_DIR/legacy" \
    "$H5_DIR/nodash" "$H5_DIR/raw"

  # 1) Genera un .txt filtrado desde el fixture raw.
  echo "\$ python3 $OVERLAY --from-file $DEBUG_FIXTURE --output-dir $H5_DIR/filtered --track exotic --no-dashboard --quiet" | tee -a "$HOST_LOG"
  if ! out=$(python3 "$OVERLAY" --from-file "$DEBUG_FIXTURE" \
      --output-dir "$H5_DIR/filtered" --track exotic --no-dashboard --quiet 2>>"$HOST_LOG"); then
    record "$HOST_LOG" "FAIL (H5.1): la captura del fixture fallo"
    return 1
  fi
  record "$HOST_LOG" "$out"

  # 2) Reanaliza el .txt filtrado: aviso filtered_input y paneles de odometria.
  txt=$(parse_summary "$out" txt)
  echo "\$ python3 $OVERLAY --from-file $txt --output-dir $H5_DIR/rerun --track exotic --quiet" | tee -a "$HOST_LOG"
  if ! out=$(python3 "$OVERLAY" --from-file "$txt" --output-dir "$H5_DIR/rerun" \
      --track exotic --quiet 2>"$H5_DIR/rerun.err"); then
    record "$HOST_LOG" "FAIL (H5.2): la relectura filtrada devolvio error"
    return 1
  fi
  cat "$H5_DIR/rerun.err" | tee -a "$HOST_LOG"
  record "$HOST_LOG" "$out"
  if ! grep -q "filtered_input" "$H5_DIR/rerun.err"; then
    record "$HOST_LOG" "FAIL (H5.2): falta el aviso filtered_input"
    ok=1
  fi
  if ! grep -q "rtmap_absent" "$H5_DIR/rerun.err"; then
    record "$HOST_LOG" "FAIL (H5.2): falta el aviso rtmap_absent"
    ok=1
  fi
  txt=$(parse_summary "$out" txt)
  overlay=$(parse_summary "$out" overlay)
  dash=$(parse_summary "$out" dashboard)
  if [ -z "$txt" ] || [ -z "$overlay" ] || [ -z "$dash" ] || [ "$dash" = "-" ]; then
    record "$HOST_LOG" "FAIL (H5.2): faltan txt/overlay/dashboard"
    ok=1
  else
    run_step "$HOST_LOG" python3 "$OVERLAY" --verify-artifacts "$txt" "$overlay" \
      --min-rows 100 --dashboard "$dash" || ok=1
  fi

  # 3) Fixture antiguo: el control no estandar se inventaria como `other`.
  echo "\$ python3 $OVERLAY --from-file $LEGACY_FIXTURE --output-dir $H5_DIR/legacy --track exotic --quiet" | tee -a "$HOST_LOG"
  if ! out=$(python3 "$OVERLAY" --from-file "$LEGACY_FIXTURE" \
      --output-dir "$H5_DIR/legacy" --track exotic --quiet 2>>"$HOST_LOG"); then
    record "$HOST_LOG" "FAIL (H5.3): el fixture antiguo devolvio error"
    ok=1
  else
    record "$HOST_LOG" "$out"
    txt=$(parse_summary "$out" txt)
    overlay=$(parse_summary "$out" overlay)
    dash=$(parse_summary "$out" dashboard)
    if ! grep -q "Other " "$dash"; then
      record "$HOST_LOG" "FAIL (H5.3): el control no estandar no aparece como other"
      ok=1
    fi
    run_step "$HOST_LOG" python3 "$OVERLAY" --verify-artifacts "$txt" "$overlay" \
      --min-rows 100 --dashboard "$dash" || ok=1
  fi

  # 4) --no-dashboard: overlay intacto y resumen sin dashboard.
  echo "\$ python3 $OVERLAY --from-file $DEBUG_FIXTURE --output-dir $H5_DIR/nodash --track exotic --no-dashboard --quiet" | tee -a "$HOST_LOG"
  if ! out=$(python3 "$OVERLAY" --from-file "$DEBUG_FIXTURE" \
      --output-dir "$H5_DIR/nodash" --track exotic --no-dashboard --quiet 2>>"$HOST_LOG"); then
    record "$HOST_LOG" "FAIL (H5.4): --no-dashboard devolvio error"
    ok=1
  else
    record "$HOST_LOG" "$out"
    if ! printf '%s\n' "$out" | grep -q "dashboard=-"; then
      record "$HOST_LOG" "FAIL (H5.4): el resumen no da dashboard=-"
      ok=1
    fi
    if find "$H5_DIR/nodash" -maxdepth 1 -name '*-dashboard.svg' | grep -q .; then
      record "$HOST_LOG" "FAIL (H5.4): --no-dashboard escribio un dashboard"
      ok=1
    fi
  fi

  # 5) --raw: el raw conserva control; el .txt sigue filtrado.
  echo "\$ python3 $OVERLAY --from-file $DEBUG_FIXTURE --output-dir $H5_DIR/raw --track exotic --raw --no-dashboard --quiet" | tee -a "$HOST_LOG"
  if ! out=$(python3 "$OVERLAY" --from-file "$DEBUG_FIXTURE" \
      --output-dir "$H5_DIR/raw" --track exotic --raw --no-dashboard --quiet 2>>"$HOST_LOG"); then
    record "$HOST_LOG" "FAIL (H5.5): --raw devolvio error"
    ok=1
  else
    record "$HOST_LOG" "$out"
    txt=$(parse_summary "$out" txt)
    raw="${txt%.txt}-raw.txt"
    if [ ! -s "$raw" ]; then
      record "$HOST_LOG" "FAIL (H5.5): falta $raw"
      ok=1
    elif ! grep -q "target_linear_speed" "$raw"; then
      record "$HOST_LOG" "FAIL (H5.5): el raw no contiene control"
      ok=1
    fi
    if grep -q "target_linear_speed" "$txt"; then
      record "$HOST_LOG" "FAIL (H5.5): el .txt filtrado contiene control"
      ok=1
    fi
  fi

  return "$ok"
}

e2e_suite() {
  local ok=0
  local out txt overlay dash png split
  : > "$E2E_LOG"
  rm -rf "$ARTEFACTOS"
  mkdir -p "$ARTEFACTOS/default" "$ARTEFACTOS/split" "$ARTEFACTOS/nodash"

  # H4.1: default -> .txt + overlay + dashboard.
  echo "\$ python3 $OVERLAY --from-file $DEBUG_FIXTURE --output-dir $ARTEFACTOS/default --track exotic --quiet" | tee -a "$E2E_LOG"
  if ! out=$(python3 "$OVERLAY" --from-file "$DEBUG_FIXTURE" \
      --output-dir "$ARTEFACTOS/default" --track exotic --quiet 2>>"$E2E_LOG"); then
    record "$E2E_LOG" "FAIL (H4.1): la captura por defecto devolvio error"
    ok=1
  else
    record "$E2E_LOG" "$out"
    txt=$(parse_summary "$out" txt)
    overlay=$(parse_summary "$out" overlay)
    dash=$(parse_summary "$out" dashboard)
    if [ -z "$txt" ] || [ -z "$overlay" ] || [ -z "$dash" ] || [ "$dash" = "-" ]; then
      record "$E2E_LOG" "FAIL (H4.1): faltan txt/overlay/dashboard"
      ok=1
    else
      run_step "$E2E_LOG" python3 "$OVERLAY" --verify-artifacts "$txt" "$overlay" \
        --min-rows 100 --dashboard "$dash" || ok=1
    fi
  fi

  # H4.2: --split --png -> PNG combinado + 9 SVG de split (sin PNG por panel).
  echo "\$ python3 $OVERLAY --from-file $DEBUG_FIXTURE --output-dir $ARTEFACTOS/split --track exotic --split --png --quiet" | tee -a "$E2E_LOG"
  if ! out=$(python3 "$OVERLAY" --from-file "$DEBUG_FIXTURE" \
      --output-dir "$ARTEFACTOS/split" --track exotic --split --png --quiet 2>>"$E2E_LOG"); then
    record "$E2E_LOG" "FAIL (H4.2): la captura --split --png devolvio error"
    ok=1
  else
    record "$E2E_LOG" "$out"
    txt=$(parse_summary "$out" txt)
    overlay=$(parse_summary "$out" overlay)
    dash=$(parse_summary "$out" dashboard)
    png=$(parse_summary "$out" dashboard_png)
    split=$(parse_summary "$out" split)
    if [ -z "$split" ] || [ "$split" = "-" ] || [ -z "$png" ] || [ "$png" = "-" ]; then
      record "$E2E_LOG" "FAIL (H4.2): faltan dashboard_png/split"
      ok=1
    else
      local svg_count png_count
      svg_count=$(find "$split" -maxdepth 1 -name '*.svg' | wc -l | tr -d ' ')
      png_count=$(find "$split" -maxdepth 1 -name '*.png' | wc -l | tr -d ' ')
      if [ "$svg_count" -ne 9 ] || [ "$png_count" -ne 0 ]; then
        record "$E2E_LOG" "FAIL (H4.2): split svg=$svg_count png=$png_count; se esperaban 9 SVG (PNG por panel es opt-in con --png-split)"
        ok=1
      fi
      run_step "$E2E_LOG" python3 "$OVERLAY" --verify-artifacts "$txt" "$overlay" \
        --min-rows 100 --dashboard "$dash" --split-dir "$split" --png || ok=1
    fi
  fi

  # H4.3: --no-dashboard -> solo .txt + overlay.
  echo "\$ python3 $OVERLAY --from-file $DEBUG_FIXTURE --output-dir $ARTEFACTOS/nodash --track exotic --no-dashboard --quiet" | tee -a "$E2E_LOG"
  if ! out=$(python3 "$OVERLAY" --from-file "$DEBUG_FIXTURE" \
      --output-dir "$ARTEFACTOS/nodash" --track exotic --no-dashboard --quiet 2>>"$E2E_LOG"); then
    record "$E2E_LOG" "FAIL (H4.3): --no-dashboard devolvio error"
    ok=1
  else
    record "$E2E_LOG" "$out"
    txt=$(parse_summary "$out" txt)
    overlay=$(parse_summary "$out" overlay)
    if ! printf '%s\n' "$out" | grep -q "dashboard=-"; then
      record "$E2E_LOG" "FAIL (H4.3): el resumen no da dashboard=-"
      ok=1
    fi
    run_step "$E2E_LOG" python3 "$OVERLAY" --verify-artifacts "$txt" "$overlay" \
      --min-rows 100 || ok=1
  fi

  # H4.4: la suite histórica de overlays sigue verde en un temporal.
  local tmp
  tmp=$(mktemp -d)
  echo "\$ tools/verify_overlays.sh e2e $tmp/overlays $tmp/overlays/G" | tee -a "$E2E_LOG"
  if ! tools/verify_overlays.sh e2e "$tmp/overlays" "$tmp/overlays/G" 2>&1 | tee -a "$E2E_LOG"; then
    record "$E2E_LOG" "FAIL (H4.4): verify_overlays.sh e2e fallo"
    ok=1
  fi
  rm -rf "$tmp"

  if [ "$ok" -eq 0 ]; then
    record "$E2E_LOG" "VERIFY: PASS (e2e)"
    return 0
  fi
  record "$E2E_LOG" "VERIFY: FAIL (e2e)"
  return 1
}

rtmap_suite() {
  local ok=0
  local out txt overlay dash png split
  : > "$R4_LOG"
  rm -rf "$ARTEFACTOS"
  mkdir -p "$ARTEFACTOS/default" "$ARTEFACTOS/split"

  # R4.1: default con fixture RTMAP -> 12 paneles + verify condicional.
  echo "\$ python3 $OVERLAY --from-file $RTMAP_FIXTURE --output-dir $ARTEFACTOS/default --track exotic --quiet" | tee -a "$R4_LOG"
  if ! out=$(python3 "$OVERLAY" --from-file "$RTMAP_FIXTURE" \
      --output-dir "$ARTEFACTOS/default" --track exotic --quiet 2>>"$R4_LOG"); then
    record "$R4_LOG" "FAIL (R4.1): la captura RTMAP por defecto devolvio error"
    ok=1
  else
    record "$R4_LOG" "$out"
    txt=$(parse_summary "$out" txt)
    overlay=$(parse_summary "$out" overlay)
    dash=$(parse_summary "$out" dashboard)
    if [ -z "$txt" ] || [ -z "$overlay" ] || [ -z "$dash" ] || [ "$dash" = "-" ]; then
      record "$R4_LOG" "FAIL (R4.1): faltan txt/overlay/dashboard"
      ok=1
    else
      grep -q 'data-rtmap="valid"' "$dash" || {
        record "$R4_LOG" "FAIL (R4.1): falta data-rtmap=valid"
        ok=1
      }
      grep -q 'data-rtmap-points="120"' "$dash" || {
        record "$R4_LOG" "FAIL (R4.1): data-rtmap-points esperado 120"
        ok=1
      }
      grep -q 'data-rtmap-sectors="6"' "$dash" || {
        record "$R4_LOG" "FAIL (R4.1): data-rtmap-sectors esperado 6"
        ok=1
      }
      run_step "$R4_LOG" python3 "$OVERLAY" --verify-artifacts "$txt" "$overlay" \
        --min-rows 100 --dashboard "$dash" || ok=1
    fi
  fi

  # R4.2: --split --png -> PNG combinado + 12 SVG de split (3 rtmap-*); sin PNG por panel.
  echo "\$ python3 $OVERLAY --from-file $RTMAP_FIXTURE --output-dir $ARTEFACTOS/split --track exotic --split --png --quiet" | tee -a "$R4_LOG"
  if ! out=$(python3 "$OVERLAY" --from-file "$RTMAP_FIXTURE" \
      --output-dir "$ARTEFACTOS/split" --track exotic --split --png --quiet 2>>"$R4_LOG"); then
    record "$R4_LOG" "FAIL (R4.2): la captura RTMAP --split --png devolvio error"
    ok=1
  else
    record "$R4_LOG" "$out"
    txt=$(parse_summary "$out" txt)
    overlay=$(parse_summary "$out" overlay)
    dash=$(parse_summary "$out" dashboard)
    png=$(parse_summary "$out" dashboard_png)
    split=$(parse_summary "$out" split)
    if [ -z "$split" ] || [ "$split" = "-" ] || [ -z "$png" ] || [ "$png" = "-" ]; then
      record "$R4_LOG" "FAIL (R4.2): faltan dashboard_png/split"
      ok=1
    else
      local svg_count png_count
      svg_count=$(find "$split" -maxdepth 1 -name '*.svg' | wc -l | tr -d ' ')
      png_count=$(find "$split" -maxdepth 1 -name '*.png' | wc -l | tr -d ' ')
      if [ "$svg_count" -ne 12 ] || [ "$png_count" -ne 0 ]; then
        record "$R4_LOG" "FAIL (R4.2): split svg=$svg_count png=$png_count; se esperaban 12 SVG (PNG por panel es opt-in con --png-split)"
        ok=1
      fi
      for panel in rtmap-map rtmap-profile rtmap-sectors-table; do
        [ -s "$split/${panel}.svg" ] || {
          record "$R4_LOG" "FAIL (R4.2): falta panel $panel"
          ok=1
        }
      done
      run_step "$R4_LOG" python3 "$OVERLAY" --verify-artifacts "$txt" "$overlay" \
        --min-rows 100 --dashboard "$dash" --split-dir "$split" --png || ok=1
    fi
  fi

  if [ "$ok" -eq 0 ]; then
    record "$R4_LOG" "VERIFY: PASS (rtmap)"
    return 0
  fi
  record "$R4_LOG" "VERIFY: FAIL (rtmap)"
  return 1
}

status=0
if [ "$MODE" = "host" ] || [ "$MODE" = "all" ]; then
  host_suite || status=1
fi
if [ "$MODE" = "e2e" ] || [ "$MODE" = "all" ]; then
  e2e_suite || status=1
fi
if [ "$MODE" = "rtmap" ]; then
  rtmap_suite || status=1
fi

if [ "$status" -eq 0 ]; then
  if [ "$MODE" = "all" ]; then
    echo "VERIFY: PASS (all)"
  fi
  exit 0
fi
echo "VERIFY: FAIL ($MODE)" >&2
exit 1

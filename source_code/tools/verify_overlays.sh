#!/usr/bin/env bash
# Pruebas host/offline de track_overlays (F1d).
#
# Uso: tools/verify_overlays.sh [host|e2e|all] [EVIDENCIA [ARTEFACTOS]]
#   host  self-tests de las tools portadas + parser sobre el fixture
#   e2e   2 capturas (txt+overlay) para exotic/opr + plot temporal en mktemp
#   all   host y e2e
#
# Por defecto: EVIDENCIA=evidence/overlays/F1d y ARTEFACTOS=$EVIDENCIA/G11.
# F1c histórico: tools/verify_overlays.sh all evidence/overlays/F1c evidence/overlays/F1c/G7
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."

MODE="${1:-all}"
case "$MODE" in
  host|e2e|all) ;;
  *)
    echo "uso: tools/verify_overlays.sh [host|e2e|all] [EVIDENCIA [ARTEFACTOS]]" >&2
    exit 2
    ;;
esac

EVIDENCE="${2:-evidence/overlays/F1d}"
HOST_LOG="$EVIDENCE/host.txt"
E2E_LOG="$EVIDENCE/e2e.txt"
ARTEFACTOS="${3:-$EVIDENCE/G11}"
FIXTURE="tools/fixtures/overlay_stream.txt"
OVERLAY="tools/robotracer_overlay.py"
mkdir -p "$EVIDENCE"

run_step() {
  local log="$1"
  shift
  echo "\$ $*" | tee -a "$log"
  "$@" 2>&1 | tee -a "$log"
}

host_suite() {
  local ok=0
  : > "$HOST_LOG"
  run_step "$HOST_LOG" python3 "$OVERLAY" --self-test || ok=1
  run_step "$HOST_LOG" python3 tools/track_config.py --self-test || ok=1
  run_step "$HOST_LOG" python3 tools/track_import.py --self-test || ok=1
  run_step "$HOST_LOG" python3 tools/reconstruct_track_line.py --self-test || ok=1
  run_step "$HOST_LOG" python3 tools/plot_odometry_track.py --self-test || ok=1
  run_step "$HOST_LOG" python3 tools/compare_track_svg.py --self-test || ok=1
  run_step "$HOST_LOG" python3 tools/analyze_robotracer_map.py --self-test || ok=1
  run_step "$HOST_LOG" python3 tools/parse_odometry_log.py "$FIXTURE" --no-plot || ok=1
  if [ "$ok" -eq 0 ]; then
    echo "VERIFY: PASS (host)" | tee -a "$HOST_LOG"
    return 0
  fi
  echo "VERIFY: FAIL (host)" | tee -a "$HOST_LOG"
  return 1
}

capture_and_verify() {
  local name="$1"
  shift
  local out txt overlay plot
  if ! out=$(python3 "$OVERLAY" --from-file "$FIXTURE" --output-dir "$ARTEFACTOS" "$@" 2>>"$E2E_LOG"); then
    echo "FAIL ($name): la captura devolvio error" | tee -a "$E2E_LOG"
    return 1
  fi
  printf '%s\n' "$out" | tee -a "$E2E_LOG"
  txt=$(printf '%s\n' "$out" | sed -n 's/.*txt=\([^,]*\),overlay=.*/\1/p')
  overlay=$(printf '%s\n' "$out" | sed -n 's/.*overlay=\([^,]*\),plot=.*/\1/p')
  plot=$(printf '%s\n' "$out" | sed -n 's/.*plot=\([^[:space:]]*\).*/\1/p')
  if [ -z "$txt" ] || [ -z "$overlay" ]; then
    echo "FAIL ($name): el resumen no expone txt/overlay" | tee -a "$E2E_LOG"
    return 1
  fi
  if [ "$plot" != "-" ]; then
    echo "FAIL ($name): el plot no se pidio y el resumen da plot=$plot" | tee -a "$E2E_LOG"
    return 1
  fi
  local missing=0
  for path in "$txt" "$overlay"; do
    if [ ! -s "$path" ]; then
      echo "FAIL ($name): falta o esta vacio $path" | tee -a "$E2E_LOG"
      missing=1
    fi
  done
  [ "$missing" -eq 0 ] || return 1
  run_step "$E2E_LOG" python3 "$OVERLAY" --verify-artifacts "$txt" "$overlay" --min-rows 100
}

e2e_suite() {
  local ok=0
  : > "$E2E_LOG"
  rm -rf "$ARTEFACTOS"
  mkdir -p "$ARTEFACTOS"

  # Sin --track el defecto es exotic; por defecto solo txt+overlay.
  capture_and_verify "exotic (defecto)" --no-dashboard || ok=1
  # Pista opr explicita.
  capture_and_verify "opr" --track opr --no-dashboard || ok=1

  local txt_count svg_count plot_count
  txt_count=$(find "$ARTEFACTOS" -maxdepth 1 -name '*-*.txt' | wc -l)
  svg_count=$(find "$ARTEFACTOS" -maxdepth 1 -name '*-*.svg' | wc -l)
  plot_count=$(find "$ARTEFACTOS" -maxdepth 1 -name '*-plot.svg' | wc -l)
  echo "artefactos: txt=$txt_count svg=$svg_count plot=$plot_count" | tee -a "$E2E_LOG"
  if [ "$txt_count" -ne 2 ] || [ "$svg_count" -ne 2 ] || [ "$plot_count" -ne 0 ]; then
    echo "FAIL: se esperaban 2 .txt y 2 overlay, sin plot" | tee -a "$E2E_LOG"
    ok=1
  fi
  if ! find "$ARTEFACTOS" -maxdepth 1 -name 'exotic-*-overlay.svg' | grep -q .; then
    echo "FAIL: falta el overlay de exotic" | tee -a "$E2E_LOG"
    ok=1
  fi
  if ! find "$ARTEFACTOS" -maxdepth 1 -name 'opr-*-overlay.svg' | grep -q .; then
    echo "FAIL: falta el overlay de opr" | tee -a "$E2E_LOG"
    ok=1
  fi

  # --plot opt-in una vez, en un directorio temporal que se borra.
  local plot_dir plot_out plot_txt plot_overlay plot_file
  plot_dir=$(mktemp -d)
  if ! plot_out=$(python3 "$OVERLAY" --from-file "$FIXTURE" --output-dir "$plot_dir" \
      --track exotic --plot --no-dashboard 2>>"$E2E_LOG"); then
    echo "FAIL (plot): la captura con --plot devolvio error" | tee -a "$E2E_LOG"
    ok=1
  else
    printf '%s\n' "$plot_out" | tee -a "$E2E_LOG"
    plot_txt=$(printf '%s\n' "$plot_out" | sed -n 's/.*txt=\([^,]*\),overlay=.*/\1/p')
    plot_overlay=$(printf '%s\n' "$plot_out" | sed -n 's/.*overlay=\([^,]*\),plot=.*/\1/p')
    plot_file=$(printf '%s\n' "$plot_out" | sed -n 's/.*plot=\([^[:space:]]*\).*/\1/p')
    if [ -z "$plot_txt" ] || [ -z "$plot_overlay" ] || [ -z "$plot_file" ] \
       || [ "$plot_file" = "-" ] || [ ! -s "$plot_file" ]; then
      echo "FAIL (plot): faltan txt/overlay/plot con --plot" | tee -a "$E2E_LOG"
      ok=1
    else
      run_step "$E2E_LOG" python3 "$OVERLAY" --verify-artifacts \
        "$plot_txt" "$plot_overlay" --plot "$plot_file" --min-rows 100 || ok=1
    fi
  fi
  rm -rf "$plot_dir"

  # --plot con valor en captura -> error 2.
  local code=0
  python3 "$OVERLAY" --from-file "$FIXTURE" --plot foo.svg \
    > /dev/null 2>>"$E2E_LOG" || code=$?
  if [ "$code" -ne 2 ]; then
    echo "FAIL: --plot foo.svg debia salir 2 (salio $code)" | tee -a "$E2E_LOG"
    ok=1
  else
    echo "ok: --plot foo.svg -> error 2" | tee -a "$E2E_LOG"
  fi

  # --track y --svg son excluyentes y el error es de uso (2).
  code=0
  python3 "$OVERLAY" --from-file "$FIXTURE" --track exotic \
    --svg .work/features/track_overlays/tracks/robotracer-track-opr.svg \
    > /dev/null 2>>"$E2E_LOG" || code=$?
  if [ "$code" -ne 2 ]; then
    echo "FAIL: --track + --svg debia salir 2 (salio $code)" | tee -a "$E2E_LOG"
    ok=1
  else
    echo "ok: --track + --svg -> error 2" | tee -a "$E2E_LOG"
  fi

  # Baud no soportado -> error 2.
  code=0
  python3 "$OVERLAY" --from-file "$FIXTURE" --baud 12345 \
    > /dev/null 2>>"$E2E_LOG" || code=$?
  if [ "$code" -ne 2 ]; then
    echo "FAIL: --baud 12345 debia salir 2 (salio $code)" | tee -a "$E2E_LOG"
    ok=1
  else
    echo "ok: --baud 12345 -> error 2" | tee -a "$E2E_LOG"
  fi

  if [ "$ok" -eq 0 ]; then
    echo "VERIFY: PASS (e2e)" | tee -a "$E2E_LOG"
    return 0
  fi
  echo "VERIFY: FAIL (e2e)" | tee -a "$E2E_LOG"
  return 1
}

status=0
if [ "$MODE" = "host" ] || [ "$MODE" = "all" ]; then
  host_suite || status=1
fi
if [ "$MODE" = "e2e" ] || [ "$MODE" = "all" ]; then
  e2e_suite || status=1
fi

if [ "$status" -eq 0 ]; then
  if [ "$MODE" = "all" ]; then
    echo "VERIFY: PASS (all)"
  fi
  exit 0
fi
echo "VERIFY: FAIL ($MODE)" >&2
exit 1

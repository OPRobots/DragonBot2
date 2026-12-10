#!/usr/bin/env bash
# P3 — barrido de succión 0–20 % y curva (presión de succión, F3).
#
# Captura la demo 11 (0/5/10/15/20 %, 10 s por nivel) y genera:
#   capture.txt, summary.txt, MANIFEST.md, suction_curve.png, suction_curve.csv.
# No flashea ni toca el robot: el operador hace el power cycle y el menú.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
BENCH="${SCRIPT_DIR}/_pressure_bench.py"
PLOT="${PROJECT_ROOT}/tools/plot_suction_curve.py"
SCALE_PY="${SCRIPT_DIR}/_pressure_scale.py"

PORT="/dev/ttyACM0"
BAUD=115200
TIMEOUT=180
IDLE_TIMEOUT=60
OUTPUT="evidence/pressure/F3/P3"
DRY_RUN=0

usage() {
  cat <<EOF
Uso: tools/bench/P3.sh [opciones]

Captura y analiza el barrido F3 0–20 % con el robot físico. No flashea: compila
y flashea el build de F3 antes de lanzarlo.

Opciones:
  --dry-run          imprime los pasos físicos y comandos; no abre el puerto
  --port DEV         puerto serie (defecto: ${PORT})
  --baud N           baudios (defecto: ${BAUD})
  --timeout S        timeout de la captura (defecto: ${TIMEOUT})
  --idle-timeout S   parada por inactividad (defecto: ${IDLE_TIMEOUT})
  --output DIR       directorio de evidencia (defecto: ${OUTPUT})
  --scale            calcula P3-scale (báscula o pull) y delega en
                     _pressure_scale.py; ver `tools/bench/P3.sh --scale --help`
  -h, --help         esta ayuda

Salida: 0 PASS; 1 captura/assert fallido; 2 uso.
Evidencia: <output>/{capture.txt,summary.txt,MANIFEST.md,suction_curve.png,
suction_curve.csv,run.txt}.
EOF
}

print_dry_run() {
  # Heredoc entrecomillado: los backticks del texto no deben ejecutarse.
  cat <<'EOF'
P3 — F3: barrido de succión 0/5/10/15/20 % y curva

Build: BMP280 normal mode, osrs_p=x16, osrs_t=x2, IIR coef.4, divisor 50.
Modo debug 11 (`DEBUG_TYPE_PRESSURE_SWEEP`): 10 s por nivel (2 s de rampa
descartados + 8 s estables), sin superar 20 %. Al final del primer tramo 0 %
fija `P_demo0` y emite `BMP ZERO src=sweep`; cada nivel empieza con
`BMP STEP fan=N`; al terminar `BMP STEP END`, `BMP OFF` y ventilador a 0.
El modo queda inerte (no repite el barrido hasta salir y volver a entrar).

Pasos físicos:
  1. Compila y flashea el build de F3 (no lo hace este script):
       ./tools/gate.sh -t upload
  2. Robot sobre superficie plana y horizontal, falda montada, motores parados
     y ventilador sin consigna de carrera.
  3. Lanza tools/bench/P3.sh. Abre @PORT@ @ @BAUD@ 8N1 e imprime READY.
  4. Power cycle. Espera BMP INIT/CAL/CFG.
  5. Boot: sensors_calibration(false) espera MODE (src/sensors.c:187). Pulsa
     MODE >50 ms y <200 ms; si a los ~5 s vuelve a esperar MODE
     (src/sensors.c:390), repite el toque corto.
  6. CONFIG: mantén MODE >200 ms y suelta (src/menu_run.c:147-160;
     src/menu.c:25-29).
  7. DEBUG: un toque corto de MODE con valueConfig[1]=0 (src/menu_configs.c:98-112).
  8. Valor 11: 11 pulsos de rueda izquierda ~10 mm; LEDs A–E encendidos (el
     valor 10 usa el LED E fijo; el 11 enciende A–E como patrón distinto).
  9. SELECT corto (>50 ms): arranca el barrido. No toques el robot durante ~55 s.
     Secuencia esperada:
       BMP STEP fan=0
       ... muestras BMP t=... fan=0 ...
       BMP ZERO src=sweep ... (al final del tramo 0 %)
       BMP STEP fan=5 ... BMP STEP fan=10 ... BMP STEP fan=15 ... BMP STEP fan=20
       BMP STEP END
       BMP OFF
 10. SELECT corto para salir del modo 11 (el barrido ya terminó y el modo es
     inerte). La captura se cierra en `BMP OFF`.
 11. El script analiza y llama a tools/plot_suction_curve.py; escribe
     @OUTPUT@/{capture.txt,summary.txt,MANIFEST.md,suction_curve.png,suction_curve.csv}.

Criterio P3 (ROADMAP §5.9): niveles 0/5/10/15/20; monotonía
ΔP_(i+1) ≥ ΔP_i − max(1 Pa, 2σ_i); ΔP(20) ≥ ΔP(5); |mean ΔP(0)| ≤2 Pa y σ≤1 Pa;
coherencia mmH2O/g: 0 % absoluta ≤5 Pa y 5–20 % relativa ≤1 %; `BMP STEP
END`/`BMP OFF`; SPI ≤25 µs/update ≤60 µs.
P3-scale (báscula) queda pendiente y no se ejecuta aquí.

Comando de captura:
  python3 tools/bench/_pressure_bench.py --capture --port @PORT@ --baud @BAUD@ \
    --timeout @TIMEOUT@ --idle-timeout @IDLE@ --output @OUTPUT@ --capture-name capture.txt

Comando de análisis:
  python3 tools/bench/_pressure_bench.py --analyze --test P3 \
    --capture @OUTPUT@/capture.txt --output @OUTPUT@ --command "tools/bench/P3.sh"

Comando de curva:
  python3 tools/plot_suction_curve.py --capture @OUTPUT@/capture.txt --output-dir @OUTPUT@
EOF
}

# Modo P3-scale: quita --scale y delega el resto en el calculador.
scale_mode=0
scale_args=()
for arg in "$@"; do
  if [ "$arg" = "--scale" ] && [ "$scale_mode" -eq 0 ]; then
    scale_mode=1
  else
    scale_args+=("$arg")
  fi
done
if [ "$scale_mode" -eq 1 ]; then
  if [ ${#scale_args[@]} -gt 0 ]; then
    exec python3 "${SCALE_PY}" "${scale_args[@]}"
  fi
  exec python3 "${SCALE_PY}"
fi

while [ $# -gt 0 ]; do
  case "$1" in
    --dry-run)
      DRY_RUN=1
      shift
      ;;
    --port)
      [ $# -ge 2 ] || { echo "error: --port necesita valor" >&2; exit 2; }
      PORT="$2"
      shift 2
      ;;
    --baud)
      [ $# -ge 2 ] || { echo "error: --baud necesita valor" >&2; exit 2; }
      BAUD="$2"
      shift 2
      ;;
    --timeout)
      [ $# -ge 2 ] || { echo "error: --timeout necesita valor" >&2; exit 2; }
      TIMEOUT="$2"
      shift 2
      ;;
    --idle-timeout)
      [ $# -ge 2 ] || { echo "error: --idle-timeout necesita valor" >&2; exit 2; }
      IDLE_TIMEOUT="$2"
      shift 2
      ;;
    --output)
      [ $# -ge 2 ] || { echo "error: --output necesita valor" >&2; exit 2; }
      OUTPUT="$2"
      shift 2
      ;;
    -h | --help)
      usage
      exit 0
      ;;
    *)
      echo "error: opción desconocida: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

if [ "${DRY_RUN}" -eq 1 ]; then
  print_dry_run | sed -e "s|@PORT@|${PORT}|g" -e "s|@BAUD@|${BAUD}|g" \
    -e "s|@TIMEOUT@|${TIMEOUT}|g" -e "s|@IDLE@|${IDLE_TIMEOUT}|g" \
    -e "s|@OUTPUT@|${OUTPUT}|g"
  exit 0
fi

command -v python3 >/dev/null 2>&1 || { echo "error: falta python3" >&2; exit 2; }
command -v git >/dev/null 2>&1 || { echo "error: falta git" >&2; exit 2; }
cd "${PROJECT_ROOT}"

echo "P3: barrido 0–20 % → ${OUTPUT}/capture.txt"
echo "  Power cycle cuando aparezca READY; navega MODE corto → MODE largo →"
echo "  MODE corto → 11 pulsos de rueda → SELECT; espera BMP STEP END/BMP OFF."
if ! python3 "${BENCH}" --capture --port "${PORT}" --baud "${BAUD}" \
  --timeout "${TIMEOUT}" --idle-timeout "${IDLE_TIMEOUT}" \
  --output "${OUTPUT}" --capture-name capture.txt; then
  echo "P3: fallo de captura" >&2
  exit 1
fi

set +e
python3 "${BENCH}" --analyze --test P3 --capture "${OUTPUT}/capture.txt" \
  --output "${OUTPUT}" --command "tools/bench/P3.sh"
analysis_rc=$?
set -e

python3 "${PLOT}" --capture "${OUTPUT}/capture.txt" --output-dir "${OUTPUT}"
exit "${analysis_rc}"

#!/usr/bin/env bash
# Lógica común de los scripts de banco de presión (P1/P2/P3).
#
# No se ejecuta directamente: P1.sh (y P2/P3 en sus fases) fijan ID y salida por
# defecto y llaman a `bench_main`. No flashea, no toca el robot y no modifica
# firmware: solo captura por serie y analiza la evidencia.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
PY="${SCRIPT_DIR}/_pressure_bench.py"

DEFAULT_PORT="/dev/ttyACM0"
DEFAULT_BAUD=115200
DEFAULT_TIMEOUT=60
DEFAULT_IDLE_TIMEOUT=10

bench_usage() {
  local test_id="$1"
  local default_output="$2"
  cat <<EOF
Uso: tools/bench/${test_id}.sh [opciones]

Captura y analiza ${test_id} con el robot físico. No flashea ni modifica el
firmware; la compilación/flasheo los haces tú antes de lanzar la captura.

Opciones:
  --dry-run              imprime los pasos físicos y comandos; no abre el puerto
  --port DEV             puerto serie (defecto: ${DEFAULT_PORT})
  --baud N               baudios (defecto: ${DEFAULT_BAUD})
  --timeout S            timeout total de la captura (defecto: ${DEFAULT_TIMEOUT})
  --idle-timeout S       parada por inactividad (defecto: ${DEFAULT_IDLE_TIMEOUT})
  --output DIR           directorio de evidencia (defecto: ${default_output})
  -h, --help             esta ayuda

Salida: 0 PASS; 1 captura/assert fallido; 2 uso.
Evidencia: <output>/{capture.txt,summary.txt,run.txt,MANIFEST.md}.
EOF
}

require_tools() {
  command -v python3 >/dev/null 2>&1 || {
    echo "error: falta python3" >&2
    exit 2
  }
  command -v git >/dev/null 2>&1 || {
    echo "error: falta git" >&2
    exit 2
  }
}

print_dry_run() {
  local test_id="$1"
  local port="$2"
  local baud="$3"
  local timeout="$4"
  local idle="$5"
  local output="$6"
  cat <<EOF
${test_id} — BMP280 raw y timing (presión de succión, F1)

Config del build: normal mode, osrs_p=x16, osrs_t=x2, IIR coef.4, divisor 50
(20 Hz en el slot batería). La demo 9 deja 2 s el ventilador a 0 % y después lo
pone al 20 % (máximo probado por el usuario).

Pasos físicos:
  1. Compila y flashea el build de F1 (no lo hace este script):
       ./tools/gate.sh -t upload
  2. Robot sobre superficie plana y horizontal, falda montada, motores parados.
     El ventilador no debe recibir consigna de carrera.
  3. Lanza este script (sin --dry-run). Abre ${port} @ ${baud} 8N1 y espera a
     imprimir READY. No abras el puerto a mano.
  4. Al ver READY, haz power cycle del robot. Espera en serie:
       BMP INIT id=0x58 chip=BMP280
       BMP CAL ...
       BMP CFG mode=normal osrs_t=2 osrs_p=16 iir=4 read_hz=20 divider=50 ...
     Un id=0x60 es BME280: el firmware avisa con BMP WARN y continúa; otro id
     hace fallar el init y P1.
  5. Boot: tras el power cycle el firmware queda en sensors_calibration(false)
     esperando MODE (src/sensors.c:187). Pulsa MODE >50 ms y <200 ms y suelta;
     si a los ~5 s la comprobación vuelve a esperar MODE (src/sensors.c:390),
     repite el toque corto. Debes llegar al menú de carrera.
  6. CONFIG: mantén MODE >200 ms y suelta (src/menu_run.c:147-160);
     menu_handler() entra en MENU_CONFIG con modeConfig=CALIBRATION
     (src/menu.c:25-29). Un toque corto aquí NO entra en CONFIG.
  7. DEBUG: con valueConfig[1]=0, un toque corto de MODE (>50 y <200 ms) cambia
     modeConfig a DEBUG (src/menu_configs.c:98-112). Un solo toque; otro
     volvería a CALIBRATION.
  8. Valor 9: en CONFIG no hay botón UP; get_menu_up_btn() lo genera el encoder
     izquierdo al avanzar ~10 mm (src/buttons.c:27-33,
     src/menu_configs.c:119-121). Gira la rueda izquierda hacia delante y suelta,
     9 veces; se enciende INFO_LED_D (include/leds.h:23). El valor 10 vuelve a 0.
  9. SELECT corto (>50 ms) activa debug (src/debug.c:140-155): se imprime
     BMP DEMO t=... fan=0, el ventilador queda parado 2 s y luego pasa a fan=20
     durante 8 s. No toques el robot durante la captura.
  10. SELECT corto otra vez: BMP OFF y ventilador a 0 (src/debug.c:91-99). Con
      valueConfig a 0, un MODE largo vuelve a MENU_RUN.
  11. El script para al ver BMP OFF y escribe capture.txt, run.txt, summary.txt y
      MANIFEST.md en ${output}. Sale 0 solo si P1 PASS.

Nota: secuencia corregida por lectura de código; pendiente de validación física.
Los pulsos inyectados por OpenOCD no se usan como evidencia.

Criterio P1: |Δadc_p| = |media ON estable − media OFF| ≥ 5σ OFF y ≥ 20 counts,
sin dirección (raw↑ = P↓); la media ON descarta los primeros 2 s de rampa.
SPI ≤ 25 µs, update ≤ 60 µs y BMP OFF presente.

Comando de captura:
  python3 tools/bench/_pressure_bench.py --capture --port ${port} --baud ${baud} --timeout ${timeout} --idle-timeout ${idle} --output ${output}

Comando de análisis:
  python3 tools/bench/_pressure_bench.py --analyze --test ${test_id} --capture ${output}/capture.txt --output ${output} --command tools/bench/${test_id}.sh
EOF
}

bench_main() {
  local test_id="$1"
  local default_output="$2"
  shift 2

  local port="${DEFAULT_PORT}"
  local baud="${DEFAULT_BAUD}"
  local timeout="${DEFAULT_TIMEOUT}"
  local idle="${DEFAULT_IDLE_TIMEOUT}"
  local output="${default_output}"
  local dry_run=0

  while [ $# -gt 0 ]; do
    case "$1" in
      --dry-run)
        dry_run=1
        shift
        ;;
      --port)
        [ $# -ge 2 ] || {
          echo "error: --port necesita valor" >&2
          exit 2
        }
        port="$2"
        shift 2
        ;;
      --baud)
        [ $# -ge 2 ] || {
          echo "error: --baud necesita valor" >&2
          exit 2
        }
        baud="$2"
        shift 2
        ;;
      --timeout)
        [ $# -ge 2 ] || {
          echo "error: --timeout necesita valor" >&2
          exit 2
        }
        timeout="$2"
        shift 2
        ;;
      --idle-timeout)
        [ $# -ge 2 ] || {
          echo "error: --idle-timeout necesita valor" >&2
          exit 2
        }
        idle="$2"
        shift 2
        ;;
      --output)
        [ $# -ge 2 ] || {
          echo "error: --output necesita valor" >&2
          exit 2
        }
        output="$2"
        shift 2
        ;;
      -h | --help)
        bench_usage "${test_id}" "${default_output}"
        exit 0
        ;;
      *)
        echo "error: opción desconocida: $1" >&2
        bench_usage "${test_id}" "${default_output}" >&2
        exit 2
        ;;
    esac
  done

  if [ "${dry_run}" -eq 1 ]; then
    print_dry_run "${test_id}" "${port}" "${baud}" "${timeout}" "${idle}" "${output}"
    exit 0
  fi

  require_tools
  cd "${PROJECT_ROOT}"

  echo "${test_id}: capturando en ${port} @ ${baud} (timeout ${timeout}s, idle ${idle}s)"
  if ! python3 "${PY}" --capture \
    --port "${port}" --baud "${baud}" \
    --timeout "${timeout}" --idle-timeout "${idle}" \
    --output "${output}"; then
    echo "${test_id}: fallo de captura" >&2
    exit 1
  fi

  python3 "${PY}" --analyze --test "${test_id}" \
    --capture "${output}/capture.txt" --output "${output}" \
    --command "tools/bench/${test_id}.sh"
}

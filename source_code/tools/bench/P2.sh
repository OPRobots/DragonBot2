#!/usr/bin/env bash
# P2 — BMP280 baseline/cero, ΔP y unidades (presión de succión, F2).
#
# Dos pasadas en la misma ejecución:
#   A: cero de demo (`BMP ZERO src=demo`) + demo 0→20 %.
#   B: cero manual (valor 10, `BMP ZERO src=manual`) + cero de demo + demo.
#
# No flashea ni toca el robot: captura por serie y analiza. El operador hace el
# power cycle y la navegación de menú que imprime el script.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
PY="${SCRIPT_DIR}/_pressure_bench.py"

PORT="/dev/ttyACM0"
BAUD=115200
TIMEOUT=240
IDLE_TIMEOUT=60
OUTPUT="evidence/pressure/F2/P2"
COOLDOWN=0
DRY_RUN=0

usage() {
  cat <<EOF
Uso: tools/bench/P2.sh [opciones]

Dos pasadas de banco P2 (F2) con el robot físico. No flashea: compila y
flashea tú el build de F2 antes de lanzarlo. El script captura las dos pasadas
y escribe la evidencia en --output.

Opciones:
  --dry-run          imprime los pasos físicos y comandos; no abre el puerto
  --port DEV         puerto serie (defecto: ${PORT})
  --baud N           baudios (defecto: ${BAUD})
  --timeout S        timeout por pasada (defecto: ${TIMEOUT})
  --idle-timeout S   parada por inactividad (defecto: ${IDLE_TIMEOUT})
  --output DIR       directorio de evidencia (defecto: ${OUTPUT})
  --cooldown S       espera entre pasadas para que el BMP vuelva al equilibrio
                     térmico (defecto: ${COOLDOWN}; el ventilador de A enfría el
                     sensor y la deriva térmica puede superar 2 Pa)
  -h, --help         esta ayuda

Salida: 0 PASS; 1 captura/assert fallido; 2 uso.
Evidencia: <output>/{capture_auto.txt,capture_zero.txt,summary.txt,
MANIFEST.md,run_auto.txt,run_zero.txt}.
EOF
}

print_dry_run() {
  # Heredoc entrecomillado: el texto lleva backticks (`BMP DEMO`, `BMP ZERO`,
  # `BMP OFF`) que NO deben ejecutarse como sustitución de comandos.
  cat <<'EOF'
P2 — F2: cero de demo, cero manual, ΔP y unidades

Build: BMP280 normal mode, osrs_p=x16, osrs_t=x2, IIR coef.4, divisor 50
(20 Hz en el slot batería). Demo 9: 2 s a fan=0, al final `bmp280_zero()` +
`BMP ZERO src=demo`, 8 s a fan=20 y 0 % al salir. Modo 10: re-cero one-shot
con 1 s de ventilador parado; imprime `BMP ZERO src=manual`.

PASADA A — cero de demo
  1. Compila y flashea el build de F2 (no lo hace este script):
       ./tools/gate.sh -t upload
  2. Robot sobre superficie plana y horizontal, falda montada, motores parados
     y ventilador sin consigna de carrera. No uses el modo 10 en esta pasada.
  3. Lanza tools/bench/P2.sh. Abre @PORT@ @ @BAUD@ 8N1 e imprime READY.
  4. Power cycle. Espera BMP INIT/CAL/CFG. El baseline de arranque (500 ms +
     8 muestras) es informativo; la medida usa el cero de demo.
  5. Boot: sensors_calibration(false) espera MODE (src/sensors.c:187). Pulsa
     MODE >50 ms y <200 ms; si a los ~5 s vuelve a esperar MODE
     (src/sensors.c:390), repite el toque corto.
  6. CONFIG: mantén MODE >200 ms y suelta (src/menu_run.c:147-160;
     src/menu.c:25-29).
  7. DEBUG: un toque corto de MODE con valueConfig[1]=0 (src/menu_configs.c:98-112).
  8. Valor 9: gira la rueda izquierda ~10 mm hacia delante y suelta, 9 veces
     (get_menu_up_btn, src/buttons.c:27-33, src/menu_configs.c:119-124).
     Se enciende INFO_LED_D.
  9. SELECT corto (>50 ms): demo, `BMP DEMO fan=0`, 2 s parado; al final emite
     `BMP ZERO src=demo` (P_demo0 = última p_pa) y 8 s a fan=20. Cada línea
     BMP lleva t_c p_pa p_hpa dp_pa mmh2o g base adc_t adc_p fan.
 10. SELECT corto: `BMP OFF` y ventilador a 0. La captura de A termina.

PASADA B — cero manual + cero de demo
 10b. Entre A y B espera a que el BMP vuelva al equilibrio térmico. El
     ventilador de A enfría el sensor ~1-1,5 °C; usa --cooldown S (p. ej. 180)
     y no resetees durante la espera.
 11. El script abre de nuevo el puerto e imprime READY. Power cycle.
 12. Repite los pasos 5-7 (MODE corto de boot, MODE largo a CONFIG, MODE corto
     a DEBUG).
 13. Valor 10: 10 pulsos de rueda (INFO_LED_E). SELECT corto: modo cero,
     ventilador a 0, espera 1 s y ejecuta un único bmp280_zero(); imprime
     `BMP ZERO src=manual` (src/debug.c:169-187). El robot debe estar
     levantado o con la cavidad a presión ambiente.
 14. SELECT corto para salir del modo 10 (BMP OFF; no cierra la captura).
     Valor 9 y SELECT corto: demo 2 s `fan=0` (`BMP ZERO src=demo`) + 8 s
     `fan=20`. Coloca el robot plano antes de la demo.
 15. Durante los 8 s de fan=20 no toques el robot. SELECT corto al final:
     `BMP OFF` y la captura de B termina.
 16. El script analiza A y B y escribe @OUTPUT@/{summary.txt,MANIFEST.md}.

Criterio P2 (ROADMAP §5.8): A sin cero manual + B con `BMP ZERO`; en ambas
P_demo0 = última p_pa de los 2 s `fan=0`; |mean(P_demo0−p_pa)| ≤2 Pa y σ≤1 Pa;
ΔP_ON ≥5 Pa y >5σ OFF; deriva boot/manual→demo informativa; coherencia ≤1 %;
p_pa firmware vs Python ±0,5 Pa; SPI ≤25 µs y update ≤60 µs; `BMP OFF`.

Nota: el harness ignora el BMP OFF del modo cero y cierra en el BMP OFF de la
demo. La navegación de menú está validada por emulación en F1
(evidence/pressure/F1/runbook-check.txt).
EOF
}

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
    --cooldown)
      [ $# -ge 2 ] || { echo "error: --cooldown necesita valor" >&2; exit 2; }
      COOLDOWN="$2"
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
  print_dry_run | sed -e "s|@PORT@|${PORT}|g" -e "s|@BAUD@|${BAUD}|g" -e "s|@OUTPUT@|${OUTPUT}|g"
  exit 0
fi

command -v python3 >/dev/null 2>&1 || { echo "error: falta python3" >&2; exit 2; }
command -v git >/dev/null 2>&1 || { echo "error: falta git" >&2; exit 2; }
cd "${PROJECT_ROOT}"

echo "P2/A: cero de demo → ${OUTPUT}/capture_auto.txt"
echo "  Power cycle cuando aparezca READY; tras el boot navega MODE corto →"
echo "  MODE largo → MODE corto → 9 pulsos de rueda → SELECT (demo) → SELECT."
if ! python3 "${PY}" --capture --port "${PORT}" --baud "${BAUD}" \
  --timeout "${TIMEOUT}" --idle-timeout "${IDLE_TIMEOUT}" \
  --output "${OUTPUT}" --capture-name capture_auto.txt; then
  echo "P2: fallo de captura en la pasada A" >&2
  exit 1
fi

if [ "${COOLDOWN}" -gt 0 ]; then
  echo "P2: cooldown ${COOLDOWN}s para que el BMP vuelva al equilibrio térmico"
  echo "    (el ventilador de la pasada A enfría el sensor; sin esto, ΔP OFF"
  echo "    puede superar 2 Pa por deriva térmica). No resetees durante la espera."
  sleep "${COOLDOWN}"
fi

echo "P2/B: cero manual + cero de demo → ${OUTPUT}/capture_zero.txt"
echo "  Power cycle cuando aparezca READY; navega MODE corto → MODE largo →"
echo "  MODE corto → 10 pulsos de rueda → SELECT (BMP ZERO manual) → SELECT →"
echo "  9 pulsos de rueda → SELECT (demo, BMP ZERO src=demo) → SELECT."
if ! python3 "${PY}" --capture --port "${PORT}" --baud "${BAUD}" \
  --timeout "${TIMEOUT}" --idle-timeout "${IDLE_TIMEOUT}" \
  --output "${OUTPUT}" --capture-name capture_zero.txt; then
  echo "P2: fallo de captura en la pasada B" >&2
  exit 1
fi

COMMAND="tools/bench/P2.sh"
if [ "${COOLDOWN}" -gt 0 ]; then
  COMMAND="tools/bench/P2.sh --cooldown ${COOLDOWN}"
fi
python3 "${PY}" --analyze --test P2 \
  --capture-auto "${OUTPUT}/capture_auto.txt" \
  --capture-zero "${OUTPUT}/capture_zero.txt" \
  --output "${OUTPUT}" --command "${COMMAND}"

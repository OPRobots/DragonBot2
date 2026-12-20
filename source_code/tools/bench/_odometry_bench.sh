#!/usr/bin/env bash
# Lógica común de los wrappers de banco B1–B3/A1 (odometry-reliability F1).
#
# No se ejecuta directamente: B1.sh..B3.sh/A1.sh fijan ID, salida por defecto y
# llaman a `odometry_bench_main`. No modifica include/config.h ni firmware.
set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$PROJECT_ROOT"

# Etiqueta de fase y nota opcional que pueden fijar los wrappers.
BENCH_PHASE="${ODOMETRY_BENCH_PHASE:-F1}"
BENCH_NOTE="${ODOMETRY_BENCH_NOTE:-}"

OVERLAY="tools/robotracer_overlay.py"
TRACK="exotic"
BAUD=115200
DEFAULT_PORT="/dev/ttyACM0"
DEFAULT_TIMEOUT=300
DEFAULT_IDLE_TIMEOUT=10
DEFAULT_FIRMWARE=".pio/build/custom_STM32F405RGT6/firmware.elf"
EXPECTED_WHEEL_SCALE_X100=6949
EXPECTED_WHEEL_SEP_X100=12564

bench_usage() {
  local test_id="$1"
  local default_out="$2"
  local script_name="${ODOMETRY_BENCH_USAGE_SCRIPT:-${test_id}.sh}"
  cat <<EOF
Uso: tools/bench/${script_name} [opciones]

Captura real (${TRACK}) con perfil debug y metadatos de vuelta; valida
# dump,begin/# map,begin/# dump,end, calibración, voltajes y escribe
fidelity.json, rtmap.json, run.txt y MANIFEST.md. No modifica firmware.

Opciones:
  --dry-run               imprime pasos físicos y comandos; no abre el puerto
  --from-file PATH        reanaliza un raw existente (sin puerto ni firmware)
  --port DEV              puerto serie (defecto: ${DEFAULT_PORT})
  --output DIR            directorio de evidencia (defecto: ${default_out})
  --timeout S             timeout total de captura (defecto: ${DEFAULT_TIMEOUT})
  --idle-timeout S        parada por inactividad (defecto: ${DEFAULT_IDLE_TIMEOUT})
  --firmware PATH         firmware flasheado para MD5 (defecto: ${DEFAULT_FIRMWARE})
  --start-mark TEXT       marca física de START (defecto: env ODOMETRY_START_MARK
                          o "same-physical-mark")
  -h, --help              esta ayuda

Captura live: exige LOG_DEBUG_ENABLED=1 en include/config.h:69 (sin editar el
fichero) y firmware existente para MD5. Salida: 0 PASS; 1 fallo; 2 uso/config.
EOF
}

config_value() {
  local name="$1"
  sed -n "s/^[[:space:]]*#define[[:space:]]*${name}[[:space:]]*\\([0-9][0-9.]*\\).*/\\1/p" include/config.h | head -n 1
}

require_tools() {
  command -v python3 >/dev/null 2>&1 || { echo "error: falta python3" >&2; exit 2; }
  command -v git >/dev/null 2>&1 || { echo "error: falta git" >&2; exit 2; }
  command -v md5sum >/dev/null 2>&1 || { echo "error: falta md5sum" >&2; exit 2; }
}

capture_command() {
  local port="$1" timeout="$2" idle="$3" output="$4"
  printf 'python3 %s --port %s --baud %s --track %s --raw --no-dashboard --timeout %s --idle-timeout %s --output-dir %s' \
    "$OVERLAY" "$port" "$BAUD" "$TRACK" "$timeout" "$idle" "$output"
}

from_file_command() {
  local raw="$1" output="$2"
  printf 'python3 tools/track_fidelity.py %s --json %s/fidelity.json && python3 tools/compare_rtmap_svg.py %s --json %s/rtmap.json' \
    "$raw" "$output" "$raw" "$output"
}

print_dry_run() {
  local test_id="$1" port="$2" output="$3" timeout="$4" idle="$5" firmware="$6" config="$7" start_mark="$8"
  local note=""
  if [ -n "$BENCH_NOTE" ]; then note="Nota: ${BENCH_NOTE}"; fi
  cat <<EOF
${test_id} — captura real ${TRACK} (odometry-reliability ${BENCH_PHASE})

Config actual: LOG_DEBUG_ENABLED=${config} (se exige 1 para capturar; cambio local
y temporal revertido a 0 antes del gate, no se commitea)
Puerto: ${port} @ ${BAUD} 8N1 (src/setup.c:58-67)
Firmware para MD5: ${firmware}
Salida: ${output}
Timeout: ${timeout}s · idle: ${idle}s · start_mark: ${start_mark}
Calibración esperada: wheel_scale_x100=${EXPECTED_WHEEL_SCALE_X100} · wheel_sep_x100=${EXPECTED_WHEEL_SEP_X100}
${note}

Pasos físicos:
  1. Compila/flashea con LOG_DEBUG_ENABLED=1 en include/config.h:69 y anota el
     MD5 del firmware; no cambies pista, calibración ni firmware durante la
     campaña. Una vuelta por LiPo cargado, misma marca física de START.
  2. Power cycle del robot con la pista alimentada; déjalo fuera de la línea
     hasta que la captura esté escuchando.
  3. Lanza este script sin --dry-run: abre el puerto, espera "# dump,begin" y
     guarda raw/txt/overlay. No abras el puerto a mano.
  4. Boot: sensors_calibration(false) espera MODE (src/main.c:30,
     src/sensors.c:193-207); pulsa MODE >50 ms y suelta para entrar al menú RUN.
  5. Navega el menú RUN real: MODE corto (<200 ms) cicla modos (src/menu_run.c:144-161);
     en MODE_SPEED deja value 0 = SPEED_EXPLORE (2000 mm/s, fan 20 %;
     include/menu_run.h:12-19, src/kinematics.c:23-36, src/menu_run.c:229-231) iluminando INFO_LED_1;
     en MODE_RUN_ALGORITHM deja value 1 = RUN_ROBOTRACER (INFO_LED_E,
     include/menu_run.h:36-40, src/menu_run.c:113-131,245-247). El encoder izquierdo avanza/retrocede 10 mm
     por pulso para subir/bajar valor (src/buttons.c:27-33).
  6. En MODE_RACE, sube value a 1 con el encoder izquierdo: queda armado
     valueRun[MODE_RACE]=1 / menu_run_can_start() (src/menu_run.c:207-212,221-223)
     y el encoder queda bloqueado con value=1 (src/buttons.c:28). El RGB no es
     fijo: con value=1 depende de line_position (magenta (50,0,50) si |pos|<50,
     rojo si >=50, azul si <=-50; src/menu_run.c:60-69). Coloca el robot en la
     misma marca física de START y dispara RC5 START (src/rc5.c:81-85):
     robotracer_start hace la espera de salida y busca la marca derecha de
     START (src/robotracer.c:113-144).
  7. Completa la vuelta START→END; robotracer_start_map resetea odometría y
     vacía SRAM al detectar START (src/robotracer.c:62-76) y end_map cierra END
     (src/robotracer.c:78-86). Tras END avanza 250 mm, para y guarda mapa:
     RGB amarillo y verde si rt_map_save OK (src/robotracer.c:105-110,172-185).
  8. Con la captura escuchando, dispara DEBUG_SRAM: MODE >200 ms en RUN entra a
     CONFIG (src/menu_run.c:147-160, src/menu.c:23-29); MODE corto con value 0
     pasa CALIBRATION→DEBUG (src/menu_configs.c:103-120); encoder izquierdo
     +10 mm hasta value 1 = DEBUG_SRAM (INFO_LED_1, src/menu_configs.c:58-68,
     include/debug.h:19); pulsa SELECT >50 ms (src/buttons.c:9-24,42-44) y
     debug_from_config imprime "# dump,begin", "# map,begin", bloques, RTMAP y
     "# dump,end" (src/debug.c:287-311; LED verde al volcar).
  9. Si no llega "# dump,end" o el script falla, conserva la captura y repite
     desde el power cycle; sin MANIFEST.md el resultado es pending/blocked,
     nunca pass.

Comando de captura:
  $(capture_command "$port" "$timeout" "$idle" "$output")

Validación posterior:
  python3 tools/track_fidelity.py <raw> --json ${output}/fidelity.json
  python3 tools/compare_rtmap_svg.py <raw> --json ${output}/rtmap.json
  (más comprobación de metadatos, calibración ${EXPECTED_WHEEL_SCALE_X100}/${EXPECTED_WHEEL_SEP_X100}, voltajes y MD5)
EOF
}

print_from_file_dry_run() {
  local test_id="$1" raw="$2" output="$3" start_mark="$4"
  local note=""
  if [ -n "$BENCH_NOTE" ]; then note="Nota: ${BENCH_NOTE}"; fi
  cat <<EOF
${test_id} — reanálisis offline de raw existente (${TRACK}) [${BENCH_PHASE}]

Fuente: ${raw}
Salida: ${output}
start_mark: ${start_mark}
Calibración esperada: wheel_scale_x100=${EXPECTED_WHEEL_SCALE_X100} · wheel_sep_x100=${EXPECTED_WHEEL_SEP_X100}
${note}
No abre el puerto, no exige LOG_DEBUG_ENABLED=1 ni firmware.

Pasos:
  1. Valida # dump,begin/# map,begin/# dump,end, log_debug=1, dropped=0,
     ventana START→END sin huecos, calibración ${EXPECTED_WHEEL_SCALE_X100}/${EXPECTED_WHEEL_SEP_X100}
     (o fallback anotado) y voltajes del bloque control_debug/arranque.
  2. Ejecuta track_fidelity.py y compare_rtmap_svg.py; guarda fidelity.json,
     rtmap.json, metadata.json, run.txt y MANIFEST.md.
  3. Calcula raw_md5; firmware_md5 queda n/a (from-file).

Comando de análisis:
  $(from_file_command "$raw" "$output")
EOF
}

print_a1_dry_run() {
  local output="$1" start_mark="$2"
  cat <<EOF
A1 — agregado y diagnóstico del baseline (odometry-reliability F1)

Salida: ${output} (hermanos B1/B2/B3 en $(dirname "$output"))
start_mark: ${start_mark}
No abre el puerto ni modifica firmware.

Pasos:
  1. Lee los raw de B1/B2/B3 (misma vuelta, mismo binario/MD5 y marca START).
  2. Registra track_consistency.py SIN --assert como dato/diagnóstico
     (los umbrales 50/80/150 quedan solo para C1/F3).
  3. Exige coherencia de firmware_md5, start_mark, calibración y capturas
     B1–B3 válidas; reanaliza fidelidad y RTMAP por vuelta; agrega
     metrics.json y coherence.json.
  4. Exige F1/DIAGNOSIS.md completo (escala, rumbo, bias, slip, cuantización/dt,
     RTMAP, Q1 y Q2); escribe run.txt y MANIFEST.md.
  5. Si el agregado falla, deja MANIFEST.md FAIL materializado (no aborta antes).

Sin robot/pista o sin B1–B3 completos, A1 queda pending/blocked (nunca pass).
EOF
}

validate_metadata() {
  local raw="$1" output="$2" fidelity="$3" start_mark="$4" firmware_md5="${5:-}"
  python3 - "$raw" "$output/metadata.json" "$fidelity" "$EXPECTED_WHEEL_SCALE_X100" "$EXPECTED_WHEEL_SEP_X100" "$start_mark" "$firmware_md5" <<'PY'
import json
import re
import sys
from pathlib import Path

sys.path.insert(0, "tools")
import debug_log
import parse_odometry_log

raw = Path(sys.argv[1])
out = Path(sys.argv[2])
fidelity_path = Path(sys.argv[3])
expected_scale = int(sys.argv[4])
expected_sep = int(sys.argv[5])
start_mark = sys.argv[6]
firmware_md5 = sys.argv[7] if len(sys.argv) > 7 else ""
failures = []
checks = {}

meta = parse_odometry_log.read_capture_meta(raw)
log = debug_log.parse_file(raw)
dump = meta.get("dump_begin", {})
map_begin = meta.get("map_begin", {})
dump_end = meta.get("dump_end", {})
def add(name, condition, detail):
    checks[name] = bool(condition)
    if not condition:
        failures.append(f"{name}: {detail}")


add("dump_begin", bool(dump), "falta # dump,begin")
add("dump_end", bool(meta.get("has_dump_end")), "falta # dump,end")
add("dump_end_format", dump_end.get("format") == "1" and dump_end.get("source") == "debug_sram", str(dump_end))
log_debug = dump.get("log_debug")
add("log_debug", log_debug == "1", f"log_debug={log_debug}")
dropped = dump.get("dropped")
add("dropped_zero", dropped == "0", f"dropped={dropped}")
flush_ok = dump.get("flush_ok")
add("flush_ok", flush_ok == "1", f"flush_ok={flush_ok}")
blocks = log.blocks
ekf_blocks = [block for block in blocks if block.kind == "ekf_input"]
ekf_samples = max((block.samples() for block in ekf_blocks), default=0)
add("blocks_present", bool(blocks), f"blocks={len(blocks)}")
add(
    "odometry_debug_block",
    any(block.kind == "odometry_debug" and block.samples() >= 2 for block in blocks),
    "falta bloque odometry_debug con muestras",
)
add("map_valid", map_begin.get("valid") == "1", f"map_begin valid={map_begin.get('valid')}")
try:
    start_distance = int(map_begin.get("start_distance_mm"))
    end_distance = int(map_begin.get("end_distance_mm"))
    add("map_distances", end_distance > start_distance, f"{start_distance}->{end_distance}")
except (TypeError, ValueError):
    start_distance = None
    end_distance = None
    add("map_distances", False, f"start/end invalidos: {map_begin}")

fidelity = {}
if fidelity_path.exists():
    try:
        fidelity = json.loads(fidelity_path.read_text(encoding="utf-8"))
    except ValueError as error:
        failures.append(f"fidelity.json: {error}")
else:
    failures.append("falta fidelity.json")
window = fidelity.get("window", {})
add("window", window.get("used", 0) >= 2, f"used={window.get('used')}")
add("window_gaps", window.get("gaps", 1) == 0, f"gaps={window.get('gaps')}")
add("window_end_source", window.get("end_source") == "map_end_pose", f"end_source={window.get('end_source')}")

# D21: coherencia frame/offset sin doble correccion (metadatos vs tools).
map_frame = str(map_begin.get("frame", "") or "")
try:
    map_start_x = float(map_begin.get("start_x_mm"))
    map_start_y = float(map_begin.get("start_y_mm", "0"))
except (TypeError, ValueError):
    map_start_x = None
    map_start_y = None
fidelity_offset = fidelity.get("start_anchor_offset_mm")
fidelity_source = fidelity.get("start_anchor_offset_source")
new_frame = map_frame == "start_mark" or (
    map_start_x is not None
    and map_start_y is not None
    and abs(map_start_x + 47.0) <= 0.5
    and abs(map_start_y) <= 0.5
)
if new_frame:
    add(
        "map_start_pose_neg47",
        map_start_x is not None
        and map_start_y is not None
        and abs(map_start_x + 47.0) <= 0.5
        and abs(map_start_y) <= 0.5,
        f"start_x_mm={map_begin.get('start_x_mm')} start_y_mm={map_begin.get('start_y_mm')}",
    )
    add(
        "start_offset_zero",
        fidelity_offset is not None
        and abs(float(fidelity_offset)) < 1e-9
        and str(fidelity_source or "").startswith("metadata:"),
        f"offset={fidelity_offset} source={fidelity_source}",
    )
else:
    add(
        "start_offset_47",
        fidelity_offset is not None
        and abs(float(fidelity_offset) - 47.0) < 1e-9
        and fidelity_source == "legacy_default",
        f"offset={fidelity_offset} source={fidelity_source}",
    )

scale_raw = dump.get("wheel_scale_x100")
sep_raw = dump.get("wheel_sep_x100")
if scale_raw is None or sep_raw is None:
    config_text = Path("include/config.h").read_text(encoding="utf-8")
    def macro(name, default):
        match = re.search(rf"^#define\s+{name}\s+([0-9.]+)", config_text, re.M)
        return float(match.group(1)) if match else default
    wheel_scale = int(round(macro("MICROMETERS_PER_TICK", 69.490) * 100))
    wheel_sep = int(round(macro("WHEELS_SEPARATION", 125.640) * 100))
    cal_source = "fallback_flags"
else:
    wheel_scale = int(scale_raw)
    wheel_sep = int(sep_raw)
    cal_source = "dump"
add("wheel_scale", wheel_scale == expected_scale, f"{wheel_scale} != {expected_scale}")
add("wheel_sep", wheel_sep == expected_sep, f"{wheel_sep} != {expected_sep}")
if cal_source == "fallback_flags":
    checks["calibration_source_note"] = True
try:
    map_scale = int(map_begin.get("wheel_scale_centi"))
    map_sep = int(map_begin.get("wheel_separation_centi"))
except (TypeError, ValueError):
    map_scale = None
    map_sep = None
add(
    "map_wheel_scale",
    map_scale == expected_scale,
    f"map,begin wheel_scale_centi={map_begin.get('wheel_scale_centi')} != {expected_scale}",
)
add(
    "map_wheel_sep",
    map_sep == expected_sep,
    f"map,begin wheel_separation_centi={map_begin.get('wheel_separation_centi')} != {expected_sep}",
)
rtmap_header = log.rtmap.header if log.rtmap.header_present else {}
add(
    "rtmap_wheel_scale",
    log.rtmap.header_present and rtmap_header.get("wheel_scale_x100") == expected_scale,
    f"RTMAP wheel_scale_x100={rtmap_header.get('wheel_scale_x100')} != {expected_scale}",
)
add(
    "rtmap_wheel_sep",
    log.rtmap.header_present and rtmap_header.get("wheel_sep_x100") == expected_sep,
    f"RTMAP wheel_sep_x100={rtmap_header.get('wheel_sep_x100')} != {expected_sep}",
)

battery_start = None
battery_end = None
control = log.select(debug_log.CONTROL_FAMILY)
if control is not None and control.kind == "control_debug" and "battery_voltage" in control.data:
    values = control.data["battery_voltage"]
    if values:
        battery_start = values[0]
        battery_end = values[-1]
battery_source = "control_debug" if battery_start is not None else None
if battery_start is None:
    match = re.search(r"Battery voltage:\s*([0-9.]+)\s*V", raw.read_text(encoding="utf-8", errors="replace"))
    if match:
        battery_start = float(match.group(1))
        battery_end = battery_start
        battery_source = "boot"
add("battery", battery_start is not None, "sin battery_voltage ni arranque")

rtmap = log.rtmap
payload = {
    "raw": str(raw),
    "ok": not failures,
    "failures": failures,
    "checks": checks,
    "start_mark": start_mark,
    "firmware_md5": firmware_md5,
    "log_debug": int(log_debug) if log_debug is not None else None,
    "dropped": int(dropped) if dropped is not None else None,
    "flush_ok": int(dump.get("flush_ok", 0)) if dump.get("flush_ok") is not None else None,
    "blocks": len(blocks),
    "ekf_input_block": ekf_samples >= 2,
    "ekf_input_samples": ekf_samples,
    "start_distance_mm": start_distance,
    "end_distance_mm": end_distance,
    "start_frame": map_frame or "legacy",
    "map_start_x_mm": map_begin.get("start_x_mm"),
    "map_start_y_mm": map_begin.get("start_y_mm"),
    "start_anchor_offset_mm": fidelity_offset,
    "start_anchor_offset_source": fidelity_source,
    "wheel_scale_x100": wheel_scale,
    "wheel_sep_x100": wheel_sep,
    "calibration_source": cal_source,
    "battery_start_v": battery_start,
    "battery_end_v": battery_end,
    "battery_source": battery_source,
    "rtmap_valid": bool(rtmap.valid),
    "rtmap_points": len(rtmap.points),
    "rtmap_sectors": len(rtmap.sectors),
    "window": window,
    "fidelity": fidelity,
}
out.parent.mkdir(parents=True, exist_ok=True)
out.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
for failure in failures:
    print(f"metadata FAIL: {failure}")
if not failures:
    print(
        f"metadata: PASS log_debug={payload['log_debug']} dropped={payload['dropped']} "
        f"ekf_input={payload['ekf_input_block']} ({payload['ekf_input_samples']}) "
        f"wheel_scale_x100={wheel_scale} wheel_sep_x100={wheel_sep} "
        f"calibration_source={cal_source} battery={battery_start}..{battery_end}"
    )
sys.exit(0 if not failures else 1)
PY
}

meta_get() {
  local file="$1" expr="$2"
  python3 -c 'import json,sys; d=json.load(open(sys.argv[1])); v=eval(sys.argv[2], {"__builtins__": {}}, {"d": d}); print("" if v is None else v)' "$file" "$expr"
}

write_manifest() {
  local out="$1" test_id="$2" commit="$3" result="$4" raw="$5" firmware_md5="$6" raw_md5="$7" meta_file="$8" fixture_cmd="$9"
  local log_debug wheel_scale wheel_sep cal_src bstart bend start_mark rvalid rpoints rsectors ekf_input ekf_samples
  local note_block=""
  local start_frame map_start_x map_start_y start_offset_mm start_offset_src
  log_debug="$(meta_get "$meta_file" 'd.get("log_debug")')"
  ekf_input="$(meta_get "$meta_file" 'd.get("ekf_input_block")')"
  ekf_samples="$(meta_get "$meta_file" 'd.get("ekf_input_samples")')"
  wheel_scale="$(meta_get "$meta_file" 'd.get("wheel_scale_x100")')"
  wheel_sep="$(meta_get "$meta_file" 'd.get("wheel_sep_x100")')"
  cal_src="$(meta_get "$meta_file" 'd.get("calibration_source")')"
  bstart="$(meta_get "$meta_file" 'd.get("battery_start_v")')"
  bend="$(meta_get "$meta_file" 'd.get("battery_end_v")')"
  start_mark="$(meta_get "$meta_file" 'd.get("start_mark")')"
  rvalid="$(meta_get "$meta_file" 'd.get("rtmap_valid")')"
  rpoints="$(meta_get "$meta_file" 'd.get("rtmap_points")')"
  rsectors="$(meta_get "$meta_file" 'd.get("rtmap_sectors")')"
  start_frame="$(meta_get "$meta_file" 'd.get("start_frame", "legacy")')"
  map_start_x="$(meta_get "$meta_file" 'd.get("map_start_x_mm")')"
  map_start_y="$(meta_get "$meta_file" 'd.get("map_start_y_mm")')"
  start_offset_mm="$(meta_get "$meta_file" 'd.get("start_anchor_offset_mm")')"
  start_offset_src="$(meta_get "$meta_file" 'd.get("start_anchor_offset_source")')"
  if [ -n "$BENCH_NOTE" ]; then
    note_block="
## Nota de fase

${BENCH_NOTE}"
  fi
  local failures script_name
  script_name="${ODOMETRY_BENCH_USAGE_SCRIPT:-${test_id}.sh}"
  failures="$(python3 -c 'import json,sys; print("; ".join(json.load(open(sys.argv[1])).get("failures", [])))' "$meta_file")"
  cat > "${out}/MANIFEST.md" <<EOF
# MANIFEST — odometry-reliability ${BENCH_PHASE} — ${test_id} (${TRACK})

> Captura/análisis de \`tools/bench/${script_name}\`.
> Commit: \`${commit}\` · Fecha: $(date -Iseconds)
> Resultado: **${result}**

| Test | Comando | Commit | MD5 | Resultado | Ficheros |
|---|---|---|---|---|---|
| ${test_id} | \`${fixture_cmd}\` | \`${commit}\` | fw=\`${firmware_md5}\` raw=\`${raw_md5}\` | ${result}; log_debug=${log_debug}; calibration=${wheel_scale}/${wheel_sep} (${cal_src}); RTMAP valid=${rvalid} (${rpoints} pts, ${rsectors} sectores) | \`$(basename "$raw")\` \`fidelity.json\` \`rtmap.json\` \`metadata.json\` \`run.txt\` |

## Metadatos

- firmware_md5: \`${firmware_md5}\`
- raw_md5: \`${raw_md5}\`
- log_debug: \`${log_debug}\`
- ekf_input_block: \`${ekf_input}\` (\`${ekf_samples}\` muestras)
- wheel_scale_x100: \`${wheel_scale}\`
- wheel_sep_x100: \`${wheel_sep}\`
- wheel_sep_x100_expected: \`${EXPECTED_WHEEL_SEP_X100}\`
- calibration_source: \`${cal_src}\`
- battery_start_v: \`${bstart}\`
- battery_end_v: \`${bend}\`
- start_mark: \`${start_mark}\`
- start_frame: \`${start_frame}\`; map_start_x_mm: \`${map_start_x}\`; map_start_y_mm: \`${map_start_y}\`
- start_anchor_offset_mm: \`${start_offset_mm}\` (source: \`${start_offset_src}\`; D21 evita doble correction)
- rtmap_valid: \`${rvalid}\`; points: \`${rpoints}\`; sectors: \`${rsectors}\`

## Fallos

${failures:-ninguno}
${note_block}

Sin este MANIFEST.md el resultado es pending/blocked, nunca pass. Una vuelta
por LiPo, misma marca física de START, firmware congelado con MD5 y
\`LOG_DEBUG_ENABLED=0\` restaurado antes del gate.
EOF
}

run_aggregate_a1() {
  local output="$1" start_mark="$2"
  local parent
  parent="$(dirname "$output")"
  local raws=()
  local id dir raw
  for id in B1 B2 B3; do
    dir="${parent}/${id}"
    raw="$(find "$dir" -maxdepth 1 -name '*-raw.txt' -type f 2>/dev/null | sort | tail -n 1 || true)"
    if [ -z "$raw" ]; then
      echo "error: falta raw en ${dir} para A1 (ejecuta B1–B3 primero)" >&2
      exit 2
    fi
    raws+=("$raw")
  done
  mkdir -p "$output"
  local run_log="${output}/run.txt"
  local commit
  commit="$(git rev-parse --short HEAD 2>/dev/null || echo '-')"
  local diagnosis_path="${parent}/DIAGNOSIS.md"
  {
    echo "# A1 — agregado baseline (odometry-reliability F1)"
    echo "# fecha: $(date -Iseconds)"
    echo "# commit: ${commit}"
    echo "# start_mark: ${start_mark}"
    echo "\$ python3 tools/track_consistency.py ${raws[*]} --json ${output}/consistency.json"
    echo "# criterio A1: coherencia PASS + capturas B1–B3 validas + DIAGNOSIS.md completo; consistencia sin --assert como dato (50/80/150 solo C1/F3)"
  } > "$run_log"

  local coherence_log="${output}/coherence.json"
  local coherence_rc=0 coherence_out
  set +e
  coherence_out="$(python3 - "$parent" "$coherence_log" "$start_mark" <<'CROSS_PY' 2>&1
import json
import re
import sys
from pathlib import Path

parent = Path(sys.argv[1])
out = Path(sys.argv[2])
a1_start_mark = sys.argv[3]
failures = []
warnings = []
runs = {}
for name in ("B1", "B2", "B3"):
    directory = parent / name
    metadata_path = directory / "metadata.json"
    manifest_path = directory / "MANIFEST.md"
    data = {}
    capture_ok = False
    if metadata_path.exists():
        try:
            data = json.loads(metadata_path.read_text(encoding="utf-8"))
        except ValueError as error:
            failures.append(f"{name}: metadata.json invalido: {error}")
        else:
            capture_ok = bool(data.get("ok")) and not data.get("failures")
            if not capture_ok:
                detail = "; ".join(str(item) for item in data.get("failures", [])) or "ok=false"
                failures.append(f"{name}: captura no valida ({detail})")
    else:
        failures.append(f"{name}: falta metadata.json")
    if not manifest_path.exists():
        failures.append(f"{name}: falta MANIFEST.md")
    firmware = data.get("firmware_md5")
    if not firmware and manifest_path.exists():
        match = re.search(
            r"-\s*firmware_md5:\s*`([^`]*)`",
            manifest_path.read_text(encoding="utf-8", errors="replace"),
        )
        if match:
            firmware = match.group(1).strip()
    start_mark = data.get("start_mark")
    wheel_scale = data.get("wheel_scale_x100")
    wheel_sep = data.get("wheel_sep_x100")
    runs[name] = {
        "capture_ok": capture_ok,
        "firmware_md5": firmware,
        "start_mark": start_mark,
        "wheel_scale_x100": wheel_scale,
        "wheel_sep_x100": wheel_sep,
        "calibration_source": data.get("calibration_source"),
    }
    for key, value in (
        ("firmware_md5", firmware),
        ("start_mark", start_mark),
        ("wheel_scale_x100", wheel_scale),
        ("wheel_sep_x100", wheel_sep),
    ):
        if value in (None, ""):
            failures.append(f"{name}: falta {key}")


def require_equal(key, label):
    values = [runs[name][key] for name in ("B1", "B2", "B3")]
    if any(value in (None, "") for value in values):
        failures.append(f"{label}: faltan valores entre B1-B3")
        return None
    if all(str(value).lower() in {"n/a", "-", "none"} for value in values):
        warnings.append(f"{label} no disponible en B1-B3 (from-file sin firmware)")
        return "n/a"
    if len({str(value) for value in values}) != 1:
        failures.append(
            f"{label} difiere entre B1-B3: "
            + ", ".join(f"{name}={runs[name][key]}" for name in ("B1", "B2", "B3"))
        )
        return None
    return values[0]


firmware_md5 = require_equal("firmware_md5", "firmware_md5")
start_mark = require_equal("start_mark", "start_mark")
wheel_scale = require_equal("wheel_scale_x100", "wheel_scale_x100")
wheel_sep = require_equal("wheel_sep_x100", "wheel_sep_x100")
if start_mark not in (None, "") and a1_start_mark and start_mark != a1_start_mark:
    warnings.append(
        f"start_mark de A1 ({a1_start_mark}) difiere del de B1-B3 ({start_mark})"
    )
captures_valid = all(runs[name].get("capture_ok", False) for name in ("B1", "B2", "B3"))
payload = {
    "ok": not failures,
    "captures_valid": captures_valid,
    "failures": failures,
    "warnings": warnings,
    "firmware_md5": firmware_md5,
    "start_mark": start_mark,
    "wheel_scale_x100": wheel_scale,
    "wheel_sep_x100": wheel_sep,
    "runs": runs,
}
out.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
if failures:
    for failure in failures:
        print(f"coherence FAIL: {failure}")
    sys.exit(1)
for warning in warnings:
    print(f"coherence WARN: {warning}")
print(
    f"coherence: PASS firmware_md5={firmware_md5} start_mark={start_mark} "
    f"calibration={wheel_scale}/{wheel_sep} captures_valid={captures_valid}"
)
CROSS_PY
)"
  coherence_rc=$?
  set -e
  {
    echo "\$ python3 A1 coherence B1-B3 (incluye capturas validas)"
    printf '%s\n' "$coherence_out"
    echo "## coherence rc=${coherence_rc}"
  } >> "$run_log"

  local consistency_rc=0 consistency_out
  set +e
  consistency_out="$(python3 tools/track_consistency.py "${raws[@]}" --json "${output}/consistency.json" 2>&1)"
  consistency_rc=$?
  set -e
  printf '%s\n' "$consistency_out" >> "$run_log"
  echo "## consistency rc=${consistency_rc} (sin --assert; datos en consistency.json)" >> "$run_log"

  local analysis_rc=0
  for idx in 0 1 2; do
    raw="${raws[$idx]}"
    python3 tools/track_fidelity.py "$raw" --json "${output}/B$((idx + 1))_fidelity.json" >> "$run_log" 2>&1 || analysis_rc=1
    python3 tools/compare_rtmap_svg.py "$raw" --json "${output}/B$((idx + 1))_rtmap.json" >> "$run_log" 2>&1 || analysis_rc=1
  done

  local agg_rc=0
  set +e
  python3 - "$output" "$analysis_rc" "$consistency_rc" "$start_mark" "$coherence_log" "$diagnosis_path" <<'PY'
import json
import sys
from pathlib import Path

out = Path(sys.argv[1])
analysis_rc = int(sys.argv[2])
consistency_rc = int(sys.argv[3])
start_mark = sys.argv[4]
coherence_path = Path(sys.argv[5])
diagnosis_path = Path(sys.argv[6])
metrics = {
    "start_mark": start_mark,
    "runs": {},
    "consistency": None,
    "coherence": None,
    "diagnosis": None,
    "analysis_rc": analysis_rc,
    "consistency_rc": consistency_rc,
    "captures_valid": False,
    "failures": [],
}
coherence = None
if coherence_path.exists():
    coherence = json.loads(coherence_path.read_text(encoding="utf-8"))
    metrics["coherence"] = coherence
    metrics["captures_valid"] = bool(coherence.get("captures_valid", False))
    metrics["failures"].extend(coherence.get("failures", []))
    if coherence.get("start_mark"):
        metrics["start_mark"] = coherence["start_mark"]
else:
    metrics["failures"].append("falta coherence.json")
for index in range(1, 4):
    fid = out / f"B{index}_fidelity.json"
    rt = out / f"B{index}_rtmap.json"
    metrics["runs"][f"B{index}"] = {
        "fidelity": json.loads(fid.read_text(encoding="utf-8")) if fid.exists() else None,
        "rtmap": json.loads(rt.read_text(encoding="utf-8")) if rt.exists() else None,
    }
    if not fid.exists() or not rt.exists():
        metrics["failures"].append(f"B{index}: faltan JSON de reanalisis")
cons = out / "consistency.json"
metrics["consistency"] = json.loads(cons.read_text(encoding="utf-8")) if cons.exists() else None
if metrics["consistency"] is None:
    metrics["failures"].append("falta consistency.json")

missing_diagnosis = []
if not diagnosis_path.is_file():
    missing_diagnosis.append("falta F1/DIAGNOSIS.md")
else:
    text = diagnosis_path.read_text(encoding="utf-8", errors="replace")
    lower = text.lower()
    for label, key in (
        ("escala", "escala"),
        ("rumbo", "rumbo"),
        ("bias", "bias"),
        ("slip", "slip"),
        ("cuantizacion/dt", "cuantizaci"),
        ("rtmap", "rtmap"),
        ("q1", "q1"),
        ("q2", "q2"),
    ):
        if key not in lower:
            missing_diagnosis.append(f"falta {label}")
    placeholders = (
        "- escala:",
        "- rumbo total / winding:",
        "- bias de giro:",
        "- slip:",
        "- cuantización / dt / arranque-parada:",
        "- cierres rtmap:",
        "- decisión q1",
        "- decisión q2",
    )
    for line in text.splitlines():
        stripped = line.strip().lower()
        if any(stripped.startswith(prefix) and stripped.endswith(":") for prefix in placeholders):
            missing_diagnosis.append(f"placeholder: {line.strip()[:48]}")
metrics["diagnosis"] = {
    "path": str(diagnosis_path),
    "complete": not missing_diagnosis,
    "missing": missing_diagnosis,
}
if missing_diagnosis:
    metrics["failures"].extend(f"diagnosis: {item}" for item in missing_diagnosis)

consistency_generated = metrics["consistency"] is not None and consistency_rc == 0
metrics["ok"] = (
    analysis_rc == 0
    and consistency_generated
    and coherence is not None
    and bool(coherence.get("ok"))
    and bool(metrics["captures_valid"])
    and not missing_diagnosis
)
if analysis_rc != 0:
    metrics["failures"].append(f"reanalisis rc={analysis_rc}")
if consistency_rc != 0:
    metrics["failures"].append(f"consistency rc={consistency_rc}")
(out / "metrics.json").write_text(json.dumps(metrics, indent=2, sort_keys=True) + "\n", encoding="utf-8")

lines = [
    "# DIAGNOSIS — baseline exotic (F1) [resumen generado por A1]",
    "",
    f"- start_mark: `{metrics['start_mark']}`",
    f"- coherence pass: `{bool(coherence and coherence.get('ok'))}`",
    f"- captures B1-B3 valid: `{metrics['captures_valid']}`",
    f"- diagnosis complete: `{metrics['diagnosis']['complete']}`",
    f"- consistency pass (dato, no criterio F1): `{bool(metrics['consistency'] and metrics['consistency'].get('pass'))}`",
    f"- consistency generated: `{consistency_generated}`",
    "",
    "| Vuelta | scale | error_end_line_mm | error_end_pose_mm | winding_deg | marks | pose_resid_mean | line_resid_mean |",
    "|---|---|---|---|---|---|---|---|",
]
for name in ("B1", "B2", "B3"):
    item = metrics["runs"].get(name, {}).get("fidelity") or {}
    line = item.get("line", {})
    pose = item.get("pose", {})
    heading = item.get("heading", {})
    marks = item.get("marks", {})
    lines.append(
        f"| {name} | {line.get('scale')} | {line.get('error_end_line_mm')} | "
        f"{line.get('error_end_pose_frame_mm')} | {heading.get('total_heading_deg')} | "
        f"{marks.get('matched')}/{marks.get('expected')} | {pose.get('pose_residual_mean_mm')} | "
        f"{line.get('line_residual_mean_mm')} |"
    )
if coherence:
    lines += [
        "",
        f"- coherence firmware_md5={coherence.get('firmware_md5')} "
        f"start_mark={coherence.get('start_mark')} "
        f"calibration={coherence.get('wheel_scale_x100')}/{coherence.get('wheel_sep_x100')}",
    ]
    for failure in coherence.get("failures", []):
        lines.append(f"- coherence FAIL: {failure}")
    for warning in coherence.get("warnings", []):
        lines.append(f"- coherence WARN: {warning}")
if metrics["consistency"]:
    worst = metrics["consistency"].get("worst", {})
    lines += [
        "",
        f"- consistency worst: rms={worst.get('rms_mm')} p95={worst.get('p95_mm')} max={worst.get('max_mm')} mm (dato; umbrales 50/80/150 solo C1/F3)",
    ]
lines += [
    "",
    f"- diagnosis_ok={metrics['diagnosis']['complete']} missing={missing_diagnosis}",
]
(out / "DIAGNOSIS.md").write_text("\n".join(lines), encoding="utf-8")
print(f"A1: {'PASS' if metrics['ok'] else 'FAIL'} metrics={out / 'metrics.json'}")
sys.exit(0 if metrics["ok"] else 1)
PY
  agg_rc=$?
  set -e
  local result="PASS"
  if [ "$agg_rc" -ne 0 ] || [ "$analysis_rc" -ne 0 ] || [ "$coherence_rc" -ne 0 ] || [ "$consistency_rc" -ne 0 ]; then
    result="FAIL"
  fi
  cat > "${output}/MANIFEST.md" <<EOF
# MANIFEST — odometry-reliability F1 — A1 (agregado)

> Agregado de B1–B3 con \`tools/bench/A1.sh\`.
> Commit: \`${commit}\` · Fecha: $(date -Iseconds)
> Resultado: **${result}**

| Test | Comando | Commit | MD5 | Resultado | Ficheros |
|---|---|---|---|---|---|
| A1 | \`python3 tools/track_consistency.py ${raws[*]} --json ${output}/consistency.json\` | \`${commit}\` | \`-\` | ${result}; coherence rc=${coherence_rc} analysis rc=${analysis_rc} consistency rc=${consistency_rc} (sin --assert) | \`metrics.json\` \`coherence.json\` \`consistency.json\` \`DIAGNOSIS.md\` \`run.txt\` |

Criterio F1: PASS con coherencia PASS, capturas B1–B3 válidas y \`DIAGNOSIS.md\`
completo; la consistencia se registra como dato sin \`--assert\` (los umbrales
50/80/150 quedan solo para C1/F3). Sin manifest válido es pending/blocked,
nunca pass.
EOF
  if [ "$result" != "PASS" ]; then
    echo "FAIL (A1): coherence rc=${coherence_rc} analysis rc=${analysis_rc} consistency rc=${consistency_rc} aggregate rc=${agg_rc}" >&2
    exit 1
  fi
  echo "PASS (A1): ${output}"
  exit 0
}

odometry_bench_selftest() {
  local tmp
  tmp="$(mktemp -d)"
  local id
  for id in B1 B2 B3; do
    mkdir -p "$tmp/${id}"
    : > "$tmp/${id}/fake-raw.txt"
    printf '{"ok": false, "failures": ["fake capture invalida"], "firmware_md5": "x", "start_mark": "same-physical-mark", "wheel_scale_x100": 6949, "wheel_sep_x100": 12564}\n' > "$tmp/${id}/metadata.json"
    printf '# MANIFEST fake\n- firmware_md5: `x`\n' > "$tmp/${id}/MANIFEST.md"
  done
  local rc=0
  set +e
  ( cd "$PROJECT_ROOT" && bash tools/bench/A1.sh --output "$tmp/A1" --start-mark same-physical-mark >/dev/null 2>&1 )
  rc=$?
  set -e
  if [ "$rc" -eq 0 ]; then
    echo "odometry_bench self-test: FAIL (A1 debia fallar con capturas invalidas)"
    rm -rf "$tmp"
    return 1
  fi
  if [ ! -s "$tmp/A1/MANIFEST.md" ] || ! grep -q 'Resultado: \*\*FAIL\*\*' "$tmp/A1/MANIFEST.md"; then
    echo "odometry_bench self-test: FAIL (A1 no materializo MANIFEST FAIL)"
    rm -rf "$tmp"
    return 1
  fi
  if ! grep -q -- 'tools/track_consistency.py .*--json' "$tmp/A1/run.txt" || grep -q -- 'tools/track_consistency.py .*--assert' "$tmp/A1/run.txt"; then
    echo "odometry_bench self-test: FAIL (A1 no debe ejecutar track_consistency --assert)"
    rm -rf "$tmp"
    return 1
  fi
  if ! grep -q 'captura no valida' "$tmp/A1/coherence.json"; then
    echo "odometry_bench self-test: FAIL (coherence no detecto captura invalida)"
    rm -rf "$tmp"
    return 1
  fi

  # D21: rama nueva (frame=start_mark/start_x=-47 -> offset 0, sin doble correccion)
  cat > "$tmp/d21-raw.txt" <<'FIXTURE'
# dump,begin,format=1,source=debug_sram,log_debug=1,records=2,dropped=0,flush_ok=1,wheel_scale_x100=6949,wheel_sep_x100=12564
# map,begin,format=1,source=robotracer,valid=1,frame=start_mark,start_distance_mm=100,end_distance_mm=900,start_x_mm=-47.00,start_y_mm=0.00,start_theta_deg=0.00,end_x_mm=753.00,end_y_mm=10.00,wheel_scale_centi=6949,wheel_separation_centi=12564
t,pwm_left,pwm_right,battery_voltage
0,0,0,16.8
1,0,0,16.7
t,left_mm,right_mm,encoder_omega,pos_x,pos_y,angle
0,0,0,0,-47,0,0
1,10,10,0,-37,0,0
# RTMAP valid=1 gen=1 interval_mm=10 samples=2 sectors=0 length_mm=0 heading_mrad=0 wheel_scale_x100=6949 wheel_sep_x100=12564 flags=0x0001
# dump,end,format=1,source=debug_sram
FIXTURE
  printf '{"window":{"used":2,"gaps":0,"end_source":"map_end_pose"},"start_anchor_offset_mm":0.0,"start_anchor_offset_source":"metadata:frame=start_mark"}\n' > "$tmp/d21-fidelity.json"
  mkdir -p "$tmp/d21-out"
  rc=0
  set +e
  d21_out="$(validate_metadata "$tmp/d21-raw.txt" "$tmp/d21-out" "$tmp/d21-fidelity.json" same-physical-mark "" 2>&1)"
  rc=$?
  set -e
  if [ "$rc" -ne 0 ] || ! grep -q 'metadata: PASS' <<< "$d21_out"; then
    echo "odometry_bench self-test: FAIL (fixture D21 no valida metadata: ${d21_out})"
    rm -rf "$tmp"
    return 1
  fi
  if ! python3 - "$tmp/d21-out/metadata.json" <<'PY'
import json
import sys

data = json.load(open(sys.argv[1], encoding="utf-8"))
checks = data.get("checks", {})
if checks.get("map_start_pose_neg47") is not True or checks.get("start_offset_zero") is not True:
    raise SystemExit(f"checks D21 incompletos: {checks}")
if "start_offset_47" in checks:
    raise SystemExit(f"rama legacy no debe evaluarse con frame=start_mark: {checks}")
if data.get("start_frame") != "start_mark" or data.get("start_anchor_offset_source") != "metadata:frame=start_mark":
    raise SystemExit(f"frame/offset D21 inesperado: {data}")
PY
  then
    echo "odometry_bench self-test: FAIL (checks map_start_pose_neg47/start_offset_zero)"
    rm -rf "$tmp"
    return 1
  fi

  # D21: rama legacy sintetica (sin frame=start_mark, start_x=0 -> offset 47)
  cat > "$tmp/legacy-raw.txt" <<'FIXTURE'
# dump,begin,format=1,source=debug_sram,log_debug=1,records=2,dropped=0,flush_ok=1,wheel_scale_x100=6949,wheel_sep_x100=12564
# map,begin,format=1,source=robotracer,valid=1,start_distance_mm=100,end_distance_mm=900,start_x_mm=0,start_y_mm=0,end_x_mm=800,end_y_mm=10,wheel_scale_centi=6949,wheel_separation_centi=12564
t,pwm_left,pwm_right,battery_voltage
0,0,0,16.8
1,0,0,16.7
t,left_mm,right_mm,encoder_omega,pos_x,pos_y,angle
0,0,0,0,0,0,0
1,10,10,0,10,0,0
# RTMAP valid=1 gen=1 interval_mm=10 samples=2 sectors=0 length_mm=0 heading_mrad=0 wheel_scale_x100=6949 wheel_sep_x100=12564 flags=0x0001
# dump,end,format=1,source=debug_sram
FIXTURE
  printf '{"window":{"used":2,"gaps":0,"end_source":"map_end_pose"},"start_anchor_offset_mm":47.0,"start_anchor_offset_source":"legacy_default"}\n' > "$tmp/legacy-fidelity.json"
  mkdir -p "$tmp/legacy-out"
  rc=0
  set +e
  legacy_out="$(validate_metadata "$tmp/legacy-raw.txt" "$tmp/legacy-out" "$tmp/legacy-fidelity.json" same-physical-mark "" 2>&1)"
  rc=$?
  set -e
  if [ "$rc" -ne 0 ] || ! grep -q 'metadata: PASS' <<< "$legacy_out"; then
    echo "odometry_bench self-test: FAIL (fixture legacy no valida metadata: ${legacy_out})"
    rm -rf "$tmp"
    return 1
  fi
  if ! python3 - "$tmp/legacy-out/metadata.json" <<'PY'
import json
import sys

data = json.load(open(sys.argv[1], encoding="utf-8"))
checks = data.get("checks", {})
if checks.get("start_offset_47") is not True:
    raise SystemExit(f"legacy debe resolver offset 47: {checks}")
if "map_start_pose_neg47" in checks or "start_offset_zero" in checks:
    raise SystemExit(f"legacy no debe evaluar rama D21 nueva: {checks}")
if data.get("start_frame") != "legacy" or data.get("start_anchor_offset_mm") != 47.0:
    raise SystemExit(f"frame/offset legacy inesperado: {data}")
PY
  then
    echo "odometry_bench self-test: FAIL (check start_offset_47 en legacy)"
    rm -rf "$tmp"
    return 1
  fi

  rm -rf "$tmp"
  echo "odometry_bench self-test: PASS (A1 FAIL materializa MANIFEST; coherence valida capturas; consistencia sin --assert; D21 metadata frame=start_mark/offset 0 y legacy 47)"
  return 0
}

if [ "${BASH_SOURCE[0]}" = "$0" ]; then
  case "${1:-}" in
    --self-test) odometry_bench_selftest ;;
    *)
      echo "uso: tools/bench/_odometry_bench.sh --self-test (se carga desde B1.sh..A1.sh)" >&2
      exit 2
      ;;
  esac
fi

odometry_bench_main() {
  local test_id="$1"
  local default_out="$2"
  shift 2

  local port="${DEFAULT_PORT}"
  local output="${default_out}"
  local timeout="${DEFAULT_TIMEOUT}"
  local idle="${DEFAULT_IDLE_TIMEOUT}"
  local firmware="${DEFAULT_FIRMWARE}"
  local dry_run=0
  local from_file=""
  local start_mark="${ODOMETRY_START_MARK:-same-physical-mark}"

  while [ "$#" -gt 0 ]; do
    case "$1" in
      --dry-run) dry_run=1; shift ;;
      --from-file) from_file="${2:?falta valor para --from-file}"; shift 2 ;;
      --port) port="${2:?falta valor para --port}"; shift 2 ;;
      --output) output="${2:?falta valor para --output}"; shift 2 ;;
      --timeout) timeout="${2:?falta valor para --timeout}"; shift 2 ;;
      --idle-timeout) idle="${2:?falta valor para --idle-timeout}"; shift 2 ;;
      --firmware) firmware="${2:?falta valor para --firmware}"; shift 2 ;;
      --start-mark) start_mark="${2:?falta valor para --start-mark}"; shift 2 ;;
      -h|--help) bench_usage "$test_id" "$default_out"; exit 0 ;;
      *) echo "error: opción desconocida: $1" >&2; bench_usage "$test_id" "$default_out" >&2; exit 2 ;;
    esac
  done

  if ! [[ "$timeout" =~ ^[0-9]+$ ]] || [ "$timeout" -le 0 ]; then
    echo "error: --timeout debe ser entero > 0" >&2; exit 2
  fi
  if ! [[ "$idle" =~ ^[0-9]+$ ]] || [ "$idle" -le 0 ]; then
    echo "error: --idle-timeout debe ser entero > 0" >&2; exit 2
  fi
  if [ -n "$from_file" ] && [ ! -f "$from_file" ]; then
    echo "error: no existe --from-file: ${from_file}" >&2; exit 2
  fi

  if [ "$test_id" = "A1" ]; then
    if [ "$dry_run" -eq 1 ]; then
      print_a1_dry_run "$output" "$start_mark"
      exit 0
    fi
    run_aggregate_a1 "$output" "$start_mark"
  fi

  local config
  config="$(config_value LOG_DEBUG_ENABLED)"
  [ -n "$config" ] || config="?"
  if [ "$dry_run" -eq 1 ]; then
    if [ -n "$from_file" ]; then
      print_from_file_dry_run "$test_id" "$from_file" "$output" "$start_mark"
    else
      print_dry_run "$test_id" "$port" "$output" "$timeout" "$idle" "$firmware" "$config" "$start_mark"
    fi
    exit 0
  fi

  require_tools
  mkdir -p "$output"
  local run_log="${output}/run.txt"
  local commit
  commit="$(git rev-parse --short HEAD 2>/dev/null || echo '-')"
  local initial_git_status
  initial_git_status="$(git status --short 2>/dev/null || true)"
  local -a failures=()
  local raw="" firmware_md5="n/a" raw_md5=""

  if [ -n "$from_file" ]; then
    raw="$from_file"
    {
      echo "# ${test_id} — odometry-reliability ${BENCH_PHASE} (from-file)"
      echo "# fecha: $(date -Iseconds)"
      echo "# commit: ${commit}"
      echo "# start_mark: ${start_mark}"
      echo "# fuente: ${raw}"
      if [ -n "$BENCH_NOTE" ]; then echo "# nota: ${BENCH_NOTE}"; fi
    } > "$run_log"
  else
    if [ "$config" != "1" ]; then
      cat >&2 <<EOF
error: LOG_DEBUG_ENABLED=${config} en include/config.h:69.
Edita temporalmente a 1 (perfil debug), ejecuta ${test_id} y revierte a 0
antes del gate. Este script no modifica firmware.
EOF
      exit 2
    fi
    if [ ! -f "$firmware" ]; then
      echo "error: no existe el firmware para MD5: ${firmware} (usa --firmware PATH)" >&2
      exit 2
    fi
    firmware_md5="$(md5sum "$firmware" | awk '{print $1}')"
    {
      echo "# ${test_id} — odometry-reliability ${BENCH_PHASE} (${TRACK})"
      echo "# fecha: $(date -Iseconds)"
      echo "# commit: ${commit}"
      echo "# firmware: ${firmware}"
      echo "# firmware_md5: ${firmware_md5}"
      echo "# config: LOG_DEBUG_ENABLED=${config}"
      echo "# start_mark: ${start_mark}"
      if [ -n "$BENCH_NOTE" ]; then echo "# nota: ${BENCH_NOTE}"; fi
      echo "\$ $(capture_command "$port" "$timeout" "$idle" "$output")"
    } > "$run_log"
    local stdout_file stderr_file rc stderr_fifo_dir stderr_fifo tee_pid
    stdout_file="$(mktemp)"
    stderr_file="$(mktemp)"
    stderr_fifo_dir="$(mktemp -d)"
    stderr_fifo="${stderr_fifo_dir}/stderr"
    mkfifo "$stderr_fifo"
    tee "$stderr_file" >&2 < "$stderr_fifo" &
    tee_pid=$!
    set +e
    python3 "$OVERLAY" --port "$port" --baud "$BAUD" --track "$TRACK" \
      --raw --no-dashboard --timeout "$timeout" --idle-timeout "$idle" \
      --output-dir "$output" >"$stdout_file" 2>"$stderr_fifo"
    rc=$?
    set -e
    wait "$tee_pid" || true
    rm -rf "$stderr_fifo_dir"
    local stdout stderr txt stop
    stdout="$(cat "$stdout_file")"
    stderr="$(cat "$stderr_file")"
    rm -f "$stdout_file" "$stderr_file"
    {
      echo "## stdout"
      printf '%s\n' "$stdout"
      echo "## stderr"
      printf '%s\n' "$stderr"
      echo "## capture rc=${rc}"
    } >> "$run_log"
    if [ "$rc" -ne 0 ]; then
      failures+=("captura rc=${rc}")
    fi
    txt="$(printf '%s\n' "$stdout" | sed -n 's/.*txt=\([^,]*\),overlay=.*/\1/p')"
    if [ -n "$txt" ] && [ "$txt" != "-" ]; then
      raw="${txt%.txt}-raw.txt"
    fi
    if [ -z "$raw" ] || [ ! -s "$raw" ]; then
      raw="$(find "$output" -maxdepth 1 -name '*-raw.txt' -type f | sort | tail -n 1 || true)"
    fi
    if [ -z "$raw" ] || [ ! -s "$raw" ]; then
      failures+=("sin raw capturado")
    fi
  fi

  if [ -z "$raw" ] || [ ! -s "$raw" ]; then
    echo "FAIL (${test_id}): sin raw para analizar" >&2
    exit 1
  fi
  raw_md5="$(md5sum "$raw" | awk '{print $1}')"

  local fid_rc=0 rt_rc=0
  local fid_out rt_out
  set +e
  fid_out="$(python3 tools/track_fidelity.py "$raw" --json "${output}/fidelity.json" 2>&1)"
  fid_rc=$?
  rt_out="$(python3 tools/compare_rtmap_svg.py "$raw" --json "${output}/rtmap.json" 2>&1)"
  rt_rc=$?
  set -e
  {
    echo "## track_fidelity rc=${fid_rc}"
    printf '%s\n' "$fid_out"
    echo "## compare_rtmap_svg rc=${rt_rc}"
    printf '%s\n' "$rt_out"
  } >> "$run_log"
  [ "$fid_rc" -eq 0 ] || failures+=("track_fidelity rc=${fid_rc}")
  [ "$rt_rc" -eq 0 ] || failures+=("compare_rtmap_svg rc=${rt_rc}")

  local meta_rc=0 meta_out
  set +e
  meta_out="$(validate_metadata "$raw" "$output" "${output}/fidelity.json" "$start_mark" "$firmware_md5" 2>&1)"
  meta_rc=$?
  set -e
  {
    echo "## metadata rc=${meta_rc}"
    printf '%s\n' "$meta_out"
  } >> "$run_log"
  [ "$meta_rc" -eq 0 ] || failures+=("metadata rc=${meta_rc}")

  {
    echo "## git status --short (inicio)"
    printf '%s\n' "$initial_git_status"
  } >> "$run_log"

  local result="PASS"
  if [ "${#failures[@]}" -gt 0 ]; then
    result="FAIL"
  fi
  local capture_cmd
  capture_cmd="$(capture_command "$port" "$timeout" "$idle" "$output")"
  [ -n "$from_file" ] && capture_cmd="$(from_file_command "$from_file" "$output")"
  write_manifest "$output" "$test_id" "$commit" "$result" "$raw" "$firmware_md5" "$raw_md5" "${output}/metadata.json" "$capture_cmd"
  {
    echo "## result=${result}"
    for failure in "${failures[@]}"; do
      echo "  - ${failure}"
    done
  } >> "$run_log"

  if [ "${#failures[@]}" -gt 0 ]; then
    echo "FAIL (${test_id}): ${failures[*]}" >&2
    exit 1
  fi
  echo "PASS (${test_id}): ${raw} | ${output}/MANIFEST.md"
  exit 0
}

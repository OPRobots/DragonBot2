#!/usr/bin/env bash
# Lógica común de los scripts de banco F2 (S1/S2) de debug_dashboard.
#
# No se ejecuta directamente: S1.sh/S2.sh fijan pista, ID y salida por defecto y
# llaman a `bench_main`. No toca el robot ni `include/config.h`: solo comprueba
# la config y lanza la captura cuando el usuario la pide.
set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$PROJECT_ROOT"

OVERLAY="tools/robotracer_overlay.py"
BAUD=115200
DASHBOARD_MAX_BYTES=$((20 * 1024 * 1024))
EXPECTED_PANELS="pose,linear-speed,wheel-speed,angular-speed,line-offset,battery,pwm,slip-gyro,heading"

bench_usage() {
  local test_id="$1"
  local track="$2"
  local default_out="$3"
  cat <<EOF
Uso: tools/bench/${test_id}.sh [opciones]

Captura real F2 (${track}) con perfil debug y valida el dashboard completo.
Por defecto exige LOG_DEBUG_ENABLED 1 en include/config.h; no modifica firmware.

Opciones:
  --dry-run           imprime pasos físicos y comandos; no abre el puerto
  --port DEV          puerto serie (defecto: /dev/ttyACM0)
  --output DIR        directorio de evidencia (defecto: ${default_out})
  --timeout S         timeout total de la captura (defecto: 300)
  --idle-timeout S    parada por inactividad (defecto: 10)
  --allow-config      permite capturar aunque LOG_DEBUG_ENABLED no sea 1
  -h, --help          esta ayuda

Salida: 0 PASS; 1 captura/verify/assert fallido; 2 uso/config.
EOF
}

config_value() {
  sed -n 's/^[[:space:]]*#define[[:space:]]*LOG_DEBUG_ENABLED[[:space:]]*\([01]\).*/\1/p' \
    include/config.h | head -n 1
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
  if command -v pio >/dev/null 2>&1; then
    :
  elif [ -x "$HOME/.platformio/penv/bin/pio" ]; then
    :
  else
    echo "aviso: pio no disponible; el gate posterior no se podrá ejecutar aquí" >&2
  fi
}

summary_field() {
  local text="$1"
  local field="$2"
  printf '%s\n' "$text" | sed -n "s/.*[ ,]${field}=\\([^,]*\\).*/\\1/p" | tail -n 1
}

capture_command() {
  local port="$1"
  local track="$2"
  local timeout="$3"
  local idle="$4"
  local output="$5"
  printf 'python3 %s --port %s --baud %s --track %s --raw --png --split --timeout %s --idle-timeout %s --output-dir %s' \
    "$OVERLAY" "$port" "$BAUD" "$track" "$timeout" "$idle" "$output"
}

verify_command() {
  printf 'python3 %s --verify-artifacts <txt> <overlay> --min-rows 100 --dashboard <dashboard> --split-dir <panels> --png' "$OVERLAY"
}

print_dry_run() {
  local test_id="$1"
  local track="$2"
  local port="$3"
  local output="$4"
  local timeout="$5"
  local idle="$6"
  local config="$7"
  cat <<EOF
${test_id} — captura real ${track} (debug_dashboard F2)

Config actual: LOG_DEBUG_ENABLED=${config} (se exige 1 para capturar; no se modifica)
Puerto: ${port}
Salida: ${output}
Timeout: ${timeout}s · idle: ${idle}s

Pasos físicos:
  1. Compila/flashea con LOG_DEBUG_ENABLED 1 en include/config.h:69 (cambio local
     y temporal; se revierte antes del gate y no se commitea).
  2. Power cycle del robot con la pista alimentada; déjalo fuera de la línea.
  3. Lanza este script (sin --dry-run): abre el puerto y espera
     "# overlay,status=waiting". No abras el puerto a mano.
  4. Coloca el robot en la línea de salida y arma la carrera. No dispares el
     dump todavía: sram_format() vacía la SRAM al arrancar (src/main.c:38).
  5. Completa la vuelta. Al terminar, mantén MODE >200 ms para disparar el
     volcado (MODE_DEBUG=1, DEBUG_SRAM=1; src/menu_configs.c:4,98-110,
     include/debug.h:19). LED verde al volcar (src/debug.c:112).
  6. main no emite "# dump,end": la captura termina por idle/timeout. Si no hay
     LED verde o sale rows=0/timeout, el dump se perdió: power cycle y repite.
  7. El script verifica el dashboard completo (9 paneles, PWM/ruedas/slip-gyro),
     tamaño <=20 MiB y escribe MANIFEST.md + run.txt.

Comando de captura:
  $(capture_command "$port" "$track" "$timeout" "$idle" "$output")

Verificación posterior:
  $(verify_command)

No se ha abierto el puerto ni se ha tocado el robot/config.
EOF
}

write_manifest() {
  local out="$1"
  local test_id="$2"
  local track="$3"
  local commit="$4"
  local result="$5"
  local capture_cmd="$6"
  local verify_cmd="$7"
  local txt="$8"
  local overlay="$9"
  local dashboard="${10}"
  local panels="${11}"
  local raw="${12}"
  local dashboard_png="${13}"
  local md5_dashboard=""
  local files=""
  if [ -n "$dashboard" ] && [ -f "$dashboard" ]; then
    md5_dashboard="$(md5sum "$dashboard" | awk '{print $1}')"
  fi
  [ -n "$txt" ] && files="${files}\`$(basename "$txt")\` "
  [ -n "$overlay" ] && files="${files}\`$(basename "$overlay")\` "
  [ -n "$dashboard" ] && files="${files}\`$(basename "$dashboard")\` "
  [ -n "$dashboard_png" ] && files="${files}\`$(basename "$dashboard_png")\` "
  [ -n "$raw" ] && files="${files}\`$(basename "$raw")\` "
  [ -n "$panels" ] && files="${files}\`$(basename "$panels")/\`"
  cat > "${out}/MANIFEST.md" <<EOF
# MANIFEST — debug_dashboard F2 — ${test_id} (${track})

> Captura real generada por \`tools/bench/${test_id}.sh\`.
> Commit: \`${commit}\` · Fecha: $(date -Iseconds)
> Resultado: **${result}**

| Test | Comando | Commit | MD5 | Resultado | Ficheros |
|---|---|---|---|---|---|
| ${test_id} | \`${capture_cmd}\` | \`${commit}\` | \`${md5_dashboard:- -}\` | ${result} | ${files:- -} |

## Verificación

\`\`\`text
${verify_cmd}
\`\`\`

## Notas

- Captura con \`--raw --png --split\`; el dashboard combinado debe tener 9
  paneles (incluidos \`pwm\`, \`wheel-speed\` y \`slip-gyro\`) y quedar <=20 MiB.
- \`run.txt\` guarda comando, stdout/stderr, rc, verificación y \`git status\`.
- Sin robot/pista o sin \`LOG_DEBUG_ENABLED 1\`, F2 queda pendiente/bloqueada;
  este script no modifica firmware.
EOF
}

bench_main() {
  local track="$1"
  local test_id="$2"
  local default_out="$3"
  shift 3

  local port="/dev/ttyACM0"
  local output="$default_out"
  local timeout=300
  local idle=10
  local allow_config=0
  local dry_run=0

  while [ "$#" -gt 0 ]; do
    case "$1" in
      --dry-run) dry_run=1; shift ;;
      --port)
        port="${2:?falta valor para --port}"
        shift 2
        ;;
      --output)
        output="${2:?falta valor para --output}"
        shift 2
        ;;
      --timeout)
        timeout="${2:?falta valor para --timeout}"
        shift 2
        ;;
      --idle-timeout)
        idle="${2:?falta valor para --idle-timeout}"
        shift 2
        ;;
      --allow-config) allow_config=1; shift ;;
      -h|--help)
        bench_usage "$test_id" "$track" "$default_out"
        exit 0
        ;;
      *)
        echo "error: opción desconocida: $1" >&2
        bench_usage "$test_id" "$track" "$default_out" >&2
        exit 2
        ;;
    esac
  done

  if ! [[ "$timeout" =~ ^[0-9]+$ ]] || [ "$timeout" -le 0 ]; then
    echo "error: --timeout debe ser un entero > 0" >&2
    exit 2
  fi
  if ! [[ "$idle" =~ ^[0-9]+$ ]] || [ "$idle" -le 0 ]; then
    echo "error: --idle-timeout debe ser un entero > 0" >&2
    exit 2
  fi

  require_tools
  local config
  config="$(config_value)"
  [ -n "$config" ] || config="?"

  local capture_cmd
  capture_cmd="$(capture_command "$port" "$track" "$timeout" "$idle" "$output")"
  local capture=(
    python3 "$OVERLAY" --port "$port" --baud "$BAUD" --track "$track"
    --raw --png --split --timeout "$timeout" --idle-timeout "$idle"
    --output-dir "$output"
  )

  if [ "$dry_run" -eq 1 ]; then
    print_dry_run "$test_id" "$track" "$port" "$output" "$timeout" "$idle" "$config"
    exit 0
  fi

  if [ "$config" != "1" ] && [ "$allow_config" -eq 0 ]; then
    cat >&2 <<EOF
error: LOG_DEBUG_ENABLED=${config} en include/config.h:69.
Edita temporalmente a LOG_DEBUG_ENABLED 1 (perfil debug), ejecuta ${test_id} y
revierte a 0 antes del gate. Este script no modifica firmware.
EOF
    exit 2
  fi
  if [ "$config" != "1" ]; then
    echo "aviso: LOG_DEBUG_ENABLED=${config}; --allow-config permite continuar" >&2
  fi

  mkdir -p "$output"
  local run_log="${output}/run.txt"
  local commit
  commit="$(git rev-parse --short HEAD 2>/dev/null || echo '-')"
  {
    echo "# ${test_id} — debug_dashboard F2 (${track})"
    echo "# fecha: $(date -Iseconds)"
    echo "# commit: ${commit}"
    echo "# config: LOG_DEBUG_ENABLED=${config}"
    echo "\$ ${capture_cmd}"
  } > "$run_log"

  local stdout_file stderr_file rc
  stdout_file="$(mktemp)"
  stderr_file="$(mktemp)"
  set +e
  "${capture[@]}" >"$stdout_file" 2>"$stderr_file"
  rc=$?
  set -e
  local stdout stderr
  stdout="$(cat "$stdout_file")"
  stderr="$(cat "$stderr_file")"
  rm -f "$stdout_file" "$stderr_file"

  {
    echo "## stdout"
    printf '%s\n' "$stdout"
    echo "## stderr"
    printf '%s\n' "$stderr"
    echo "## rc=${rc}"
    echo "## git status --short"
    git status --short || true
  } >> "$run_log"

  local failures=()
  if [ "$rc" -ne 0 ]; then
    failures+=("captura rc=${rc}")
  fi

  local txt overlay dashboard dashboard_png split stop raw
  txt="$(summary_field "$stdout" txt)"
  overlay="$(summary_field "$stdout" overlay)"
  dashboard="$(summary_field "$stdout" dashboard)"
  dashboard_png="$(summary_field "$stdout" dashboard_png)"
  split="$(summary_field "$stdout" split)"
  stop="$(summary_field "$stdout" stop)"
  raw=""
  [ -n "$txt" ] && [ "$txt" != "-" ] && raw="${txt%.txt}-raw.txt"

  [ -n "$stop" ] || failures+=("sin stop en el resumen")
  case "$stop" in
    dump_end|idle|"") ;;
    *) failures+=("stop=${stop}; se esperaba dump_end o idle") ;;
  esac
  for path in "$txt" "$overlay" "$dashboard" "$dashboard_png" "$raw"; do
    if [ -z "$path" ] || [ "$path" = "-" ] || [ ! -s "$path" ]; then
      failures+=("falta o vacío: ${path:-<vacío>}")
    fi
  done
  if [ -z "$split" ] || [ "$split" = "-" ] || [ ! -d "$split" ]; then
    failures+=("falta el directorio de paneles: ${split:-<vacío>}")
  fi

  local verify_out="" verify_rc=1
  if [ -n "$txt" ] && [ -n "$overlay" ] && [ -n "$dashboard" ] && [ -n "$split" ]; then
    local verify=(
      python3 "$OVERLAY" --verify-artifacts "$txt" "$overlay" --min-rows 100
      --dashboard "$dashboard" --split-dir "$split" --png
    )
    set +e
    verify_out="$("${verify[@]}" 2>&1)"
    verify_rc=$?
    set -e
    {
      echo "## verify"
      echo "\$ ${verify[*]}"
      printf '%s\n' "$verify_out"
      echo "## verify rc=${verify_rc}"
    } >> "$run_log"
    if [ "$verify_rc" -ne 0 ] || ! printf '%s\n' "$verify_out" | grep -q "VERIFY: PASS"; then
      failures+=("verify rc=${verify_rc}")
    fi
  else
    failures+=("sin rutas para verify")
  fi

  local panels=""
  if [ -n "$dashboard" ] && [ -s "$dashboard" ]; then
    panels="$(sed -n 's/.*data-panels="\([^"]*\)".*/\1/p' "$dashboard" | head -n 1)"
    if [ "$panels" != "$EXPECTED_PANELS" ]; then
      failures+=("paneles=${panels:-<vacío>}; se esperaba ${EXPECTED_PANELS}")
    fi
    local size
    size="$(wc -c < "$dashboard" | tr -d ' ')"
    if [ "$size" -gt "$DASHBOARD_MAX_BYTES" ]; then
      failures+=("dashboard ${size} B > ${DASHBOARD_MAX_BYTES} B")
    fi
  fi

  if [ -n "$split" ] && [ -d "$split" ]; then
    local svg_count png_count
    svg_count="$(find "$split" -maxdepth 1 -name '*.svg' | wc -l | tr -d ' ')"
    png_count="$(find "$split" -maxdepth 1 -name '*.png' | wc -l | tr -d ' ')"
    if [ "$svg_count" -ne 9 ] || [ "$png_count" -ne 9 ]; then
      failures+=("split svg=${svg_count} png=${png_count}; se esperaban 9+9")
    fi
  fi

  local result="PASS"
  if [ "${#failures[@]}" -gt 0 ]; then
    result="FAIL"
  fi

  {
    echo "## result=${result}"
    for failure in "${failures[@]}"; do
      echo "  - ${failure}"
    done
  } >> "$run_log"

  write_manifest "$output" "$test_id" "$track" "$commit" "$result" \
    "$capture_cmd" "$(verify_command)" "$txt" "$overlay" "$dashboard" \
    "$split" "$raw" "$dashboard_png"

  if [ "$result" != "PASS" ]; then
    echo "FAIL (${test_id}): ${failures[*]}" >&2
    exit 1
  fi
  echo "PASS (${test_id}): ${txt} | ${dashboard} | ${split}"
  exit 0
}

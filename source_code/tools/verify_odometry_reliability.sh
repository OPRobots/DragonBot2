#!/usr/bin/env bash
# Verificación host/offline de odometry-reliability.
#
# Uso: tools/verify_odometry_reliability.sh host [EVIDENCIA]
#   host  comprueba defaults de include/config.h, metadatos de captura,
#         self-tests nuevos y regresiones host; escribe host.txt en EVIDENCIA.
#
# Por defecto: EVIDENCIA=/tmp/opencode/odometry-reliability-host
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."

MODE="${1:-host}"
if [ "$MODE" != "host" ]; then
  echo "uso: tools/verify_odometry_reliability.sh host [EVIDENCIA]" >&2
  exit 2
fi
EVIDENCE="${2:-/tmp/opencode/odometry-reliability-host}"
mkdir -p "$EVIDENCE"
LOG="$EVIDENCE/host.txt"
: > "$LOG"

ok=0
run_step() {
  echo "\$ $*" | tee -a "$LOG"
  if "$@" 2>&1 | tee -a "$LOG"; then
    return 0
  fi
  echo "FAIL: $*" | tee -a "$LOG"
  ok=1
}

check_config_and_markers() {
  echo "\$ python3 (defaults include/config.h + parseo # dump/# map,begin)" | tee -a "$LOG"
  if python3 - <<'PY' 2>&1 | tee -a "$LOG"
import re
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, "tools")
import debug_log
import parse_odometry_log
import reconstruct_track_line

config = Path("include/config.h").read_text(encoding="utf-8")


def macro(name):
    match = re.search(rf"^#define\s+{name}\s+([0-9.]+)\s*$", config, re.M)
    if not match:
        raise SystemExit(f"FAIL: falta {name} en include/config.h")
    return float(match.group(1))


um = macro("MICROMETERS_PER_TICK")
sep = macro("WHEELS_SEPARATION")
log_debug = int(macro("LOG_DEBUG_ENABLED"))
if abs(um - 69.490) > 1e-9:
    raise SystemExit(f"FAIL: MICROMETERS_PER_TICK={um} (esperado 69.490)")
if abs(sep - 125.640) > 1e-9:
    raise SystemExit(f"FAIL: WHEELS_SEPARATION={sep} (esperado 125.640)")
if log_debug != 0:
    raise SystemExit(f"FAIL: LOG_DEBUG_ENABLED={log_debug} (esperado 0 en el arbol)")
print(f"config: MICROMETERS_PER_TICK={um:.3f} WHEELS_SEPARATION={sep:.3f} LOG_DEBUG_ENABLED={log_debug}")

fixture = """# dump,begin,format=1,source=debug_sram,log_debug=1,records=42,dropped=0,flush_ok=1,wheel_scale_x100=6949,wheel_sep_x100=12564
# map,begin,format=1,source=robotracer,valid=1,start_distance_mm=100,end_distance_mm=900,start_x_mm=0,start_y_mm=0,end_x_mm=800,end_y_mm=10,wheel_scale_centi=6949,wheel_separation_centi=12564
t,pos_x,pos_y,angle,line_offset
0,0,0,0,0
1000,800,10,0,0
# dump,end,format=1,source=debug_sram
"""
with tempfile.TemporaryDirectory(prefix="verify-odom-") as folder:
    path = Path(folder) / "markers.txt"
    path.write_text(fixture, encoding="utf-8")
    meta = parse_odometry_log.read_capture_meta(path)
    dump = meta["dump_begin"]
    map_begin = meta["map_begin"]
    if dump.get("log_debug") != "1" or dump.get("dropped") != "0" or dump.get("flush_ok") != "1":
        raise SystemExit(f"FAIL: dump_begin mal parseado: {dump}")
    if dump.get("wheel_scale_x100") != "6949" or dump.get("wheel_sep_x100") != "12564":
        raise SystemExit(f"FAIL: calibracion dump_begin mal parseada: {dump}")
    if map_begin.get("valid") != "1" or map_begin.get("start_distance_mm") != "100" or map_begin.get("end_distance_mm") != "900":
        raise SystemExit(f"FAIL: map_begin mal parseado: {map_begin}")
    if reconstruct_track_line.resolve_start_anchor_offset(meta) != (47.0, "legacy_default"):
        raise SystemExit(
            "FAIL: captura antigua sin frame debe resolver offset 47 legacy: "
            f"{reconstruct_track_line.resolve_start_anchor_offset(meta)}"
        )
    if not meta["has_dump_end"] or meta["dump_end"].get("source") != "debug_sram":
        raise SystemExit(f"FAIL: dump_end mal parseado: {meta}")
    log = debug_log.parse_file(path)
    if not log.has_dump_end or log.meta.get("map_begin", {}).get("valid") != "1":
        raise SystemExit("FAIL: debug_log no parsea los metadatos")
    blocks = [b for b in log.blocks if b.terminated]
    if not blocks:
        raise SystemExit("FAIL: debug_log no cierra el bloque con # dump,end")
    d21_fixture = (
        "# dump,begin,format=1,source=debug_sram,log_debug=1,records=42,dropped=0,flush_ok=1,wheel_scale_x100=6949,wheel_sep_x100=12564\n"
        "# map,begin,format=1,source=robotracer,valid=1,frame=start_mark,start_distance_mm=100,end_distance_mm=900,start_x_mm=-47.00,start_y_mm=0.00,start_theta_deg=0.00,end_x_mm=753.00,end_y_mm=10.00,wheel_scale_centi=6949,wheel_separation_centi=12564\n"
        "t,pos_x,pos_y,angle,line_offset\n"
        "-47.000,0,0,0,0\n"
        "# dump,end,format=1,source=debug_sram\n"
    )
    d21_path = Path(folder) / "markers-d21.txt"
    d21_path.write_text(d21_fixture, encoding="utf-8")
    d21_meta = parse_odometry_log.read_capture_meta(d21_path)
    d21_map = d21_meta["map_begin"]
    if d21_map.get("frame") != "start_mark" or d21_map.get("start_x_mm") != "-47.00" or d21_map.get("start_y_mm") != "0.00":
        raise SystemExit(f"FAIL: map_begin D21 mal parseado: {d21_map}")
    if reconstruct_track_line.resolve_start_anchor_offset(d21_meta) != (0.0, "metadata:frame=start_mark"):
        raise SystemExit(
            "FAIL: captura D21 frame=start_mark debe resolver offset 0: "
            f"{reconstruct_track_line.resolve_start_anchor_offset(d21_meta)}"
        )
print("metadata: # dump,begin/# map,begin (legacy 47 + D21 frame=start_mark 0)/# dump,end OK (parse_odometry_log + debug_log)")
PY
  then
    return 0
  fi
  ok=1
}

check_config_and_markers

run_step bash -n tools/bench/_odometry_bench.sh tools/bench/B1.sh tools/bench/B2.sh tools/bench/B3.sh tools/bench/A1.sh
run_step bash tools/bench/_odometry_bench.sh --self-test
run_step python3 tools/track_fidelity.py --self-test
run_step python3 tools/track_consistency.py --self-test
run_step python3 tools/compare_rtmap_svg.py --self-test
run_step python3 tools/plot_odometry_track.py --self-test
run_step python3 tools/odometry_pose_test.py
run_step python3 tools/ekf_replay.py --self-test
run_step python3 tools/parse_odometry_log.py tools/fixtures/overlay_stream.txt --no-plot
run_step python3 tools/reconstruct_track_line.py --self-test
run_step python3 tools/track_import.py --self-test
run_step python3 tools/compare_track_svg.py --self-test
run_step python3 tools/debug_log.py --self-test
run_step python3 tools/crossing_bias_test.py
run_step python3 tools/plot_debug_dashboard.py --self-test
run_step python3 tools/robotracer_overlay.py --self-test

if [ "$ok" -eq 0 ]; then
  echo "VERIFY: PASS (host)" | tee -a "$LOG"
  exit 0
fi
echo "VERIFY: FAIL (host)" | tee -a "$LOG"
exit 1

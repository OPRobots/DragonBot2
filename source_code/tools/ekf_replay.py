#!/usr/bin/env python3
"""Replay offline del EKF real (`src/odometry.c`) en host (F0/H4, F2-A/D9).

Compila `src/odometry.c` con `cc` y los stubs de `tools/host_ekf/` (config,
encoders, lsm6dsr, delay) y ejecuta `odometry_reset()`/`odometry_update()`.
Fuente de entrada preferente: bloque `ekf_input` a 1 kHz de una captura debug
(deltas crudos de ticks, `gyro_rate`, `dt` real y `gyro_ready` por ciclo).
Fallback (capturas F1 sin bloque 1 kHz): bloque `odometry_debug` muestreado a
5 mm, subdividido en substeps `ceil(dt/1 ms)` con interpolacion de `gyro_rate`
y reparto entero de ticks. En ambos casos `odometry_debug` es la referencia de
pose/rumbo; el bias se inicializa con su primer `gyro_bias` si existe.

No reimplementa el EKF en Python: la logica es el C real compilado en host.
El harness host siembra el bias con el primer `gyro_bias` y deja P_BG=0 (el
firmware conserva una varianza de bias despreciable tras el ZUPT de reposo;
P0_BG=1e-4 sesgaba la ganancia de giro). Las muestras `odometry_debug`
posteriores al ultimo registro `ekf_input` (cola tras END/RT_ENDED) se excluyen
del calculo en vez de reutilizar el ultimo estado.

Uso:
    python3 tools/ekf_replay.py <captura> [--json OUT] [--csv OUT]
        [--micrometers-per-tick F] [--wheels-separation-mm F]
    python3 tools/ekf_replay.py --self-test
"""

from __future__ import annotations

import argparse
import bisect
import csv
import hashlib
import json
import math
import os
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Optional, Sequence

TOOLS_DIR = Path(__file__).resolve().parent
ROOT = TOOLS_DIR.parent
HOST_DIR = TOOLS_DIR / "host_ekf"
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import debug_log  # noqa: E402

DEFAULT_MICROMETERS_PER_TICK = 69.490
DEFAULT_WHEELS_SEPARATION_MM = 125.640
UPDATE_FREQUENCY_HZ = 1000.0
REQUIRED_FIELDS = (
    "t",
    "left_mm",
    "right_mm",
    "gyro_rate",
    "pos_x",
    "pos_y",
    "angle",
)
EKF_INPUT_FIELDS = (
    "t",
    "dl_ticks",
    "dr_ticks",
    "gyro_rate",
    "dt",
    "flags",
)


class ReplayError(ValueError):
    """Error de compilacion, captura o replay."""


def _find_blocks(path: Path):
    """Devuelve (log, bloque odometry_debug, bloque ekf_input o None).

    Preferencia F2-A/D9: si la captura trae un bloque `ekf_input` (1 kHz), se
    usa como entrada del replay; si no, se cae al bloque `odometry_debug` a
    5 mm con subdivision en substeps ~1 ms. En ambos casos el bloque
    `odometry_debug` es la referencia de pose/rumbo contra la que se compara.
    """
    log = debug_log.parse_file(path)
    blocks = [block for block in log.blocks if block.kind == "odometry_debug"]
    if not blocks:
        raise ReplayError(f"no hay bloque odometry_debug en {path}")
    block = max(blocks, key=lambda item: (item.samples(), item.span_ms(), -item.index))
    for field in REQUIRED_FIELDS:
        if field not in block.data or not block.data[field]:
            raise ReplayError(f"el bloque odometry_debug no tiene el campo '{field}'")

    ekf_candidates = [
        candidate
        for candidate in log.blocks
        if candidate.kind == "ekf_input"
        and candidate.samples() >= 2
        and all(
            field in candidate.data and candidate.data[field]
            for field in EKF_INPUT_FIELDS
        )
    ]
    ekf_block = (
        max(
            ekf_candidates,
            key=lambda item: (item.samples(), item.span_ms(), -item.index),
        )
        if ekf_candidates
        else None
    )
    return log, block, ekf_block


def compile_host(target_dir: Path, source_path: Optional[Path] = None) -> Path:
    """Compila el replay en `target_dir` usando el cc del sistema.

    `source_path` permite compilar una snapshot concreta de `odometry.c`
    (p. ej. baseline de git en O1); por defecto usa el árbol actual.
    """
    target_dir.mkdir(parents=True, exist_ok=True)
    source = Path(source_path) if source_path is not None else ROOT / "src" / "odometry.c"
    cc = os.environ.get("CC", "cc")
    odometry_obj = target_dir / "odometry.o"
    host_obj = target_dir / "host_ekf.o"
    executable = target_dir / "ekf_replay"
    # El harness host llama a odometry_get_slip_fast() solo si la snapshot
    # compilada (candidato F2-B1) lo exporta; las snapshots baseline antiguas
    # compilan sin el simbolo y reportan slip_fast=0.
    has_slip_fast = b"odometry_get_slip_fast" in source.read_bytes()
    common = [
        cc,
        "-std=c11",
        "-O2",
        "-I",
        str(HOST_DIR),
        "-I",
        str(ROOT / "include"),
    ]
    if has_slip_fast:
        common.append("-DHOST_HAS_SLIP_FAST=1")
    commands = [
        common
        + [
            "-Dstatic=",  # host: expone X/P/bias para sembrar estado sin tocar firmware
            "-c",
            str(source),
            "-o",
            str(odometry_obj),
        ],
        common + ["-c", str(HOST_DIR / "host_ekf.c"), "-o", str(host_obj)],
        [cc, str(odometry_obj), str(host_obj), "-lm", "-o", str(executable)],
    ]
    for command in commands:
        result = subprocess.run(command, capture_output=True, text=True)
        if result.returncode != 0:
            raise ReplayError(
                "fallo al compilar el replay host:\n"
                f"$ {' '.join(command)}\n{result.stdout}{result.stderr}"
            )
    return executable


def _calibration(log, args) -> tuple[float, float, dict]:
    dump = log.meta.get("dump_begin", {})

    def dump_value(key: str) -> Optional[float]:
        raw = dump.get(key)
        if raw is None:
            return None
        try:
            return int(raw) / 100.0
        except ValueError:
            return None

    dump_um = dump_value("wheel_scale_x100")
    dump_sep = dump_value("wheel_sep_x100")
    if args.micrometers_per_tick is not None:
        um = float(args.micrometers_per_tick)
        um_source = "flags"
    elif dump_um is not None:
        um = dump_um
        um_source = "dump"
    else:
        um = DEFAULT_MICROMETERS_PER_TICK
        um_source = "default"
    if args.wheels_separation_mm is not None:
        separation = float(args.wheels_separation_mm)
        sep_source = "flags"
    elif dump_sep is not None:
        separation = dump_sep
        sep_source = "dump"
    else:
        separation = DEFAULT_WHEELS_SEPARATION_MM
        sep_source = "default"
    calibration = {
        "micrometers_per_tick": um,
        "wheels_separation_mm": separation,
        "source": {
            "micrometers_per_tick": um_source,
            "wheels_separation_mm": sep_source,
        },
        "dump_wheel_scale_x100": dump.get("wheel_scale_x100"),
        "dump_wheel_sep_x100": dump.get("wheel_sep_x100"),
    }
    return um, separation, calibration


def _split_ticks(total: int, steps: int) -> list[int]:
    """Reparte `total` ticks enteros en `steps` pasos con suma exacta."""
    if steps <= 1:
        return [total]
    sign = 1 if total >= 0 else -1
    quotient, remainder = divmod(abs(total), steps)
    return [sign * (quotient + (1 if index < remainder else 0)) for index in range(steps)]


def _build_input(
    log,
    block,
    um_per_tick: float,
    separation_mm: float,
    target_substep_ms: float = 1.0,
):
    """Deriva la secuencia de updates del EKF con substeps de ~1 ms.

    Cada intervalo del log (tipicamente 5 mm / ~3 ms) se divide en
    `ceil(dt / target_substep_ms)` pasos; `gyro_rate` se interpola linealmente
    y los ticks de rueda se reparten como enteros con suma exacta por intervalo.
    Devuelve `(lines, sample_series, initial_bias, sample_row_indices,
    total_substeps)`.
    """
    data = block.data
    times = data["t"]
    left_mm = data["left_mm"]
    right_mm = data["right_mm"]
    gyro = data["gyro_rate"]
    line_offsets = data.get("line_offset", [0.0] * len(times))
    count = len(times)
    bias_values = data.get("gyro_bias") or []
    initial_bias = float(bias_values[0]) if bias_values else 0.0
    lines = [f"C {um_per_tick:.12g} {separation_mm:.12g} {initial_bias:.12g}"]
    series: list[dict] = []
    sample_row_indices: list[int] = []
    replay_rows = 0
    for index in range(count):
        gyro_rate = float(gyro[index])
        if index == 0:
            dt_s = 1.0 / UPDATE_FREQUENCY_HZ
            steps = 1
            left_steps = [0]
            right_steps = [0]
            sub_dt = dt_s
            lines.append(f"S {sub_dt:.12g} 0 0 {gyro_rate:.12g} 1")
            sample_row_indices.append(replay_rows)
            replay_rows += 1
        else:
            dt_s = (float(times[index]) - float(times[index - 1])) / 1000.0
            if dt_s < 0.0:
                dt_s = 0.0
            if dt_s > 0.0:
                steps = max(1, int(math.ceil(dt_s * 1000.0 / target_substep_ms - 1e-9)))
            else:
                steps = 1
            sub_dt = dt_s / steps if steps > 0 else 0.0
            left_delta_mm = float(left_mm[index]) - float(left_mm[index - 1])
            right_delta_mm = float(right_mm[index]) - float(right_mm[index - 1])
            left_total = int(round(left_delta_mm * 1000.0 / um_per_tick))
            right_total = int(round(right_delta_mm * 1000.0 / um_per_tick))
            left_steps = _split_ticks(left_total, steps)
            right_steps = _split_ticks(right_total, steps)
            previous_gyro = float(gyro[index - 1])
            for step in range(steps):
                fraction = float(step + 1) / float(steps)
                gyro_sub = previous_gyro + (gyro_rate - previous_gyro) * fraction
                lines.append(
                    f"S {sub_dt:.12g} {left_steps[step]} {right_steps[step]} "
                    f"{gyro_sub:.12g} 1"
                )
                replay_rows += 1
            sample_row_indices.append(replay_rows - 1)
        series.append(
            {
                "t_ms": float(times[index]),
                "dt_s": dt_s,
                "substeps": steps,
                "left_ticks": float(sum(left_steps)),
                "right_ticks": float(sum(right_steps)),
                "gyro_rate": gyro_rate,
                "line_offset": float(line_offsets[index]),
                "log_x_mm": float(data["pos_x"][index]),
                "log_y_mm": float(data["pos_y"][index]),
                "log_theta_deg": float(data["angle"][index]),
            }
        )
    return lines, series, initial_bias, sample_row_indices, replay_rows


def _build_input_1khz(odom_block, ekf_block, um_per_tick: float, separation_mm: float):
    """Construye la entrada directa del EKF desde el bloque `ekf_input` 1 kHz.

    Cada registro es un ciclo real de `odometry_update()`: deltas de ticks,
    `gyro_rate`, `dt` real y flag de muestra nueva. La serie de comparacion se
    toma del bloque `odometry_debug` (muestras de 5 mm) y se mapea al registro
    1 kHz del mismo ciclo por timestamp; el bias inicial sigue siendo el primer
    `gyro_bias` registrado por el firmware.

    Devuelve `(lines, series, initial_bias, sample_row_indices, total_steps)`.
    """
    data = ekf_block.data
    times = [float(value) for value in data["t"]]
    dts = [float(value) for value in data["dt"]]
    lefts = [int(round(float(value))) for value in data["dl_ticks"]]
    rights = [int(round(float(value))) for value in data["dr_ticks"]]
    gyros = [float(value) for value in data["gyro_rate"]]
    flags = [int(round(float(value))) for value in data["flags"]]
    if len(times) < 2:
        raise ReplayError("el bloque ekf_input tiene menos de 2 muestras")

    odom_data = odom_block.data
    bias_values = odom_data.get("gyro_bias") or []
    initial_bias = float(bias_values[0]) if bias_values else 0.0

    lines = [f"C {um_per_tick:.12g} {separation_mm:.12g} {initial_bias:.12g}"]
    input_uses = []
    for index in range(len(times)):
        dt_s = dts[index]
        if not math.isfinite(dt_s) or dt_s <= 0.0:
            dt_s = 1.0 / UPDATE_FREQUENCY_HZ
        ready = 1 if (flags[index] & 1) else 0
        lines.append(
            f"S {dt_s:.12g} {lefts[index]} {rights[index]} "
            f"{gyros[index]:.12g} {ready}"
        )
        input_uses.append(
            {
                "t_ms": times[index],
                "dt_s": dt_s,
                "left_ticks": float(lefts[index]),
                "right_ticks": float(rights[index]),
                "gyro_rate": gyros[index],
                "gyro_ready": ready,
            }
        )

    odom_times = [float(value) for value in odom_data["t"]]
    line_offsets = odom_data.get("line_offset") or [0.0] * len(odom_times)
    series: list[dict] = []
    sample_row_indices: list[int] = []
    last_index = len(times) - 1
    excluded_tail = 0
    for sample_index, sample_time in enumerate(odom_times):
        if sample_time > times[-1] + 1e-9:
            # Entradas 1 kHz ya no cubren esta muestra (p. ej. cola tras
            # RT_ENDED); no se reutiliza el ultimo estado como si fuera valido.
            excluded_tail += 1
            continue
        position = bisect.bisect_right(times, sample_time) - 1
        if position < 0:
            position = 0
        elif position > last_index:
            position = last_index
        source = input_uses[position]
        sample_row_indices.append(position)
        series.append(
            {
                "t_ms": sample_time,
                "dt_s": source["dt_s"],
                "substeps": 1,
                "left_ticks": source["left_ticks"],
                "right_ticks": source["right_ticks"],
                "gyro_rate": source["gyro_rate"],
                "line_offset": float(line_offsets[sample_index]),
                "log_x_mm": float(odom_data["pos_x"][sample_index]),
                "log_y_mm": float(odom_data["pos_y"][sample_index]),
                "log_theta_deg": float(odom_data["angle"][sample_index]),
            }
        )
    return lines, series, initial_bias, sample_row_indices, len(times), excluded_tail


def _run_binary(
    executable: Path,
    input_lines: Sequence[str],
) -> list[dict]:
    result = subprocess.run(
        [str(executable)],
        input="\n".join(input_lines) + "\n",
        capture_output=True,
        text=True,
    )
    if result.returncode != 0:
        raise ReplayError(
            f"el replay host salio {result.returncode}:\n{result.stderr}"
        )
    rows = list(csv.DictReader(result.stdout.splitlines()))
    if not rows:
        raise ReplayError("el replay host no devolvio filas")
    parsed = []
    for row in rows:
        parsed.append(
            {
                "index": int(row["index"]),
                "x_mm": float(row["x_mm"]),
                "y_mm": float(row["y_mm"]),
                "theta_deg": float(row["theta_deg"]),
                "gyro_bias_rads": float(row["gyro_bias_rads"]),
                "slip": int(float(row["slip"])) != 0,
                "slip_fast": int(float(row.get("slip_fast", 0))) != 0,
                "dt_s": float(row["dt_s"]),
                "encoder_v": float(row["encoder_v"]),
                "encoder_omega": float(row["encoder_omega"]),
                "linear_speed": float(row["linear_speed"]),
                "angular_speed": float(row["angular_speed"]),
            }
        )
    return parsed


def replay_file(
    capture_path: Path,
    executable: Optional[Path] = None,
    micrometers_per_tick: Optional[float] = None,
    wheels_separation_mm: Optional[float] = None,
    source_path: Optional[Path] = None,
    source_label: Optional[str] = None,
) -> tuple[dict, list[dict], list[dict]]:
    """Ejecuta el replay y devuelve (payload, serie, filas_log)."""
    capture_path = Path(capture_path)
    log, block, ekf_block = _find_blocks(capture_path)
    source = Path(source_path) if source_path is not None else ROOT / "src" / "odometry.c"
    try:
        source_digest = hashlib.sha256(source.read_bytes()).hexdigest()
    except OSError as error:
        raise ReplayError(f"no se puede leer la fuente {source}: {error}") from error

    class _Args:
        pass

    args = _Args()
    args.micrometers_per_tick = micrometers_per_tick
    args.wheels_separation_mm = wheels_separation_mm
    um_per_tick, separation_mm, calibration = _calibration(log, args)
    if ekf_block is not None:
        input_source = "ekf_input_1khz"
        input_lines, series, initial_bias, sample_rows, replay_steps, excluded_tail = (
            _build_input_1khz(block, ekf_block, um_per_tick, separation_mm)
        )
    else:
        input_source = "odometry_debug_substeps"
        input_lines, series, initial_bias, sample_rows, replay_steps = (
            _build_input(log, block, um_per_tick, separation_mm)
        )
        excluded_tail = 0
    if executable is None:
        with tempfile.TemporaryDirectory(prefix="ekf-replay-") as folder:
            exe = compile_host(Path(folder), source_path=source)
            raw_replay = _run_binary(exe, input_lines)
    else:
        raw_replay = _run_binary(executable, input_lines)
    if len(raw_replay) != replay_steps:
        raise ReplayError(
            f"el replay devolvio {len(raw_replay)} filas y se esperaban {replay_steps} substeps"
        )
    replay = [raw_replay[position] for position in sample_rows]
    if len(replay) != len(series):
        raise ReplayError(
            f"el replay devolvio {len(replay)} filas y la captura tiene {len(series)}"
        )

    count = len(replay)
    times = block.data["t"]
    duration_s = (float(times[-1]) - float(times[0])) / 1000.0 if count > 1 else 0.0
    pose_sq = []
    for index in range(count):
        dx = replay[index]["x_mm"] - series[index]["log_x_mm"]
        dy = replay[index]["y_mm"] - series[index]["log_y_mm"]
        pose_sq.append(dx * dx + dy * dy)
    pose_rms = math.sqrt(sum(pose_sq) / len(pose_sq)) if pose_sq else 0.0
    end_error = math.sqrt(pose_sq[-1]) if pose_sq else 0.0
    heading_error = replay[-1]["theta_deg"] - series[-1]["log_theta_deg"]
    final = replay[-1]
    payload = {
        "format": 1,
        "tool": "ekf_replay",
        "capture": str(capture_path),
        "samples": count,
        "substeps": replay_steps,
        "substep_target_ms": 1.0,
        "input_source": input_source,
        "input_samples": replay_steps,
        "excluded_tail_samples": excluded_tail,
        "source_label": source_label or str(source),
        "source_sha256": source_digest,
        "duration_s": duration_s,
        "calibration": calibration,
        "initial_gyro_bias_rads": initial_bias,
        "log_comparison": {
            "pose_rms_mm": pose_rms,
            "end_error_mm": end_error,
            "heading_error_deg": heading_error,
        },
        "final": {
            "x_mm": final["x_mm"],
            "y_mm": final["y_mm"],
            "theta_deg": final["theta_deg"],
            "gyro_bias_rads": final["gyro_bias_rads"],
            "slip": bool(final["slip"]),
            "slip_fast": bool(final.get("slip_fast", False)),
        },
    }
    return payload, series, replay


def write_csv(
    path: Path,
    series: Sequence[dict],
    replay: Sequence[dict],
    log_block,
) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(
            [
                "index",
                "t_ms",
                "dt_s",
                "left_ticks",
                "right_ticks",
                "gyro_rate_radps",
                "line_offset",
                "replay_x_mm",
                "replay_y_mm",
                "replay_theta_deg",
                "replay_gyro_bias_rads",
                "replay_slip",
                "replay_slip_fast",
                "log_x_mm",
                "log_y_mm",
                "log_theta_deg",
            ]
        )
        for index, (source, result) in enumerate(zip(series, replay)):
            writer.writerow(
                [
                    index,
                    f"{source['t_ms']:.6g}",
                    f"{source['dt_s']:.9g}",
                    f"{source['left_ticks']:.9g}",
                    f"{source['right_ticks']:.9g}",
                    f"{source['gyro_rate']:.9g}",
                    f"{source['line_offset']:.6g}",
                    f"{result['x_mm']:.9g}",
                    f"{result['y_mm']:.9g}",
                    f"{result['theta_deg']:.9g}",
                    f"{result['gyro_bias_rads']:.9g}",
                    int(bool(result["slip"])),
                    int(bool(result.get("slip_fast", False))),
                    f"{source['log_x_mm']:.9g}",
                    f"{source['log_y_mm']:.9g}",
                    f"{source['log_theta_deg']:.9g}",
                ]
            )


# ── Self-test ───────────────────────────────────────────────────────────────
_R_HEADER = (
    "t,left_speed,right_speed,angular_speed,left_mm,right_mm,pos_x,pos_y,"
    "angle,linear_speed,encoder_omega,encoder_v,gyro_rate,gyro_bias,slip,dt,"
    "line_offset,var_x,var_y,var_theta"
)


def _synthetic_capture_text(rows: Sequence[dict]) -> str:
    lines = [
        "# capture,source=self-test,mode=file,track=exotic,tool_version=1",
        "# dump,begin,format=1,source=debug_sram,log_debug=1,records=0,dropped=0,"
        "flush_ok=1,wheel_scale_x100=6949,wheel_sep_x100=12564",
        _R_HEADER,
    ]
    for index, row in enumerate(rows):
        t_ms = index * row.get("dt_ms", 1.0)
        left_mm = row["left_mm"]
        right_mm = row["right_mm"]
        gyro = row.get("gyro", 0.0)
        bias = row.get("gyro_bias", 0.0)
        x = left_mm
        y = 0.0
        angle = 0.0
        lines.append(
            f"{t_ms:.3f},0,0,{gyro:.6f},{left_mm:.0f},{right_mm:.0f},"
            f"{x:.3f},{y:.3f},{angle:.3f},0,0,0,{gyro:.6f},{bias:.6f},0,0.001,"
            "0,1,1,0.0001"
        )
    lines.append("# dump,end,format=1,source=debug_sram")
    return "\n".join(lines) + "\n"


def _synthetic_1khz_capture_text(
    input_rows: Sequence[dict], odom_rows: Sequence[dict]
) -> str:
    """Captura sintetica con bloque `ekf_input` 1 kHz + referencia `odometry_debug`."""
    lines = [
        "# capture,source=self-test,mode=file,track=exotic,tool_version=1",
        "# dump,begin,format=1,source=debug_sram,log_debug=1,records=0,dropped=0,"
        "flush_ok=1,wheel_scale_x100=6949,wheel_sep_x100=12564",
        "t,dl_ticks,dr_ticks,gyro_rate,dt,flags",
    ]
    for row in input_rows:
        lines.append(
            f"{float(row['t_ms']):.3f},{int(row['dl_ticks'])},"
            f"{int(row['dr_ticks'])},{float(row['gyro_rate']):.6f},"
            f"{float(row['dt']):.9g},{int(row['flags'])}"
        )
    lines.append(_R_HEADER)
    for row in odom_rows:
        lines.append(
            f"{float(row['t_ms']):.3f},0,0,0,"
            f"{float(row.get('left_mm', 0.0)):.0f},"
            f"{float(row.get('right_mm', 0.0)):.0f},"
            f"{float(row.get('pos_x', 0.0)):.3f},"
            f"{float(row.get('pos_y', 0.0)):.3f},"
            f"{float(row.get('angle', 0.0)):.3f},0,0,0,"
            f"{float(row.get('gyro_rate', 0.0)):.6f},"
            f"{float(row.get('gyro_bias', 0.0)):.6f},0,0.001,"
            f"{float(row.get('line_offset', 0.0)):.3f},1,1,0.0001"
        )
    lines.append("# dump,end,format=1,source=debug_sram")
    return "\n".join(lines) + "\n"


def _make_straight_rows(count: int = 101) -> list[dict]:
    return [
        {"left_mm": float(i), "right_mm": float(i), "dt_ms": 1.0}
        for i in range(count)
    ]


def _make_turn_rows(warm: bool, count: int = 101) -> list[dict]:
    rows = []
    left = 0.0
    right = 0.0
    previous_left = 0.0
    previous_right = 0.0
    rows.append({"left_mm": left, "right_mm": right, "dt_ms": 1.0})
    for index in range(1, count):
        left += 1.0
        right += 1.0
        if index % 10 == 0:
            if warm:
                right += 1.0
            else:
                left += 1.0
        gyro = ((right - previous_right) - (left - previous_left)) / 125.64 / 0.001
        previous_left = left
        previous_right = right
        rows.append(
            {
                "left_mm": left,
                "right_mm": right,
                "gyro": gyro,
                "dt_ms": 1.0,
            }
        )
    return rows


def _selftest() -> int:
    cases = 0
    failures: list[str] = []

    def check(name: str, condition: bool, detail: str = "") -> None:
        nonlocal cases
        cases += 1
        if not condition:
            failures.append(f"{name}: {detail}")

    with tempfile.TemporaryDirectory(prefix="ekf-selftest-") as folder:
        base = Path(folder)
        try:
            executable = compile_host(base / "build")
        except ReplayError as error:
            print(f"ekf_replay self-test: FAIL ({error})")
            return 1

        def write_and_replay(name: str, rows: Sequence[dict]):
            path = base / f"{name}.txt"
            path.write_text(_synthetic_capture_text(rows), encoding="utf-8")
            payload, series, replay = replay_file(path, executable)
            return payload, series, replay

        # 1) Recta: signo, unidades, calibracion del dump y esquema.
        straight, straight_series, _ = write_and_replay(
            "straight", _make_straight_rows()
        )
        final = straight["final"]
        check(
            "straight.schema",
            straight["samples"] == 101
            and abs(straight["duration_s"] - 0.1) < 1e-6
            and straight["input_source"] == "odometry_debug_substeps"
            and set(straight["log_comparison"])
            == {"pose_rms_mm", "end_error_mm", "heading_error_deg"}
            and {"x_mm", "y_mm", "theta_deg", "gyro_bias_rads", "slip", "slip_fast"}
            <= set(final),
            str(straight),
        )
        check(
            "straight.calibration_dump",
            abs(straight["calibration"]["micrometers_per_tick"] - 69.49) < 1e-9
            and abs(straight["calibration"]["wheels_separation_mm"] - 125.64) < 1e-9
            and straight["calibration"]["source"] == {
                "micrometers_per_tick": "dump",
                "wheels_separation_mm": "dump",
            },
            str(straight["calibration"]),
        )
        check(
            "straight.forward_units",
            50.0 <= final["x_mm"] <= 120.0
            and abs(final["y_mm"]) < 1.0
            and abs(final["theta_deg"]) < 1.0,
            str(final),
        )

        # 2) Giro a la izquierda (rueda derecha mas rapida -> theta > 0, y > 0).
        left_turn, _, _ = write_and_replay("left_turn", _make_turn_rows(True))
        final_left = left_turn["final"]
        check(
            "turn_left.sign",
            final_left["theta_deg"] > 0.5
            and final_left["y_mm"] > 0.0
            and final_left["x_mm"] > 50.0,
            str(final_left),
        )

        # 3) Giro a la derecha (rueda izquierda mas rapida -> theta < 0, y < 0).
        right_turn, _, _ = write_and_replay("right_turn", _make_turn_rows(False))
        final_right = right_turn["final"]
        check(
            "turn_right.sign",
            final_right["theta_deg"] < -0.5
            and final_right["y_mm"] < 0.0
            and final_right["x_mm"] > 50.0,
            str(final_right),
        )

        # 4) Bias inicial desde el primer gyro_bias.
        bias_rows = [
            {"left_mm": 0.0, "right_mm": 0.0, "gyro": 0.02, "gyro_bias": 0.02}
            for _ in range(20)
        ]
        biased, _, _ = write_and_replay("bias", bias_rows)
        check(
            "bias.initialized",
            abs(biased["final"]["gyro_bias_rads"] - 0.02) < 0.002
            and abs(biased["final"]["theta_deg"]) < 0.05,
            str(biased["final"]),
        )

        # 5) Subpasos ~1 ms: un intervalo >1 ms con pico de giro se interpola
        # y no se descarta por el gating de innovacion de 10 rad/s.
        peak_rows = []
        for index in range(11):
            gyro_value = 12.0 if index in (4, 5) else 0.0
            peak_rows.append(
                {
                    "left_mm": 0.0,
                    "right_mm": 0.0,
                    "gyro": gyro_value,
                    "dt_ms": 5.0,
                }
            )
        peak, _, _ = write_and_replay("gyro_peak", peak_rows)
        check(
            "substeps.count",
            peak["samples"] == 11
            and peak["substeps"] == 1 + 10 * 5,
            f"samples={peak['samples']} substeps={peak['substeps']}",
        )
        check(
            "substeps.gyro_peak_integrated",
            peak["final"]["theta_deg"] > 0.5,
            str(peak["final"]),
        )

        # 5b) Entrada 1 kHz preferente (`ekf_input`): dt/flags/ticks directos.
        input_rows = [
            {
                "t_ms": float(index),
                "dl_ticks": 0,
                "dr_ticks": 0,
                "gyro_rate": 1.0,
                "dt": 0.001,
                "flags": 1,
            }
            for index in range(21)
        ]
        odom_ref = [
            {"t_ms": 0.0, "pos_x": 0.0, "pos_y": 0.0, "angle": 0.0},
            {"t_ms": 20.0, "pos_x": 0.0, "pos_y": 0.0, "angle": 0.0},
        ]
        path_1k = base / "ekf_input_1khz.txt"
        path_1k.write_text(
            _synthetic_1khz_capture_text(input_rows, odom_ref), encoding="utf-8"
        )
        khz, khz_series, khz_replay = replay_file(path_1k, executable)
        check(
            "ekf_input.source",
            khz["input_source"] == "ekf_input_1khz",
            str(khz.get("input_source")),
        )
        check(
            "ekf_input.counts",
            khz["samples"] == 2 and khz["substeps"] == 21,
            f"samples={khz['samples']} substeps={khz['substeps']}",
        )
        check(
            "ekf_input.gyro_integrated",
            khz["final"]["theta_deg"] > 0.3,
            str(khz["final"]),
        )
        csv_1k = base / "ekf_input_1khz.csv"
        write_csv(csv_1k, khz_series, khz_replay, None)
        check(
            "ekf_input.csv",
            len(csv_1k.read_text(encoding="utf-8").splitlines()) == 3,
        )
        inactive_rows = [dict(row, flags=0) for row in input_rows]
        path_off = base / "ekf_input_1khz_inactive.txt"
        path_off.write_text(
            _synthetic_1khz_capture_text(inactive_rows, odom_ref), encoding="utf-8"
        )
        inactive, _, _ = replay_file(path_off, executable)
        check(
            "ekf_input.ready_flag",
            abs(inactive["final"]["theta_deg"]) < 0.05,
            str(inactive["final"]),
        )
        bias_ref = [dict(row, gyro_bias=0.05) for row in odom_ref]
        bias_input = [dict(row, gyro_rate=0.05) for row in input_rows]
        path_bias = base / "ekf_input_1khz_bias.txt"
        path_bias.write_text(
            _synthetic_1khz_capture_text(bias_input, bias_ref), encoding="utf-8"
        )
        biased_1k, _, _ = replay_file(path_bias, executable)
        check(
            "ekf_input.initial_bias",
            abs(biased_1k["initial_gyro_bias_rads"] - 0.05) < 1e-6
            and abs(biased_1k["final"]["theta_deg"]) < 0.05,
            str(biased_1k["final"]),
        )
        tail_rows = input_rows[:3]
        tail_odom = [
            {"t_ms": 0.0, "pos_x": 0.0, "pos_y": 0.0, "angle": 0.0},
            {"t_ms": 2.0, "pos_x": 0.0, "pos_y": 0.0, "angle": 0.0},
            {"t_ms": 5.0, "pos_x": 0.0, "pos_y": 0.0, "angle": 0.0},
        ]
        path_tail = base / "ekf_input_1khz_tail.txt"
        path_tail.write_text(
            _synthetic_1khz_capture_text(tail_rows, tail_odom), encoding="utf-8"
        )
        clipped, _, _ = replay_file(path_tail, executable)
        check(
            "ekf_input.tail_clipped",
            clipped["samples"] == 2
            and clipped["excluded_tail_samples"] == 1
            and clipped["substeps"] == 3,
            f"samples={clipped['samples']} excluded={clipped['excluded_tail_samples']}",
        )

        # O2: jitter de dt en la entrada 1 kHz (el integrador usa dt real).
        # F2-B2: los ticks de encoder acompañan a gyro_rate=1 rad/s para que el
        # residual giro<->encoder quede bajo el piso de la rampa suave (0,30
        # rad/s) y el test mida solo la integración con dt real, no la fusión.
        jitter_input = [
            {
                "t_ms": float(index),
                "dl_ticks": 0,
                "dr_ticks": 1 if index % 2 == 0 else 2,
                "gyro_rate": 1.0,
                "dt": 0.0007 if index % 2 == 0 else 0.0013,
                "flags": 1,
            }
            for index in range(60)
        ]
        jitter_odom = [
            {"t_ms": 0.0, "pos_x": 0.0, "pos_y": 0.0, "angle": 0.0},
            {"t_ms": 59.0, "pos_x": 0.0, "pos_y": 0.0, "angle": 0.0},
        ]
        path_jitter = base / "ekf_input_jitter.txt"
        path_jitter.write_text(
            _synthetic_1khz_capture_text(jitter_input, jitter_odom), encoding="utf-8"
        )
        jitter, _, _ = replay_file(path_jitter, executable)
        expected_deg = sum(row["dt"] for row in jitter_input) * 1.0 * 180.0 / math.pi
        check(
            "o2.jitter_dt",
            jitter["substeps"] == 60
            and abs(jitter["final"]["theta_deg"] - expected_deg) < 0.8,
            f"theta={jitter['final']['theta_deg']} esperado~{expected_deg:.2f}",
        )

        # O2: arco coherente giro/encoder (sin slip) y avance en curva.
        arc_input = [
            {
                "t_ms": float(index),
                "dl_ticks": 13,
                "dr_ticks": 15,
                "gyro_rate": 1.0,
                "dt": 0.001,
                "flags": 1,
            }
            for index in range(120)
        ]
        arc_odom = [
            {"t_ms": 0.0, "pos_x": 0.0, "pos_y": 0.0, "angle": 0.0},
            {"t_ms": 119.0, "pos_x": 0.0, "pos_y": 0.0, "angle": 0.0},
        ]
        path_arc = base / "ekf_input_arc.txt"
        path_arc.write_text(
            _synthetic_1khz_capture_text(arc_input, arc_odom), encoding="utf-8"
        )
        arc, _, _ = replay_file(path_arc, executable)
        check(
            "o2.arc",
            arc["final"]["theta_deg"] > 5.0
            and arc["final"]["y_mm"] > 5.0
            and arc["final"]["x_mm"] > 100.0
            and arc["final"]["slip"] is False,
            str(arc["final"]),
        )

        # O2: slip corrige bias del EKF (antes el crudo sesgaba la ventana).
        slip_input = [
            {
                "t_ms": float(index),
                "dl_ticks": 2,
                "dr_ticks": -1,
                "gyro_rate": 1.0,
                "dt": 0.001,
                "flags": 1,
            }
            for index in range(100)
        ]
        slip_odom = [
            {"t_ms": 0.0, "pos_x": 0.0, "pos_y": 0.0, "angle": 0.0, "gyro_bias": 1.0},
            {"t_ms": 99.0, "pos_x": 0.0, "pos_y": 0.0, "angle": 0.0, "gyro_bias": 1.0},
        ]
        path_slip = base / "ekf_input_slip_bias.txt"
        path_slip.write_text(
            _synthetic_1khz_capture_text(slip_input, slip_odom), encoding="utf-8"
        )
        slip_case, _, _ = replay_file(path_slip, executable)
        check(
            "o2.slip_bias_corrected",
            abs(slip_case["initial_gyro_bias_rads"] - 1.0) < 1e-6
            and slip_case["final"]["slip"] is False,
            str(slip_case["final"]),
        )

        # O2 pre-registrado: ZUPT no aprende bias durante giro en mano
        # (0,5 s a 0,5 rad/s con encoder=0) y sí converge con bias real +0,005.
        hand_rows = (
            [
                {
                    "t_ms": float(index), "dl_ticks": 0, "dr_ticks": 0,
                    "gyro_rate": 0.005, "dt": 0.001, "flags": 1,
                }
                for index in range(1000)
            ]
            + [
                {
                    "t_ms": float(index), "dl_ticks": 0, "dr_ticks": 0,
                    "gyro_rate": 0.5, "dt": 0.001, "flags": 1,
                }
                for index in range(1000, 1500)
            ]
            + [
                {
                    "t_ms": float(index), "dl_ticks": 0, "dr_ticks": 0,
                    "gyro_rate": 0.005, "dt": 0.001, "flags": 1,
                }
                for index in range(1500, 2000)
            ]
        )
        hand_ref = [
            {"t_ms": 0.0, "pos_x": 0.0, "pos_y": 0.0, "angle": 0.0, "gyro_bias": 0.0},
            {"t_ms": 1999.0, "pos_x": 0.0, "pos_y": 0.0, "angle": 0.0, "gyro_bias": 0.0},
        ]
        path_hand = base / "ekf_input_zupt_hand.txt"
        path_hand.write_text(
            _synthetic_1khz_capture_text(hand_rows, hand_ref), encoding="utf-8"
        )
        hand, _, _ = replay_file(path_hand, executable)
        check(
            "o2.zupt_hand_rotation",
            abs(hand["final"]["gyro_bias_rads"]) <= 0.02,
            str(hand["final"]),
        )

        real_bias_rows = [
            {
                "t_ms": float(index), "dl_ticks": 0, "dr_ticks": 0,
                "gyro_rate": 0.005, "dt": 0.001, "flags": 1 if index % 7 else 0,
            }
            for index in range(5000)
        ]
        real_bias_ref = [
            {"t_ms": 0.0, "pos_x": 0.0, "pos_y": 0.0, "angle": 0.0, "gyro_bias": 0.0},
            {"t_ms": 4999.0, "pos_x": 0.0, "pos_y": 0.0, "angle": 0.0, "gyro_bias": 0.0},
        ]
        path_real_bias = base / "ekf_input_zupt_real_bias.txt"
        path_real_bias.write_text(
            _synthetic_1khz_capture_text(real_bias_rows, real_bias_ref),
            encoding="utf-8",
        )
        real_bias, _, _ = replay_file(path_real_bias, executable)
        check(
            "o2.zupt_real_bias",
            abs(real_bias["final"]["gyro_bias_rads"] - 0.005) <= 0.01,
            str(real_bias["final"]),
        )

        # F2-B1: detector slip_fast con histéresis, fallback a encoder y reset.
        slip_fast_rows = (
            [
                {
                    "t_ms": float(index),
                    "dl_ticks": 0,
                    "dr_ticks": 0,
                    "gyro_rate": 5.0,
                    "dt": 0.001,
                    "flags": 1,
                }
                for index in range(50)
            ]
            + [
                {
                    "t_ms": float(index),
                    "dl_ticks": 0,
                    "dr_ticks": 0,
                    "gyro_rate": 0.0,
                    "dt": 0.001,
                    "flags": 1,
                }
                for index in range(50, 200)
            ]
        )
        slip_fast_odom = [
            {"t_ms": float(t), "pos_x": 0.0, "pos_y": 0.0, "angle": 0.0}
            for t in (0, 10, 60, 83, 84, 199)
        ]
        path_sf = base / "ekf_input_slip_fast.txt"
        path_sf.write_text(
            _synthetic_1khz_capture_text(slip_fast_rows, slip_fast_odom),
            encoding="utf-8",
        )
        sf_payload, sf_series, sf_replay = replay_file(path_sf, executable)
        sf_flags = [row["slip_fast"] for row in sf_replay]
        check(
            "slip_fast.hysteresis",
            sf_flags == [False, True, True, True, False, False],
            f"flags={sf_flags}",
        )
        # EMA τ=10 ms + confirmación 3 ciclos añaden ~6 ms de latencia al
        # detector; con 5 rad/s sintéticos el transitorio antes del fallback
        # queda en ~2,00° (sin fallback serían ~250° en 50 ms).
        check(
            "slip_fast.fallback_encoder",
            abs(sf_payload["final"]["theta_deg"]) < 3.0,
            str(sf_payload["final"]),
        )
        sf_csv = base / "ekf_input_slip_fast.csv"
        write_csv(sf_csv, sf_series, sf_replay, None)
        sf_lines = sf_csv.read_text(encoding="utf-8").splitlines()
        check(
            "slip_fast.csv",
            sf_lines[0].endswith("replay_slip_fast,log_x_mm,log_y_mm,log_theta_deg")
            and len(sf_lines) == len(slip_fast_odom) + 1,
            f"rows={len(sf_lines)}",
        )
        quiet_rows = [
            {
                "t_ms": float(index),
                "dl_ticks": 0,
                "dr_ticks": 0,
                "gyro_rate": 0.02,
                "dt": 0.001,
                "flags": 1,
            }
            for index in range(100)
        ]
        quiet_odom = [
            {"t_ms": 0.0, "pos_x": 0.0, "pos_y": 0.0, "angle": 0.0, "gyro_bias": 0.02},
            {"t_ms": 99.0, "pos_x": 0.0, "pos_y": 0.0, "angle": 0.0, "gyro_bias": 0.02},
        ]
        path_quiet = base / "ekf_input_slip_fast_bias.txt"
        path_quiet.write_text(
            _synthetic_1khz_capture_text(quiet_rows, quiet_odom),
            encoding="utf-8",
        )
        quiet_payload, _, quiet_replay = replay_file(path_quiet, executable)
        check(
            "slip_fast.no_false_positive_bias",
            not any(row["slip_fast"] for row in quiet_replay)
            and quiet_payload["final"]["slip_fast"] is False,
            str(quiet_payload["final"]),
        )
        # Remediación: piso de cuantización (residual ±2,5 rad/s alternante,
        # pico > entrada/salida crudas) no debe entrar ni mantener el latch.
        floor_noise_rows = [
            {
                "t_ms": float(index),
                "dl_ticks": 0,
                "dr_ticks": 0,
                "gyro_rate": 2.5 if index % 2 == 0 else -2.5,
                "dt": 0.001,
                "flags": 1,
            }
            for index in range(200)
        ]
        floor_noise_odom = [
            {"t_ms": 0.0, "pos_x": 0.0, "pos_y": 0.0, "angle": 0.0, "gyro_bias": 0.0},
            {"t_ms": 199.0, "pos_x": 0.0, "pos_y": 0.0, "angle": 0.0, "gyro_bias": 0.0},
        ]
        path_floor = base / "ekf_input_slip_fast_floor.txt"
        path_floor.write_text(
            _synthetic_1khz_capture_text(floor_noise_rows, floor_noise_odom),
            encoding="utf-8",
        )
        floor_payload, _, floor_replay = replay_file(path_floor, executable)
        check(
            "slip_fast.quantization_floor_no_entry",
            not any(row["slip_fast"] for row in floor_replay)
            and floor_payload["final"]["slip_fast"] is False,
            str(floor_payload["final"]),
        )
        release_rows = [
            {
                "t_ms": float(index),
                "dl_ticks": 0,
                "dr_ticks": 0,
                "gyro_rate": 5.0 if index < 50 else (2.5 if index % 2 == 0 else -2.5),
                "dt": 0.001,
                "flags": 1,
            }
            for index in range(200)
        ]
        release_odom = [
            {"t_ms": float(t), "pos_x": 0.0, "pos_y": 0.0, "angle": 0.0, "gyro_bias": 0.0}
            for t in (0, 10, 60, 120, 199)
        ]
        path_release = base / "ekf_input_slip_fast_release.txt"
        path_release.write_text(
            _synthetic_1khz_capture_text(release_rows, release_odom),
            encoding="utf-8",
        )
        _, _, release_replay = replay_file(path_release, executable)
        release_flags = [row["slip_fast"] for row in release_replay]
        check(
            "slip_fast.quantization_floor_release",
            release_flags == [False, True, True, False, False],
            f"flags={release_flags}",
        )
        sf_again, _, sf_replay_again = replay_file(path_sf, executable)
        check(
            "slip_fast.deterministic",
            sf_again == sf_payload
            and [row["slip_fast"] for row in sf_replay_again] == sf_flags,
        )

        # 6) Determinismo: misma entrada, mismo resultado.
        again, _, _ = write_and_replay("straight", _make_straight_rows())
        check("deterministic", again == straight)
        check("deterministic.series", again["final"] == straight["final"])

        # 7) Overrides de calibracion por flags.
        path = base / "straight.txt"
        flagged, _, _ = replay_file(
            path, executable, micrometers_per_tick=70.0, wheels_separation_mm=120.0
        )
        check(
            "calibration.flags",
            flagged["calibration"]["source"] == {
                "micrometers_per_tick": "flags",
                "wheels_separation_mm": "flags",
            }
            and abs(flagged["calibration"]["micrometers_per_tick"] - 70.0) < 1e-9,
            str(flagged["calibration"]),
        )

        # 8) CSV opcional.
        csv_path = base / "series.csv"
        csv_payload, csv_series, csv_replay = replay_file(path, executable)
        write_csv(csv_path, csv_series, csv_replay, None)
        csv_lines = csv_path.read_text(encoding="utf-8").splitlines()
        check(
            "csv.rows",
            len(csv_lines) == csv_payload["samples"] + 1
            and csv_lines[0].startswith("index,t_ms,dt_s,left_ticks,right_ticks"),
            f"rows={len(csv_lines)}",
        )

    if failures:
        print(f"ekf_replay self-test: FAIL ({cases - len(failures)}/{cases})")
        for failure in failures:
            print(f"  - {failure}")
        return 1
    print(f"ekf_replay self-test: PASS ({cases}/{cases})")
    return 0


def _parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Replay offline del EKF C real en host.")
    parser.add_argument("capture", nargs="?", type=Path)
    parser.add_argument("--json", type=Path, help="escribe el informe JSON")
    parser.add_argument("--csv", type=Path, help="escribe la serie CSV")
    parser.add_argument("--micrometers-per-tick", type=float)
    parser.add_argument("--wheels-separation-mm", type=float)
    parser.add_argument("--source", type=Path, help="odometry.c alternativo (snapshot O1)")
    parser.add_argument("--source-label", help="etiqueta de la fuente en el JSON")
    parser.add_argument("--self-test", action="store_true")
    return parser.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = _parse_args(argv)
    if args.self_test:
        return _selftest()
    if args.capture is None:
        print("falta la captura (o --self-test)", file=sys.stderr)
        return 2
    try:
        with tempfile.TemporaryDirectory(prefix="ekf-replay-") as folder:
            executable = compile_host(Path(folder), source_path=args.source)
            payload, series, replay = replay_file(
                args.capture,
                executable,
                micrometers_per_tick=args.micrometers_per_tick,
                wheels_separation_mm=args.wheels_separation_mm,
                source_path=args.source,
                source_label=args.source_label,
            )
            if args.csv is not None:
                write_csv(args.csv, series, replay, None)
    except (ReplayError, OSError, ValueError) as error:
        print(f"ekf_replay: FAIL ({error})", file=sys.stderr)
        return 2
    text = json.dumps(payload, indent=2, sort_keys=True) + "\n"
    if args.json is not None:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(text, encoding="utf-8")
        final = payload["final"]
        print(
            f"ekf_replay: PASS samples={payload['samples']} "
            f"final=({final['x_mm']:.1f},{final['y_mm']:.1f},{final['theta_deg']:.2f}deg) "
            f"json={args.json}"
        )
    else:
        print(text, end="")
    return 0


if __name__ == "__main__":
    sys.exit(main())

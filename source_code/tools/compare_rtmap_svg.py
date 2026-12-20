#!/usr/bin/env python3
"""Compara RTMAP con el SVG de la pista (F0/H3).

Lee el bloque RTMAP con `tools/debug_log.py` (clase `RtMap`), exige `valid=1`
con puntos, comprueba cierres de longitudes/muestras y compara el camino y los
sectores frente al SVG anclados en START y la tangente de START (sin escala
libre). Emparejamiento monótono por arco con tolerancia 150 mm. El anclaje
robot->SVG usa el offset de representacion START por defecto (47 mm, D19),
configurable con `--start-anchor-offset-mm`/`--no-start-anchor-offset`; no
modifica el RTMAP crudo ni los datos de captura.

Uso:
    python3 tools/compare_rtmap_svg.py <raw> [--svg PATH] [--json OUT]
    python3 tools/compare_rtmap_svg.py --self-test
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import tempfile
from pathlib import Path
from types import SimpleNamespace
from typing import Optional, Sequence

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import debug_log  # noqa: E402
import track_config  # noqa: E402
from compare_track_svg import CompareError, distance, match_sequences  # noqa: E402
from reconstruct_track_line import (  # noqa: E402
    START_ANCHOR_OFFSET_MM,
    Projector,
    frame_similarity,
    metadata_start_frame,
    resolve_start_anchor_offset,
    to_svg_down,
)
from track_fidelity import (  # noqa: E402
    _total_heading_deg,
    track_expected_total_heading_deg,
)
from track_import import load_track_auto  # noqa: E402

TOLERANCE_MM = 150.0
RTMAP_FIXTURE = TOOLS_DIR / "fixtures" / "rtmap_stream.txt"


class RtmError(ValueError):
    """Error de formato o de contenido del RTMAP."""


def _mean(values: Sequence[float]) -> Optional[float]:
    return sum(values) / len(values) if values else None


def analyze_rtmap(
    raw_path: Path,
    svg_path: Optional[Path] = None,
    start_anchor_offset_mm: Optional[float] = None,
    disabled: bool = False,
) -> dict:
    raw_path = Path(raw_path)
    resolved_svg = track_config.resolve(svg_path)
    try:
        log = debug_log.parse_file(raw_path)
    except OSError as error:
        raise RtmError(f"no se pudo leer {raw_path}: {error}") from error
    anchor_offset, anchor_source = resolve_start_anchor_offset(
        log.meta, explicit_mm=start_anchor_offset_mm, disabled=disabled
    )
    start_frame = metadata_start_frame(log.meta)
    rtmap = log.rtmap
    if not rtmap.header_present:
        raise RtmError(f"no hay bloque RTMAP en {raw_path}")
    if not rtmap.valid:
        raise RtmError(f"RTMAP valid=0 en {raw_path}; se exige valid=1 con puntos")
    if not rtmap.points:
        raise RtmError(f"RTMAP valid=1 sin puntos en {raw_path}")

    track = load_track_auto(resolved_svg)
    header = rtmap.header
    points = [
        (float(point["x_mm"]), float(point["y_mm"])) for point in rtmap.points
    ]
    points_path_length = sum(
        distance(points[index - 1], points[index]) for index in range(1, len(points))
    )
    sectors_length_sum = sum(
        float(sector.get("length_mm", 0)) for sector in rtmap.sectors
    )
    length_header = header.get("length_mm")
    samples_header = header.get("samples")
    samples_closure = (
        len(rtmap.points) - int(samples_header)
        if isinstance(samples_header, (int, float))
        else None
    )
    length_closure_sectors = (
        sectors_length_sum - float(length_header)
        if isinstance(length_header, (int, float))
        else None
    )
    length_closure_points = (
        points_path_length - float(length_header)
        if isinstance(length_header, (int, float))
        else None
    )

    sim = frame_similarity(track, anchor_offset)
    points_down = to_svg_down(points, sim)
    projector = Projector(track)
    projections = [projector.project(point) for point in points_down]
    residuals = [projection.distance_mm for projection in projections]
    theta = [float(point["theta_deg"]) for point in rtmap.points]
    total_heading = _total_heading_deg(theta)
    expected_heading = track_expected_total_heading_deg(track)
    error_end = distance(points_down[-1], track.end_point)

    marks = [
        SimpleNamespace(id=mark.id, offset_mm=float(mark.offset_mm))
        for mark in track.left_marks
    ]
    boundaries = []
    for sector_index, sector in enumerate(rtmap.sectors):
        entry = float(sector.get("entry_mm", 0))
        # La primera frontera de sector es START (entry=0), no una marca.
        if sector_index == 0 and entry <= 1.0:
            continue
        boundaries.append(
            SimpleNamespace(
                sector_index=sector_index,
                offset_mm=entry,
            )
        )
    pairs = match_sequences(marks, boundaries, TOLERANCE_MM)
    matched_mark_indexes = {mark_index for mark_index, _ in pairs}
    matched_boundary_indexes = {boundary_index for _, boundary_index in pairs}
    matches = [
        {
            "mark_id": marks[mark_index].id,
            "mark_offset_mm": marks[mark_index].offset_mm,
            "sector_index": boundaries[boundary_index].sector_index,
            "sector_entry_mm": boundaries[boundary_index].offset_mm,
            "delta_mm": boundaries[boundary_index].offset_mm - marks[mark_index].offset_mm,
        }
        for mark_index, boundary_index in pairs
    ]
    missing_marks = [
        mark.id
        for index, mark in enumerate(marks)
        if index not in matched_mark_indexes
    ]
    extra_sectors = [
        boundary.sector_index
        for index, boundary in enumerate(boundaries)
        if index not in matched_boundary_indexes
    ]

    return {
        "format": 1,
        "tool": "compare_rtmap_svg",
        "capture": str(raw_path),
        "svg": str(resolved_svg),
        "track_profile": track_config.profile(resolved_svg),
        "start_anchor_offset_mm": float(anchor_offset),
        "start_anchor_offset_source": anchor_source,
        "start_frame": start_frame,
        "rtmap": {
            "valid": bool(rtmap.valid),
            "gen": header.get("gen"),
            "interval_mm": header.get("interval_mm"),
            "samples_header": samples_header,
            "points_count": len(rtmap.points),
            "sectors_header": header.get("sectors"),
            "sectors_count": len(rtmap.sectors),
            "length_header_mm": length_header,
            "wheel_scale_x100": header.get("wheel_scale_x100"),
            "wheel_sep_x100": header.get("wheel_sep_x100"),
            "flags": header.get("flags"),
        },
        "sectors_length_sum_mm": sectors_length_sum,
        "points_path_length_mm": points_path_length,
        "length_closure_sectors_mm": length_closure_sectors,
        "length_closure_points_mm": length_closure_points,
        "samples_closure": samples_closure,
        "path": {
            "residual_mean_mm": _mean(residuals),
            "residual_max_mm": max(residuals) if residuals else None,
            "error_end_mm": error_end,
            "total_heading_deg": total_heading,
            "expected_total_heading_deg": expected_heading,
            "total_heading_error_deg": total_heading - expected_heading,
        },
        "sectors": {
            "svg_marks_expected": len(marks),
            "matched": len(pairs),
            "missing": len(marks) - len(matched_mark_indexes),
            "extra": len(boundaries) - len(matched_boundary_indexes),
            "tolerance_mm": TOLERANCE_MM,
            "matches": matches,
            "missing_marks": missing_marks,
            "extra_sectors": extra_sectors,
        },
        "warnings": list(rtmap.warnings),
    }


# ── Sintetico para self-test ────────────────────────────────────────────────
def _point_at(track, s: float):
    from bisect import bisect_right

    perimeter = track.perimeter_mm
    s = s % perimeter
    cumulative = track.cumulative
    index = min(bisect_right(cumulative, s) - 1, len(track.points) - 1)
    start = cumulative[index]
    end = cumulative[index + 1]
    span = end - start
    ratio = (s - start) / span if span > 0.0 else 0.0
    first = track.points[index]
    second = track.points[(index + 1) % len(track.points)]
    dx = second[0] - first[0]
    dy = second[1] - first[1]
    length = math.hypot(dx, dy)
    point = (first[0] + ratio * dx, first[1] + ratio * dy)
    tangent = (dx / length, dy / length) if length > 0 else (1.0, 0.0)
    return point, tangent


def _synthetic_rtmap_raw(
    track,
    start_anchor_offset_mm: float = START_ANCHOR_OFFSET_MM,
    metadata_frame: Optional[str] = None,
) -> str:
    sim = frame_similarity(track, start_anchor_offset_mm)
    start_s = track.start_s_mm
    header_length = int(round(track.lap_mm))
    points = []
    previous_heading = None
    heading_unwrapped = 0.0
    # Muestras cada 10 mm desde START hasta END.
    count = max(4, header_length // 10)
    for index in range(count + 1):
        s = start_s + track.lap_mm * index / count
        point_svg, tangent_svg = _point_at(track, s)
        up = (point_svg[0], -point_svg[1])
        dx = up[0] - sim.tx
        dy = up[1] - sim.ty
        c = math.cos(-sim.rotation_rad)
        srot = math.sin(-sim.rotation_rad)
        rx = c * dx - srot * dy
        ry = srot * dx + c * dy
        heading = math.atan2(-tangent_svg[1], tangent_svg[0]) - sim.rotation_rad
        if previous_heading is None:
            heading_unwrapped = 0.0
        else:
            delta = heading - previous_heading
            while delta > math.pi:
                delta -= 2.0 * math.pi
            while delta < -math.pi:
                delta += 2.0 * math.pi
            heading_unwrapped += delta
        previous_heading = heading
        points.append((rx, ry, math.degrees(heading_unwrapped)))

    entries = [0] + [int(round(mark.offset_mm)) for mark in track.left_marks]
    # Entradas estrictamente crecientes dentro de la vuelta.
    cleaned = []
    for entry in entries:
        if entry <= 0 or entry >= header_length:
            continue
        if cleaned and entry <= cleaned[-1]:
            continue
        cleaned.append(entry)
    entries = [0] + cleaned
    lengths = []
    for index, entry in enumerate(entries):
        next_entry = entries[index + 1] if index + 1 < len(entries) else header_length
        lengths.append(next_entry - entry)

    lines = [
        "# dump,begin,format=1,source=debug_sram,log_debug=1,records=0,dropped=0,"
        "flush_ok=1,wheel_scale_x100=6949,wheel_sep_x100=12564",
    ]
    if metadata_frame == "start_mark":
        lines.append(
            "# map,begin,format=1,source=robotracer,valid=1,frame=start_mark,"
            "start_distance_mm=0,end_distance_mm=0,start_x_mm=-47.00,"
            "start_y_mm=0.00,start_theta_deg=0.00,end_x_mm=0,end_y_mm=0,"
            "wheel_scale_centi=6949,wheel_separation_centi=12564"
        )
    lines += [
        f"# RTMAP valid=1 gen=1 interval_mm=10 samples={len(points)} "
        f"sectors={len(entries)} length_mm={header_length} heading_mrad=0 "
        "wheel_scale_x100=6949 wheel_sep_x100=12564 flags=0x0001",
        "# RT_SECTOR,idx,entry_mm,length_mm,entry_x_cm,entry_y_cm,"
        "entry_theta_ddeg,exit_x_cm,exit_y_cm,exit_theta_ddeg,heading_ddeg,"
        "radius_mm,chord_mm,samples,slip_count,flags,mean_omega_crads",
    ]
    for index, (entry, length) in enumerate(zip(entries, lengths)):
        lines.append(
            f"RT_SECTOR,{index},{entry},{length},0,0,0,0,0,0,0,0,0,0,0,0x0000,0"
        )
    lines.append("# RT_POINT,idx,x_mm,y_mm,theta_deg,omega_rads")
    for index, (x, y, theta) in enumerate(points):
        lines.append(f"RT_POINT,{index},{x:.4f},{y:.4f},{theta:.4f},0.000")
    lines.append("# dump,end,format=1,source=debug_sram")
    return "\n".join(lines) + "\n"


def _selftest() -> int:
    cases = 0
    failures: list[str] = []

    def check(name: str, condition: bool, detail: str = "") -> None:
        nonlocal cases
        cases += 1
        if not condition:
            failures.append(f"{name}: {detail}")

    # 1) Fixture RTMAP: cierres exactos de longitudes y muestras.
    if RTMAP_FIXTURE.exists():
        try:
            fixture = analyze_rtmap(RTMAP_FIXTURE)
            check(
                "fixture.rtmap_counts",
                fixture["rtmap"]["valid"]
                and fixture["rtmap"]["points_count"] == 120
                and fixture["rtmap"]["sectors_count"] == 6,
                str(fixture["rtmap"]),
            )
            check(
                "fixture.closures",
                fixture["samples_closure"] == 0
                and fixture["length_closure_sectors_mm"] == 0.0,
                f"samples={fixture['samples_closure']} len={fixture['length_closure_sectors_mm']}",
            )
        except Exception as error:  # noqa: BLE001
            check("fixture.analyze", False, str(error))
    else:
        check("fixture.exists", False, str(RTMAP_FIXTURE))

    svg_path = track_config.resolve()
    try:
        track = load_track_auto(svg_path)
    except Exception as error:  # noqa: BLE001
        print(f"compare_rtmap_svg self-test: FAIL (SVG: {error})")
        return 1

    with tempfile.TemporaryDirectory(prefix="compare-rtmap-") as folder:
        raw = Path(folder) / "synthetic-raw.txt"
        raw.write_text(_synthetic_rtmap_raw(track), encoding="utf-8")
        try:
            report = analyze_rtmap(raw, svg_path)
            check(
                "synthetic.offset_default",
                abs(report.get("start_anchor_offset_mm", -1.0) - START_ANCHOR_OFFSET_MM) < 1e-9
                and report.get("start_anchor_offset_source") == "legacy_default",
                f"{report.get('start_anchor_offset_mm')} {report.get('start_anchor_offset_source')}",
            )
            check(
                "synthetic.valid_and_counts",
                report["rtmap"]["valid"]
                and report["rtmap"]["points_count"] > 100
                and report["samples_closure"] == 0,
                str(report["rtmap"]),
            )
            check(
                "synthetic.length_closures",
                abs(report["length_closure_sectors_mm"]) < 1e-6
                and abs(report["length_closure_points_mm"]) < 25.0,
                f"sectors={report['length_closure_sectors_mm']} points={report['length_closure_points_mm']}",
            )
            check(
                "synthetic.path",
                report["path"]["residual_max_mm"] < 2.0
                and report["path"]["error_end_mm"] < 2.0
                and abs(report["path"]["total_heading_deg"] - 720.0) <= 2.0
                and abs(report["path"]["expected_total_heading_deg"] - 720.0) <= 2.0,
                str(report["path"]),
            )
            sectors = report["sectors"]
            check(
                "synthetic.sectors_24",
                sectors["svg_marks_expected"] == 24
                and sectors["matched"] == 24
                and sectors["missing"] == 0
                and sectors["extra"] == 0
                and sectors["tolerance_mm"] == 150.0,
                str(sectors),
            )
        except Exception as error:  # noqa: BLE001
            check("synthetic.analyze", False, str(error))

        # D21: captura nueva (frame=start_mark) -> offset 0 sin doble correccion.
        new_raw = Path(folder) / "synthetic-d21-raw.txt"
        new_raw.write_text(
            _synthetic_rtmap_raw(track, 0.0, metadata_frame="start_mark"),
            encoding="utf-8",
        )
        try:
            new_report = analyze_rtmap(new_raw, svg_path)
            check(
                "d21.new_frame_offset_0",
                new_report.get("start_anchor_offset_mm") == 0.0
                and new_report.get("start_anchor_offset_source")
                == "metadata:frame=start_mark"
                and new_report.get("start_frame") == "start_mark",
                f"{new_report.get('start_anchor_offset_mm')} "
                f"{new_report.get('start_anchor_offset_source')}",
            )
            check(
                "d21.new_frame_aligned_path",
                new_report["path"]["residual_max_mm"] < 2.0
                and new_report["path"]["error_end_mm"] < 2.0
                and new_report["sectors"]["matched"] == 24,
                f"max={new_report['path']['residual_max_mm']:.2f} "
                f"end={new_report['path']['error_end_mm']:.2f}",
            )
            override_report = analyze_rtmap(
                new_raw, svg_path, START_ANCHOR_OFFSET_MM
            )
            check(
                "d21.new_explicit_override",
                override_report.get("start_anchor_offset_mm")
                == START_ANCHOR_OFFSET_MM
                and override_report.get("start_anchor_offset_source")
                == "flag:start_anchor_offset_mm"
                and override_report["path"]["residual_max_mm"]
                > new_report["path"]["residual_max_mm"] + 5.0,
                f"offset={override_report.get('start_anchor_offset_mm')} "
                f"max={override_report['path']['residual_max_mm']:.2f}",
            )
        except Exception as error:  # noqa: BLE001
            check("d21.new_frame", False, str(error))

        # valid=0 y RTMAP ausente: error claro y codigo !=0.
        import contextlib
        import io

        invalid = Path(folder) / "invalid.txt"
        invalid.write_text(
            "# dump,begin,format=1,source=debug_sram\n# RTMAP valid=0\n"
            "# dump,end,format=1,source=debug_sram\n",
            encoding="utf-8",
        )
        stderr = io.StringIO()
        with contextlib.redirect_stderr(stderr):
            code_invalid = main([str(invalid), "--svg", str(svg_path)])
        check(
            "invalid.valid0",
            code_invalid != 0 and "valid=0" in stderr.getvalue(),
            f"rc={code_invalid} err={stderr.getvalue().strip()}",
        )
        absent = Path(folder) / "absent.txt"
        absent.write_text(
            "# dump,begin,format=1,source=debug_sram\n"
            "# dump,end,format=1,source=debug_sram\n",
            encoding="utf-8",
        )
        stderr = io.StringIO()
        with contextlib.redirect_stderr(stderr):
            code_absent = main([str(absent), "--svg", str(svg_path)])
        check(
            "absent.error",
            code_absent != 0 and "RTMAP" in stderr.getvalue(),
            f"rc={code_absent} err={stderr.getvalue().strip()}",
        )
        empty = Path(folder) / "empty.txt"
        empty.write_text(
            "# RTMAP valid=1 gen=1 interval_mm=10 samples=0 sectors=0 "
            "length_mm=0 heading_mrad=0 wheel_scale_x100=6949 "
            "wheel_sep_x100=12564 flags=0x0001\n",
            encoding="utf-8",
        )
        stderr = io.StringIO()
        with contextlib.redirect_stderr(stderr):
            code_empty = main([str(empty), "--svg", str(svg_path)])
        check(
            "empty.no_points",
            code_empty != 0 and "sin puntos" in stderr.getvalue(),
            f"rc={code_empty} err={stderr.getvalue().strip()}",
        )

    if failures:
        print(f"compare_rtmap_svg self-test: FAIL ({cases - len(failures)}/{cases})")
        for failure in failures:
            print(f"  - {failure}")
        return 1
    print(f"compare_rtmap_svg self-test: PASS ({cases}/{cases})")
    return 0


def _parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Compara RTMAP con el SVG.")
    parser.add_argument("raw", nargs="?", type=Path)
    parser.add_argument("--svg", type=Path)
    parser.add_argument("--json", type=Path, help="escribe el informe JSON")
    anchor_group = parser.add_mutually_exclusive_group()
    anchor_group.add_argument(
        "--start-anchor-offset-mm",
        type=float,
        default=None,
        help=(
            "offset de anclaje robot->SVG (mm) hacia atras desde START a lo "
            "largo de su tangente; afecta a pose/linea/RTMAP al comparar sin "
            "cambiar los datos crudos (defecto auto: 0 si # map,begin "
            "frame=start_mark/start_x=-47; "
            f"{START_ANCHOR_OFFSET_MM:.1f} en capturas antiguas)"
        ),
    )
    anchor_group.add_argument(
        "--no-start-anchor-offset",
        action="store_true",
        help="desactiva el offset de anclaje START (equivalente a offset 0)",
    )
    parser.add_argument("--self-test", action="store_true")
    return parser.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = _parse_args(argv)
    if args.self_test:
        return _selftest()
    if args.raw is None:
        print("falta la captura raw (o --self-test)", file=sys.stderr)
        return 2
    try:
        payload = analyze_rtmap(
            args.raw,
            args.svg,
            args.start_anchor_offset_mm,
            disabled=args.no_start_anchor_offset,
        )
    except (RtmError, CompareError, OSError, ValueError) as error:
        print(f"compare_rtmap_svg: FAIL ({error})", file=sys.stderr)
        return 2
    text = json.dumps(payload, indent=2, sort_keys=True) + "\n"
    if args.json is not None:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(text, encoding="utf-8")
        print(
            f"compare_rtmap_svg: PASS capture={args.raw} points={payload['rtmap']['points_count']} "
            f"sectors={payload['sectors']['matched']}/{payload['sectors']['svg_marks_expected']} "
            f"residual_max={payload['path']['residual_max_mm']:.1f}mm "
            f"json={args.json}"
        )
    else:
        print(text, end="")
    return 0


if __name__ == "__main__":
    sys.exit(main())

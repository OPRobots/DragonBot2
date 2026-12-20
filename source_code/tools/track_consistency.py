#!/usr/bin/env python3
"""Consistencia geometrica entre N capturas (F0/H2).

Obtiene `line_points_svg` de cada captura con
`reconstruct_track_line.analyze(..., include_points=True)` y calcula, para cada
par, la distancia simetrica punto-a-polilinea (cada punto de A al segmento mas
cercano de B y viceversa). Agrega RMS, p95 y maximo; `--assert` exige los
umbrales del contrato D7: RMS<=50, p95<=80, max<=150 mm.

Uso:
    python3 tools/track_consistency.py <captura>... [--svg PATH] [--json OUT]
                                       [--start-anchor-offset-mm MM |
                                        --no-start-anchor-offset]
                                       [--assert] [--self-test]

El offset de anclaje START se resuelve igual que en `reconstruct_track_line`:
auto (0 si `# map,begin` trae `frame=start_mark`/`start_x=-47`; 47 legacy),
override explicito con `--start-anchor-offset-mm` o desactivado con
`--no-start-anchor-offset`.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from itertools import combinations
from pathlib import Path
from typing import Optional, Sequence

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import track_config  # noqa: E402
from compare_track_svg import CompareError  # noqa: E402
from reconstruct_track_line import (  # noqa: E402
    FIRST_CURVE_MM,
    ArrayGeometry,
    InstrumentError,
    Projector,
    analyze,
    load_capture,
    metadata_start_frame,
    prepare_capture,
    resolve_start_anchor_offset,
    window,
)
from track_import import load_track_auto  # noqa: E402

RMS_MAX_MM = 50.0
P95_MAX_MM = 80.0
MAX_MAX_MM = 150.0
THRESHOLDS = {
    "rms_max_mm": RMS_MAX_MM,
    "p95_max_mm": P95_MAX_MM,
    "max_max_mm": MAX_MAX_MM,
}
GRID_CELL_MM = 100.0


def _percentile(values: Sequence[float], fraction: float) -> float:
    ordered = sorted(values)
    if len(ordered) == 1:
        return ordered[0]
    position = (len(ordered) - 1) * fraction
    low = math.floor(position)
    high = math.ceil(position)
    if low == high:
        return ordered[low]
    weight = position - low
    return ordered[low] * (1.0 - weight) + ordered[high] * weight


def _point_segment_distance(
    point: tuple[float, float],
    first: tuple[float, float],
    second: tuple[float, float],
) -> float:
    vx = second[0] - first[0]
    vy = second[1] - first[1]
    length_sq = vx * vx + vy * vy
    if length_sq <= 0.0:
        return math.hypot(point[0] - first[0], point[1] - first[1])
    ratio = ((point[0] - first[0]) * vx + (point[1] - first[1]) * vy) / length_sq
    ratio = max(0.0, min(1.0, ratio))
    qx = first[0] + ratio * vx
    qy = first[1] + ratio * vy
    return math.hypot(point[0] - qx, point[1] - qy)


class PolylineIndex:
    """Distancia al segmento mas cercano con rejilla espacial (misma idea que Projector)."""

    def __init__(self, points: Sequence[tuple[float, float]], cell_mm: float = GRID_CELL_MM):
        self.points = [(float(x), float(y)) for x, y in points]
        self.cell = cell_mm
        self.segments: list[tuple[tuple[float, float], tuple[float, float]]] = [
            (self.points[i - 1], self.points[i]) for i in range(1, len(self.points))
        ]
        self.grid: dict[tuple[int, int], list[int]] = {}
        if self.segments:
            for index, (first, second) in enumerate(self.segments):
                x0, x1 = sorted((first[0], second[0]))
                y0, y1 = sorted((first[1], second[1]))
                for gx in range(int(math.floor(x0 / cell_mm)), int(math.floor(x1 / cell_mm)) + 1):
                    for gy in range(int(math.floor(y0 / cell_mm)), int(math.floor(y1 / cell_mm)) + 1):
                        self.grid.setdefault((gx, gy), []).append(index)
            xs = [p[0] for p in self.points]
            ys = [p[1] for p in self.points]
            span = max(max(xs) - min(xs), max(ys) - min(ys), cell_mm)
            self.max_ring = int(span / cell_mm) + 2
        else:
            self.max_ring = 0

    def distance(self, point: tuple[float, float]) -> float:
        if not self.points:
            raise ValueError("polilinea vacia")
        if not self.segments:
            return min(
                math.hypot(point[0] - p[0], point[1] - p[1]) for p in self.points
            )
        if len(self.segments) <= 8:
            return min(
                _point_segment_distance(point, first, second)
                for first, second in self.segments
            )
        cell_x = int(math.floor(point[0] / self.cell))
        cell_y = int(math.floor(point[1] / self.cell))
        seen: set[int] = set()
        best = math.inf
        for ring in range(0, self.max_ring + 1):
            for gx, gy in self._ring_cells(cell_x, cell_y, ring):
                for index in self.grid.get((gx, gy), ()):  # type: ignore[arg-type]
                    if index in seen:
                        continue
                    seen.add(index)
                    first, second = self.segments[index]
                    candidate = _point_segment_distance(point, first, second)
                    if candidate < best:
                        best = candidate
            if best <= ring * self.cell:
                return best
        if best < math.inf:
            return best
        return min(
            _point_segment_distance(point, first, second)
            for first, second in self.segments
        )

    @staticmethod
    def _ring_cells(cx: int, cy: int, ring: int):
        if ring == 0:
            yield (cx, cy)
            return
        for offset in range(-ring, ring + 1):
            yield (cx + offset, cy - ring)
            yield (cx + offset, cy + ring)
        for offset in range(-ring + 1, ring):
            yield (cx - ring, cy + offset)
            yield (cx + ring, cy + offset)


def symmetric_distances(
    first: Sequence[tuple[float, float]],
    second: Sequence[tuple[float, float]],
) -> list[float]:
    index_first = PolylineIndex(first)
    index_second = PolylineIndex(second)
    distances = [index_second.distance(point) for point in first]
    distances.extend(index_first.distance(point) for point in second)
    return distances


def _pair_report(
    label_a: str,
    label_b: str,
    first: Sequence[tuple[float, float]],
    second: Sequence[tuple[float, float]],
) -> dict:
    distances = symmetric_distances(first, second)
    if not distances:
        raise ValueError("sin puntos para comparar")
    rms = math.sqrt(sum(value * value for value in distances) / len(distances))
    p95 = _percentile(distances, 0.95)
    maximum = max(distances)
    passed = (
        rms <= RMS_MAX_MM and p95 <= P95_MAX_MM and maximum <= MAX_MAX_MM
    )
    return {
        "a": label_a,
        "b": label_b,
        "samples": len(distances),
        "rms_mm": rms,
        "p95_mm": p95,
        "max_mm": maximum,
        "pass": passed,
    }


def build_report(
    captures: Sequence[Path],
    line_sets: Sequence[Sequence[tuple[float, float]]],
    svg_path: Optional[Path] = None,
) -> dict:
    if len(line_sets) < 2:
        raise ValueError("se necesitan al menos 2 capturas")
    pairs = []
    for index_a, index_b in combinations(range(len(line_sets)), 2):
        pairs.append(
            _pair_report(
                str(captures[index_a]),
                str(captures[index_b]),
                line_sets[index_a],
                line_sets[index_b],
            )
        )
    worst_pair = max(pairs, key=lambda item: (item["max_mm"], item["rms_mm"]))
    worst = {
        "a": worst_pair["a"],
        "b": worst_pair["b"],
        "samples": worst_pair["samples"],
        "rms_mm": worst_pair["rms_mm"],
        "p95_mm": worst_pair["p95_mm"],
        "max_mm": worst_pair["max_mm"],
    }
    passed = all(pair["pass"] for pair in pairs)
    return {
        "format": 1,
        "tool": "track_consistency",
        "svg": str(track_config.resolve(svg_path)),
        "captures": [str(path) for path in captures],
        "pairs": pairs,
        "worst": worst,
        "thresholds": dict(THRESHOLDS),
        "pass": passed,
    }


def assert_exit_code(report: dict) -> int:
    return 0 if report.get("pass") else 1


def line_points_from_capture(
    capture_path: Path,
    track,
    projector: Projector,
    frame_out: Optional[dict] = None,
    start_anchor_offset_mm: Optional[float] = None,
    no_start_anchor_offset: bool = False,
) -> list[tuple[float, float]]:
    data, meta = load_capture(Path(capture_path))
    capture = prepare_capture(data, meta)
    rows = window(capture)
    anchor_offset, anchor_source = resolve_start_anchor_offset(
        meta,
        explicit_mm=start_anchor_offset_mm,
        disabled=no_start_anchor_offset,
    )
    start_frame = metadata_start_frame(meta)
    if frame_out is not None:
        frame_out.update(
            {
                "capture": str(capture_path),
                "start_anchor_offset_mm": float(anchor_offset),
                "start_anchor_offset_source": anchor_source,
                "start_frame": start_frame,
            }
        )
    metrics = analyze(
        rows,
        track,
        projector,
        ArrayGeometry(),
        FIRST_CURVE_MM,
        line_frame=True,
        include_points=True,
        start_anchor_offset_mm=anchor_offset,
        start_anchor_source=anchor_source,
        start_frame=start_frame,
    )
    points = metrics.get("line_points_svg")
    if not points:
        raise InstrumentError(f"la captura {capture_path} no devolvio line_points_svg")
    return [(float(x), float(y)) for x, y in points]


def run_consistency(
    paths: Sequence[Path],
    svg_path: Optional[Path] = None,
    start_anchor_offset_mm: Optional[float] = None,
    no_start_anchor_offset: bool = False,
) -> dict:
    resolved_svg = track_config.resolve(svg_path)
    track = load_track_auto(resolved_svg)
    projector = Projector(track)
    frames: list[dict] = []
    line_sets = []
    for path in paths:
        frame: dict = {}
        line_sets.append(
            line_points_from_capture(
                Path(path),
                track,
                projector,
                frame,
                start_anchor_offset_mm=start_anchor_offset_mm,
                no_start_anchor_offset=no_start_anchor_offset,
            )
        )
        frames.append(frame)
    report = build_report(paths, line_sets, resolved_svg)
    report["start_frames"] = frames
    return report


def _selftest() -> int:
    cases = 0
    failures: list[str] = []

    def check(name: str, condition: bool, detail: str = "") -> None:
        nonlocal cases
        cases += 1
        if not condition:
            failures.append(f"{name}: {detail}")

    line = [(0.0, 0.0), (50.0, 0.0), (100.0, 0.0)]
    check(
        "identical",
        max(symmetric_distances(line, line)) == 0.0,
        str(max(symmetric_distances(line, line))),
    )
    shifted = [(x, y + 10.0) for x, y in line]
    distances = symmetric_distances(line, shifted)
    check(
        "parallel_offset_10mm",
        all(abs(value - 10.0) < 1e-9 for value in distances),
        f"min={min(distances)} max={max(distances)}",
    )
    report = build_report(
        [Path("a"), Path("b")], [line, shifted], Path("dummy.svg")
    )
    check(
        "pair_metrics",
        abs(report["pairs"][0]["rms_mm"] - 10.0) < 1e-9
        and abs(report["pairs"][0]["p95_mm"] - 10.0) < 1e-9
        and abs(report["pairs"][0]["max_mm"] - 10.0) < 1e-9,
        str(report["pairs"][0]),
    )
    check("thresholds", report["thresholds"] == {
        "rms_max_mm": 50.0,
        "p95_max_mm": 80.0,
        "max_max_mm": 150.0,
    }, str(report["thresholds"]))
    check("pass_at_10mm", report["pass"] is True and assert_exit_code(report) == 0)

    far = [(x, y + 120.0) for x, y in line]
    fail_report = build_report([Path("a"), Path("c")], [line, far])
    check(
        "fail_thresholds",
        fail_report["pass"] is False
        and fail_report["pairs"][0]["rms_mm"] > 50.0
        and assert_exit_code(fail_report) == 1,
        str(fail_report["pairs"][0]),
    )
    # Simetria: un punto lejano de A no debe quedar oculto por B.
    short = [(0.0, 0.0), (100.0, 0.0)]
    long = [(0.0, 0.0), (100.0, 0.0), (400.0, 0.0)]
    symmetric = symmetric_distances(short, long)
    check(
        "symmetric_both_directions",
        len(symmetric) == 5 and abs(max(symmetric) - 300.0) < 1e-9,
        str(sorted(symmetric)),
    )
    outlier_report = build_report([Path("a"), Path("d")], [short, long])
    check(
        "outlier_fails_max",
        outlier_report["pass"] is False
        and outlier_report["worst"]["max_mm"] > 150.0,
        str(outlier_report["worst"]),
    )
    check(
        "worst_pair",
        outlier_report["worst"]["a"].endswith("a")
        and outlier_report["worst"]["b"].endswith("d"),
        str(outlier_report["worst"]),
    )

    # D21: resolucion de offset y propagacion desde flags hasta analyze.
    legacy_meta = {"map_begin": {"start_x_mm": "0", "start_y_mm": "0"}}
    d21_meta = {
        "map_begin": {
            "frame": "start_mark",
            "start_x_mm": "-47.00",
            "start_y_mm": "0.00",
        }
    }
    check(
        "d21_legacy_47",
        resolve_start_anchor_offset(legacy_meta) == (47.0, "legacy_default"),
        str(resolve_start_anchor_offset(legacy_meta)),
    )
    check(
        "d21_frame_zero",
        resolve_start_anchor_offset(d21_meta) == (0.0, "metadata:frame=start_mark"),
        str(resolve_start_anchor_offset(d21_meta)),
    )
    check(
        "d21_explicit_override",
        resolve_start_anchor_offset(legacy_meta, explicit_mm=12.5)
        == (12.5, "flag:start_anchor_offset_mm"),
        str(resolve_start_anchor_offset(legacy_meta, explicit_mm=12.5)),
    )
    check(
        "d21_disabled",
        resolve_start_anchor_offset(legacy_meta, disabled=True)
        == (0.0, "flag:no_start_anchor_offset"),
        str(resolve_start_anchor_offset(legacy_meta, disabled=True)),
    )

    module = sys.modules[__name__]
    originals = {
        name: getattr(module, name)
        for name in ("load_capture", "prepare_capture", "window", "analyze")
    }
    calls: list[dict] = []
    try:
        current_meta = {"value": legacy_meta}

        def fake_load_capture(_path):
            return {}, current_meta["value"]

        def fake_prepare_capture(data, _meta):
            return data

        def fake_window(capture):
            return capture

        def fake_analyze(rows, track, projector, geometry, first_curve, **kwargs):
            calls.append(kwargs)
            return {"line_points_svg": [(0.0, 0.0), (1.0, 0.0)]}

        module.load_capture = fake_load_capture
        module.prepare_capture = fake_prepare_capture
        module.window = fake_window
        module.analyze = fake_analyze

        frame_legacy: dict = {}
        line_points_from_capture(
            Path("legacy"), None, None, frame_legacy
        )
        current_meta["value"] = d21_meta
        frame_d21: dict = {}
        line_points_from_capture(Path("d21"), None, None, frame_d21)
        frame_explicit: dict = {}
        line_points_from_capture(
            Path("explicit"), None, None, frame_explicit, start_anchor_offset_mm=12.5
        )
        frame_disabled: dict = {}
        line_points_from_capture(
            Path("disabled"),
            None,
            None,
            frame_disabled,
            no_start_anchor_offset=True,
        )
    finally:
        for name, original in originals.items():
            setattr(module, name, original)

    check(
        "propagate_legacy_47",
        len(calls) > 0
        and calls[0].get("start_anchor_offset_mm") == 47.0
        and calls[0].get("start_anchor_source") == "legacy_default"
        and frame_legacy.get("start_frame") == "legacy",
        f"{calls[:1]} {frame_legacy}",
    )
    check(
        "propagate_d21_zero",
        len(calls) > 1
        and calls[1].get("start_anchor_offset_mm") == 0.0
        and calls[1].get("start_anchor_source") == "metadata:frame=start_mark"
        and frame_d21.get("start_frame") == "start_mark",
        f"{calls[1:2]} {frame_d21}",
    )
    check(
        "propagate_explicit_override",
        len(calls) > 2
        and calls[2].get("start_anchor_offset_mm") == 12.5
        and calls[2].get("start_anchor_source") == "flag:start_anchor_offset_mm",
        f"{calls[2:3]} {frame_explicit}",
    )
    check(
        "propagate_disabled",
        len(calls) > 3
        and calls[3].get("start_anchor_offset_mm") == 0.0
        and calls[3].get("start_anchor_source") == "flag:no_start_anchor_offset",
        f"{calls[3:4]} {frame_disabled}",
    )

    args_explicit = _parse_args(
        ["a", "b", "--start-anchor-offset-mm", "12.5"]
    )
    args_disabled = _parse_args(["a", "b", "--no-start-anchor-offset"])
    mutually_exclusive = False
    import contextlib
    import io

    try:
        with contextlib.redirect_stderr(io.StringIO()):
            _parse_args(
                ["a", "b", "--start-anchor-offset-mm", "12.5", "--no-start-anchor-offset"]
            )
    except SystemExit:
        mutually_exclusive = True
    check(
        "cli_anchor_flags",
        args_explicit.start_anchor_offset_mm == 12.5
        and args_explicit.no_start_anchor_offset is False
        and args_disabled.start_anchor_offset_mm is None
        and args_disabled.no_start_anchor_offset is True
        and mutually_exclusive,
        f"{args_explicit} {args_disabled} mutex={mutually_exclusive}",
    )

    if failures:
        print(f"track_consistency self-test: FAIL ({cases - len(failures)}/{cases})")
        for failure in failures:
            print(f"  - {failure}")
        return 1
    print(f"track_consistency self-test: PASS ({cases}/{cases})")
    return 0


def _parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Consistencia entre capturas (linea reconstruida).")
    parser.add_argument("captures", nargs="*", type=Path)
    parser.add_argument("--svg", type=Path)
    parser.add_argument("--json", type=Path, help="escribe el informe JSON")
    parser.add_argument("--assert", dest="assert_only", action="store_true", help="sale 1 si no cumple RMS/p95/max")
    anchor_group = parser.add_mutually_exclusive_group()
    anchor_group.add_argument(
        "--start-anchor-offset-mm",
        type=float,
        default=None,
        help=(
            "offset de anclaje robot->SVG (mm), igual que en "
            "reconstruct_track_line (defecto auto: 0 si # map,begin "
            "frame=start_mark/start_x=-47; 47 en capturas antiguas)"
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
    if len(args.captures) < 2:
        print("uso: track_consistency.py <captura> <captura> [...]", file=sys.stderr)
        return 2
    try:
        report = run_consistency(
            args.captures,
            args.svg,
            start_anchor_offset_mm=args.start_anchor_offset_mm,
            no_start_anchor_offset=args.no_start_anchor_offset,
        )
    except (InstrumentError, CompareError, ValueError, OSError) as error:
        print(f"track_consistency: FAIL ({error})", file=sys.stderr)
        return 2
    text = json.dumps(report, indent=2, sort_keys=True) + "\n"
    if args.json is not None:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(text, encoding="utf-8")
    else:
        print(text, end="")
    worst = report["worst"]
    status = "PASS" if report["pass"] else "FAIL"
    print(
        f"track_consistency: {status} pairs={len(report['pairs'])} "
        f"worst_rms={worst['rms_mm']:.1f}mm "
        f"worst_p95={worst['p95_mm']:.1f}mm "
        f"worst_max={worst['max_mm']:.1f}mm",
        file=sys.stderr,
    )
    if args.assert_only:
        return assert_exit_code(report)
    return 0


if __name__ == "__main__":
    sys.exit(main())

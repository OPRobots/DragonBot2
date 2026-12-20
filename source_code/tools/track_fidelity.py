#!/usr/bin/env python3
"""Fidelidad de la vuelta reconstruida frente al SVG (F0/H1).

Mide, en un marco anclado al START y a su tangente (sin escala libre):
- linea reconstruida (`line_offset` -> array -> `pose + Rot(theta)*sensor`),
- pose del eje bruta y con lever del array (`R(theta)*(111.6,0)`),
- winding total (giro acumulado, objetivo +-720 en exotic) y `d_theta` envuelto,
- marcas izquierdas emparejadas con `MAX_FIRST_MARK_MM` (150 mm).

Reutiliza `parse_odometry_log`, `track_import`, `track_config` y
`reconstruct_track_line`; no modifica firmware ni capturas.

Uso:
    python3 tools/track_fidelity.py <captura> [--svg PATH] [--json OUT]
    python3 tools/track_fidelity.py --self-test
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import tempfile
from bisect import bisect_right
from pathlib import Path
from typing import Optional, Sequence

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import track_config  # noqa: E402
from compare_track_svg import CompareError  # noqa: E402
from parse_odometry_log import MAX_GAP_MS  # noqa: E402
from reconstruct_track_line import (  # noqa: E402
    ARRAY_CENTER_MM,
    FIRST_CURVE_MM,
    MAX_FIRST_MARK_MM,
    START_ANCHOR_OFFSET_MM,
    ArrayGeometry,
    InstrumentError,
    Projector,
    analyze,
    frame_similarity,
    load_capture,
    metadata_start_frame,
    prepare_capture,
    resolve_start_anchor_offset,
    robot_points,
    to_svg_down,
    window,
)
from track_import import load_track_auto  # noqa: E402

DEFAULT_MARKS_TOLERANCE_MM = 150.0


def _wrap_deg(angle: float) -> float:
    return (angle + 180.0) % 360.0 - 180.0


def _mean(values: Sequence[float]) -> Optional[float]:
    return sum(values) / len(values) if values else None


def _total_heading_deg(angles_deg: Sequence[float]) -> float:
    """Giro acumulado sin envolver, tolerando tanto angulos continuos como +-180."""
    if not angles_deg:
        return 0.0
    total = 0.0
    previous = angles_deg[0]
    for value in angles_deg[1:]:
        delta = value - previous
        # Si el log viniera envuelto a +-180, el salto grande se recupera.
        if delta > 180.0 or delta < -180.0:
            delta = _wrap_deg(delta)
        total += delta
        previous = value
    return total


def track_expected_total_heading_deg(track) -> float:
    """Winding total del anillo SVG en el marco de `frame_similarity`.

    Se suman los giros de tangente de todos los segmentos del anillo cerrado;
    el resultado es independiente de START y coincide con el giro de la vuelta
    START->END (ambos extremos estan sobre la misma recta). Para exotic da
    +720 grados; no se deriva de la captura.
    """
    sim = frame_similarity(track)
    points = track.points
    count = len(points)
    if count < 3:
        return 0.0
    angles: list[float] = []
    for index in range(count):
        first = points[index]
        second = points[(index + 1) % count]
        dx = second[0] - first[0]
        dy = second[1] - first[1]
        if dx == 0.0 and dy == 0.0:
            continue
        # SVG y-abajo -> marco y-arriba del robot: (dx, -dy), luego -start_heading.
        angles.append(math.atan2(-dy, dx) - sim.rotation_rad)
    if len(angles) < 3:
        return 0.0
    total = 0.0
    for index in range(len(angles)):
        delta = angles[(index + 1) % len(angles)] - angles[index]
        while delta > math.pi:
            delta -= 2.0 * math.pi
        while delta < -math.pi:
            delta += 2.0 * math.pi
        total += delta
    return math.degrees(total)


def _pose_with_lever_down(
    rows: dict,
    track,
    start_anchor_offset_mm: float = START_ANCHOR_OFFSET_MM,
):
    """Pose del eje + lever del array (pose + Rot(theta)*(111.6,0)) en SVG."""
    sim = frame_similarity(track, start_anchor_offset_mm)
    points = []
    for x, y, theta_deg in zip(rows["x"], rows["y"], rows["theta_deg"]):
        theta = math.radians(theta_deg)
        points.append(
            (
                x + math.cos(theta) * ARRAY_CENTER_MM,
                y + math.sin(theta) * ARRAY_CENTER_MM,
            )
        )
    return to_svg_down(points, sim)


def analyze_capture(
    capture_path: Path,
    svg_path: Optional[Path] = None,
    start_anchor_offset_mm: Optional[float] = None,
    disabled: bool = False,
) -> dict:
    resolved_svg = track_config.resolve(svg_path)
    track = load_track_auto(resolved_svg)
    data, meta = load_capture(Path(capture_path))
    capture = prepare_capture(data, meta)
    rows = window(capture)
    anchor_offset, anchor_source = resolve_start_anchor_offset(
        meta, explicit_mm=start_anchor_offset_mm, disabled=disabled
    )
    start_frame = metadata_start_frame(meta)

    metrics = analyze(
        rows,
        track,
        Projector(track),
        ArrayGeometry(),
        FIRST_CURVE_MM,
        line_frame=True,
        include_points=False,
        start_anchor_offset_mm=anchor_offset,
        start_anchor_source=anchor_source,
        start_frame=start_frame,
    )
    lever_down = _pose_with_lever_down(rows, track, anchor_offset)
    projector = Projector(track)
    pose_down = to_svg_down(
        robot_points(rows), frame_similarity(track, anchor_offset)
    )
    lever_residuals = [projector.project(point).distance_mm for point in lever_down]

    times = data["t"][capture.first : capture.last + 1]
    gaps = [times[i] - times[i - 1] for i in range(1, len(times)) if times[i] - times[i - 1] > MAX_GAP_MS]
    max_gap_ms = max((times[i] - times[i - 1] for i in range(1, len(times))), default=0.0)

    total_heading = _total_heading_deg(rows["theta_deg"])
    expected_total = track_expected_total_heading_deg(track)
    marks_expected = len(track.left_marks)
    marks_matched = sum(
        1 for mark in metrics["marks"] if mark["line_error_mm"] <= MAX_FIRST_MARK_MM
    )

    payload = {
        "format": 1,
        "tool": "track_fidelity",
        "capture": str(capture_path),
        "svg": str(resolved_svg),
        "track_profile": track_config.profile(resolved_svg),
        "start_anchor_offset_mm": float(anchor_offset),
        "start_anchor_offset_source": anchor_source,
        "start_frame": start_frame,
        "window": {
            "samples": capture.samples,
            "used": capture.window,
            "reset_detected": bool(capture.reset["detected"]),
            "reset_source": capture.reset.get("source", "none"),
            "end_source": capture.end_source,
            "from": capture.first,
            "to": capture.last,
            "end_match_mm": capture.end_match_mm,
            "gaps": len(gaps),
            "max_gap_ms": max_gap_ms,
        },
        "line": {
            "scale": metrics["scale"],
            "line_length_mm": metrics["line_length_mm"],
            "line_arc_length_mm": metrics["line_arc_length_mm"],
            "line_independent_length_mm": metrics["line_independent_length_mm"],
            "line_residual_mean_mm": metrics["line_residual_mean_mm"],
            "line_residual_max_mm": metrics["line_residual_max_mm"],
            "error_end_mm": metrics["error_end_line_mm"],
            "error_end_line_mm": metrics["error_end_line_mm"],
            "error_end_pose_frame_mm": metrics["error_end_pose_frame_mm"],
            "line_samples": metrics["line_samples"],
            "clipped_samples": metrics["clipped_samples"],
        },
        "pose": {
            "pose_scale": metrics["pose_scale"],
            "pose_error_end_mm": metrics["pose_error_end_mm"],
            "pose_residual_mean_mm": metrics["pose_residual_mean_mm"],
            "pose_residual_max_mm": metrics["pose_residual_max_mm"],
            "pose_lever_residual_mean_mm": _mean(lever_residuals),
            "pose_lever_residual_max_mm": max(lever_residuals) if lever_residuals else None,
        },
        "heading": {
            "total_heading_deg": total_heading,
            "expected_total_heading_deg": expected_total,
            "total_heading_error_deg": total_heading - expected_total,
            "d_theta_deg": metrics["d_theta_deg"],
        },
        "marks": {
            "expected": marks_expected,
            "matched": marks_matched,
            "missing": marks_expected - marks_matched,
            "tolerance_mm": MAX_FIRST_MARK_MM,
            "items": metrics["marks"],
        },
        "sectors": metrics["sectors"],
        "first_curve": metrics["first_curve"],
    }
    # `pose_down` se documenta como diagnostico de referencia; evita duplicar
    # proyeccion costosa.
    payload["pose"]["pose_points"] = len(pose_down)
    return payload


# ── Generador sintetico (solo self-test) ────────────────────────────────────
def _point_at(track, s: float):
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
    tangent = (dx / length, dy / length) if length > 0.0 else (1.0, 0.0)
    return point, tangent


def _to_robot(point_svg, tangent_svg, sim, start_heading_rad):
    up = (point_svg[0], -point_svg[1])
    # up = R(rot) * robot + t  ->  robot = R(-rot) * (up - t)
    dx = up[0] - sim.tx
    dy = up[1] - sim.ty
    c = math.cos(-sim.rotation_rad)
    s = math.sin(-sim.rotation_rad)
    robot = (c * dx - s * dy, s * dx + c * dy)
    tx = tangent_svg[0]
    ty = -tangent_svg[1]
    heading = math.atan2(ty, tx) - sim.rotation_rad
    return robot, heading


def synthetic_lap_capture(
    track,
    step_mm: float = 10.0,
    start_anchor_offset_mm: float = START_ANCHOR_OFFSET_MM,
) -> str:
    """Captura sintetica: array sobre la linea central (line_offset=0)."""
    sim = frame_similarity(track, start_anchor_offset_mm)
    start_s = track.start_s_mm
    samples = max(16, int(round(track.lap_mm / step_mm)))
    lines = [
        "# capture,source=self-test,mode=file,track=exotic,tool_version=1",
        "# dump,begin,format=1,source=debug_sram,log_debug=1,records=0,dropped=0,"
        "flush_ok=1,wheel_scale_x100=6949,wheel_sep_x100=12564",
    ]
    rows: list[str] = []
    previous_heading = None
    heading_unwrapped = 0.0
    last_pose = (0.0, 0.0)
    for index in range(samples + 1):
        s = start_s + track.lap_mm * index / samples
        point, tangent = _point_at(track, s)
        robot, heading = _to_robot(point, tangent, sim, sim.rotation_rad)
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
        theta = heading_unwrapped
        # line_offset=0 -> sensor point = (111.6, 0); pose = line - Rot(theta)*(L,0).
        px = robot[0] - math.cos(theta) * ARRAY_CENTER_MM
        py = robot[1] - math.sin(theta) * ARRAY_CENTER_MM
        last_pose = (px, py)
        rows.append(
            f"{index * 5.0:.3f},{px:.4f},{py:.4f},{math.degrees(theta):.5f},0.000"
        )
    lines.append(
        "# map,begin,format=1,source=robotracer,valid=1,start_distance_mm=0,"
        f"end_distance_mm={int(round(track.lap_mm))},start_x_mm=0,start_y_mm=0,"
        f"end_x_mm={last_pose[0]:.4f},end_y_mm={last_pose[1]:.4f},"
        "wheel_scale_centi=6949,wheel_separation_centi=12564"
    )
    lines.append("t,pos_x,pos_y,angle,line_offset")
    lines.extend(rows)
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

    svg_path = track_config.resolve()
    try:
        track = load_track_auto(svg_path)
    except Exception as error:  # noqa: BLE001
        print(f"track_fidelity self-test: FAIL (no se pudo cargar {svg_path}: {error})")
        return 1

    expected_heading = track_expected_total_heading_deg(track)
    check(
        "svg.winding_720",
        abs(abs(expected_heading) - 720.0) <= 1.0,
        f"{expected_heading:.3f}",
    )
    check(
        "svg.marks_24",
        len(track.left_marks) == 24,
        str(len(track.left_marks)),
    )

    with tempfile.TemporaryDirectory(prefix="track-fidelity-") as folder:
        capture = Path(folder) / "synthetic.txt"
        capture.write_text(synthetic_lap_capture(track), encoding="utf-8")
        try:
            payload = analyze_capture(capture, svg_path)
        except (InstrumentError, CompareError, ValueError) as error:
            check("analyze", False, str(error))
            payload = None
        if payload is not None:
            heading = payload["heading"]
            line = payload["line"]
            pose = payload["pose"]
            marks = payload["marks"]
            window_info = payload["window"]
            check(
                "heading.expected",
                abs(abs(heading["expected_total_heading_deg"]) - 720.0) <= 1.0,
                str(heading["expected_total_heading_deg"]),
            )
            check(
                "heading.total",
                abs(heading["total_heading_deg"] - heading["expected_total_heading_deg"]) <= 5.0,
                f"{heading['total_heading_deg']:.2f} vs {heading['expected_total_heading_deg']:.2f}",
            )
            check(
                "line.scale",
                line["scale"] is not None and abs(1.0 - line["scale"]) <= 0.02,
                f"{line['scale']}",
            )
            # La linea sintetica cae sobre el SVG (array en la linea): el error
            # en marco pose (array) es ~0 y al quitar el lever (eje) queda ~111.6.
            check(
                "line.error_end_pose_frame_array",
                line["error_end_pose_frame_mm"] <= 5.0,
                f"{line['error_end_pose_frame_mm']:.2f}",
            )
            check(
                "line.error_end_line_lever_out",
                95.0 <= line["error_end_line_mm"] <= 130.0,
                f"{line['error_end_line_mm']:.2f}",
            )
            check(
                "pose.lever_closer_than_raw",
                pose["pose_lever_residual_mean_mm"] is not None
                and pose["pose_residual_mean_mm"] is not None
                and pose["pose_lever_residual_mean_mm"] + 1.0
                < pose["pose_residual_mean_mm"],
                f"lever={pose['pose_lever_residual_mean_mm']:.2f} raw={pose['pose_residual_mean_mm']:.2f}",
            )
            check(
                "pose.lever_small",
                pose["pose_lever_residual_mean_mm"] is not None
                and pose["pose_lever_residual_mean_mm"] <= 5.0,
                f"{pose['pose_lever_residual_mean_mm']}",
            )
            check(
                "marks.all_24",
                marks["expected"] == 24 and marks["matched"] == 24 and marks["missing"] == 0,
                f"{marks['matched']}/{marks['expected']}",
            )
            check(
                "window.map_end",
                window_info["end_source"] == "map_end_pose" and window_info["used"] >= 100,
                f"{window_info['end_source']} used={window_info['used']}",
            )
            check(
                "offset.default_recorded",
                abs(payload.get("start_anchor_offset_mm", -1.0) - START_ANCHOR_OFFSET_MM) < 1e-9,
                str(payload.get("start_anchor_offset_mm")),
            )
            # El generador sintetico usa el mismo frame que el analisis: con el
            # offset por defecto la vuelta sigue cayendo sobre el SVG. Con
            # offset 0 sobre una captura generada con offset por defecto, el
            # anclaje se desplaza y error_end deja de ser ~0.
            zero_payload = analyze_capture(capture, svg_path, 0.0)
            check(
                "offset.zero_changes_alignment",
                zero_payload["line"]["error_end_line_mm"] > 20.0
                or zero_payload["line"]["error_end_pose_frame_mm"] > 20.0,
                f"line={zero_payload['line']['error_end_line_mm']:.1f} "
                f"pose={zero_payload['line']['error_end_pose_frame_mm']:.1f}",
            )
            check(
                "offset.legacy_source",
                payload.get("start_anchor_offset_source") == "legacy_default"
                and payload.get("start_frame") == "legacy",
                f"{payload.get('start_anchor_offset_source')} {payload.get('start_frame')}",
            )
            # D21: captura nueva (frame=start_mark, x ya con -47) -> offset 0,
            # alineada sin doble correccion; override explicito manda.
            import re

            new_lines = []
            for line in capture.read_text(encoding="utf-8").splitlines():
                if line.startswith("# map,begin,"):
                    line = line.replace(
                        "start_x_mm=0,start_y_mm=0",
                        "frame=start_mark,start_x_mm=-47.00,start_y_mm=0.00,"
                        "start_theta_deg=0.00",
                    )
                    match = re.search(r"end_x_mm=([-0-9.]+)", line)
                    if match:
                        line = line.replace(
                            match.group(0),
                            f"end_x_mm={float(match.group(1)) - 47.0:.4f}",
                        )
                    new_lines.append(line)
                    continue
                parts = line.split(",")
                if len(parts) == 5 and parts[0].replace(".", "", 1).isdigit():
                    try:
                        px = float(parts[1]) - 47.0
                    except ValueError:
                        new_lines.append(line)
                        continue
                    parts[1] = f"{px:.4f}"
                    new_lines.append(",".join(parts))
                else:
                    new_lines.append(line)
            new_capture = Path(folder) / "synthetic-d21.txt"
            new_capture.write_text("\n".join(new_lines) + "\n", encoding="utf-8")
            new_payload = analyze_capture(new_capture, svg_path)
            check(
                "offset.new_frame_zero",
                new_payload.get("start_anchor_offset_mm") == 0.0
                and new_payload.get("start_anchor_offset_source")
                == "metadata:frame=start_mark"
                and new_payload.get("start_frame") == "start_mark",
                f"{new_payload.get('start_anchor_offset_mm')} "
                f"{new_payload.get('start_anchor_offset_source')}",
            )
            check(
                "offset.new_no_double_line_pose",
                new_payload["line"]["error_end_pose_frame_mm"] <= 5.0
                and new_payload["pose"]["pose_lever_residual_mean_mm"] <= 5.0
                and new_payload["marks"]["matched"] == 24,
                f"line={new_payload['line']['error_end_pose_frame_mm']:.1f} "
                f"pose={new_payload['pose']['pose_lever_residual_mean_mm']:.1f} "
                f"marks={new_payload['marks']['matched']}",
            )
            explicit_zero = analyze_capture(new_capture, svg_path, 0.0)
            check(
                "offset.new_explicit_zero_same",
                abs(
                    explicit_zero["line"]["error_end_line_mm"]
                    - new_payload["line"]["error_end_line_mm"]
                )
                < 1e-6,
                f"{explicit_zero['line']['error_end_line_mm']}",
            )
            explicit_47 = analyze_capture(
                new_capture, svg_path, START_ANCHOR_OFFSET_MM
            )
            check(
                "offset.new_explicit_47_override",
                explicit_47.get("start_anchor_offset_mm") == START_ANCHOR_OFFSET_MM
                and explicit_47.get("start_anchor_offset_source")
                == "flag:start_anchor_offset_mm"
                and (
                    explicit_47["line"]["error_end_line_mm"]
                    > new_payload["line"]["error_end_line_mm"] + 20.0
                    or explicit_47["line"]["error_end_pose_frame_mm"]
                    > new_payload["line"]["error_end_pose_frame_mm"] + 20.0
                ),
                f"line={explicit_47['line']['error_end_line_mm']:.1f} "
                f"pose={explicit_47['line']['error_end_pose_frame_mm']:.1f}",
            )

    # Perfil activo resuelto.
    check("svg.profile_exotic", track_config.profile(svg_path) == track_config.PROFILE_EXOTIC)

    if failures:
        print(f"track_fidelity self-test: FAIL ({cases - len(failures)}/{cases})")
        for failure in failures:
            print(f"  - {failure}")
        return 1
    print(f"track_fidelity self-test: PASS ({cases}/{cases})")
    return 0


def _parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Fidelidad de la linea/pose/rumbo/marcas frente al SVG.")
    parser.add_argument("capture", nargs="?", type=Path)
    parser.add_argument("--svg", type=Path, help="SVG de pista (defecto: activo)")
    parser.add_argument("--json", type=Path, help="escribe el informe JSON")
    parser.add_argument(
        "--start-anchor-offset-mm",
        type=float,
        default=None,
        help=(
            "offset de anclaje robot->SVG (mm) hacia atras desde START a lo "
            "largo de su tangente; afecta a pose y linea por igual sin cambiar "
            f"odometria/RTMAP crudos (defecto auto: 0 si # map,begin "
            f"frame=start_mark/start_x=-47; {START_ANCHOR_OFFSET_MM:.1f} en "
            "capturas antiguas)"
        ),
    )
    parser.add_argument(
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
    if args.capture is None:
        print("falta la captura (o --self-test)", file=sys.stderr)
        return 2
    try:
        payload = analyze_capture(
            args.capture,
            args.svg,
            args.start_anchor_offset_mm,
            disabled=args.no_start_anchor_offset,
        )
    except (InstrumentError, CompareError, ValueError, OSError) as error:
        print(f"track_fidelity: FAIL ({error})", file=sys.stderr)
        return 2
    text = json.dumps(payload, indent=2, sort_keys=True) + "\n"
    if args.json is not None:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(text, encoding="utf-8")
        line = payload["line"]
        print(
            f"track_fidelity: PASS capture={args.capture} svg={payload['svg']} "
            f"scale={line['scale']} error_end_line={line['error_end_line_mm']:.1f}mm "
            f"error_end_pose={line['error_end_pose_frame_mm']:.1f}mm "
            f"total_heading={payload['heading']['total_heading_deg']:.1f}deg "
            f"marks={payload['marks']['matched']}/{payload['marks']['expected']} "
            f"json={args.json}"
        )
    else:
        print(text, end="")
    return 0


if __name__ == "__main__":
    sys.exit(main())

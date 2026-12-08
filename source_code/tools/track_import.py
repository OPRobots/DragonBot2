#!/usr/bin/env python3
"""Importa la pista nueva a mm y valida D10.1 (F0b).

Lee el SVG activo (`robotracer-track-exotic-team.svg`), compone las
transformadas SVG y aplana cada `path` a mm. Clasifica por longitud (D7):

- **linea**: trazos blancos de 19,0 mm con longitud >= 100 mm;
- **marca**: trazos blancos de 40,0 mm (sector, START/END);
- se ignoran `rect4`, la PNG (`image1`), el logo (`g56`) y el borde negro
  (`path62/66/67/97`).

Ordena los tramos de linea en un anillo cerrado por adyacencia de extremos,
ancla START (`path54`) y END (`path55`) proyectando sus puntos medios (D8), y
elige la orientacion por el arco START->END de ~10,28 m (no por el segmento de
500 mm). Cuenta las **auto-intersecciones** de la polilinea ordenada (D12: no se
fija 3 ni 5). El assert D10.1 (`--assert-lap-mm 10280 --tol 0.02`) sale
distinto de 0 fuera de 10.074-10.486 mm.

Ademas expone `load_track_auto` para que `reconstruct_track_line`,
`plot_odometry_track` y `track_fidelity` usen la pista correcta segun el perfil
(perfil OPR -> comparador existente; perfil nuevo -> este importador).

Uso:
    python3 tools/track_import.py --self-test
    python3 tools/track_import.py <svg> [--assert-lap-mm 10280 --tol 0.02] \
        [--out track.json] [--json]
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from collections import defaultdict
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Optional, Sequence
import xml.etree.ElementTree as ET

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

from compare_track_svg import (  # noqa: E402
    Affine,
    CompareError,
    Mark,
    Track,
    distance,
    parse_transform,
    path_points,
    project_point,
)

import track_config  # noqa: E402

# ── Contrato D7/D8/D10 (ROADMAP), no se deriva de la captura ────────────────
STROKE_LINE_MM = 19.0
MARK_LEN_MM = 40.0
LINE_MIN_MM = 99.0  # D7: >=100 mm es linea; 40 mm es marca
MARK_LEN_TOL_MM = 1.0
ENDPOINT_TOL_MM = 2.0
CROSSING_DEDUP_MM = 1.0
DEFAULT_START_ID = "path54"
DEFAULT_END_ID = "path55"
DEFAULT_LAP_MM = 10280.0


class TrackImportError(CompareError):
    """Error de geometria o de formato del SVG de pista."""


@dataclass
class PathRecord:
    id: str
    points: list[tuple[float, float]]
    length_mm: float
    stroke_mm: Optional[float]
    color: str
    document_index: int


@dataclass
class ImportResult:
    svg: Path
    profile: str
    lines: list[PathRecord]
    marks: list[PathRecord]
    start_id: str
    end_id: str
    points: list[tuple[float, float]]
    cumulative: list[float]
    perimeter_mm: float
    start_s_mm: float
    end_s_mm: float
    lap_mm: float
    start_point: tuple[float, float]
    start_tangent: tuple[float, float]
    end_point: tuple[float, float]
    end_tangent: tuple[float, float]
    sector_marks: list[Mark]
    crossings: list[dict]
    ignored: dict
    warnings: list[str] = field(default_factory=list)


# ── Lectura / transformadas ─────────────────────────────────────────────────
def _style_map(value: Optional[str]) -> dict:
    result: dict[str, str] = {}
    if not value:
        return result
    for item in value.replace("\n", "").split(";"):
        if ":" in item:
            key, val = item.split(":", 1)
            result[key.strip().lower()] = val.strip().lower()
    return result


def _stroke_color(element: ET.Element) -> str:
    style = _style_map(element.get("style"))
    if "stroke" in style:
        return style["stroke"]
    return (element.get("stroke") or "").strip().lower()


def _stroke_width(element: ET.Element) -> Optional[float]:
    style = _style_map(element.get("style"))
    value = style.get("stroke-width", element.get("stroke-width"))
    if value is None:
        return None
    try:
        return float(str(value).strip())
    except ValueError:
        return None


def _is_white(color: str) -> bool:
    color = color.strip().lower().replace(" ", "")
    return color in ("#ffffff", "#fff", "white", "rgb(255,255,255)")


def _label(element: ET.Element) -> str:
    for key, value in element.attrib.items():
        if key.endswith("label"):
            return value
    return ""


def _transform_scale(matrix: Affine) -> float:
    det = abs(matrix.a * matrix.d - matrix.b * matrix.c)
    return math.sqrt(det) if det > 0.0 else 1.0


def _walk(svg_path: Path) -> tuple[list[PathRecord], dict]:
    """Devuelve solo los `path` de la capa MODELSKETCH_VISIBLE.

    Si no hay ninguna capa con esa etiqueta, cae a todos los `path` blancos
    (utilidad para fixtures). Ignora explicitamente `rect`, `image` y cualquier
    `path` sin trazo blanco (borde negro, logo).
    """
    tree = ET.parse(svg_path)
    root = tree.getroot()

    records: list[PathRecord] = []
    index = 0
    stack: list[tuple[ET.Element, Affine]] = [(root, Affine())]
    while stack:
        element, parent = stack.pop()
        current = parent * parse_transform(element.get("transform"))
        if element.tag.endswith("path"):
            color = _stroke_color(element)
            width_local = _stroke_width(element)
            width_mm = (
                width_local * _transform_scale(current) if width_local is not None else None
            )
            local = path_points(element.get("d", ""))
            points = [current.apply(point) for point in local]
            length = sum(
                distance(points[i], points[i + 1]) for i in range(len(points) - 1)
            )
            records.append(
                PathRecord(
                    id=element.get("id") or f"path{index}",
                    points=points,
                    length_mm=length,
                    stroke_mm=width_mm,
                    color=color,
                    document_index=index,
                )
            )
            index += 1
        for child in reversed(list(element)):
            stack.append((child, current))

    white = [record for record in records if _is_white(record.color)]
    labeled = _white_in_labeled_layers(svg_path)
    if labeled:
        selected_ids = labeled
        white = [record for record in white if record.id in selected_ids]
    ignored = {
        "paths_total": len(records),
        "paths_white": sum(1 for record in records if _is_white(record.color)),
        "paths_non_white": sum(1 for record in records if not _is_white(record.color)),
        "non_white": [record.id for record in records if not _is_white(record.color)],
    }
    return white, ignored


def _white_in_labeled_layers(svg_path: Path) -> set[str]:
    tree = ET.parse(svg_path)
    root = tree.getroot()
    ids: set[str] = set()
    layers: list[ET.Element] = [
        element for element in root.iter() if _label(element) == "MODELSKETCH_VISIBLE"
    ]
    for layer in layers:
        for element in layer.iter():
            if not element.tag.endswith("path"):
                continue
            if _is_white(_stroke_color(element)) and element.get("id"):
                ids.add(element.get("id"))
    return ids


def _classify(
    records: Sequence[PathRecord], line_min_mm: float = LINE_MIN_MM
) -> tuple[list[PathRecord], list[PathRecord], list[str]]:
    lines: list[PathRecord] = []
    marks: list[PathRecord] = []
    warnings: list[str] = []
    for record in records:
        if record.length_mm >= line_min_mm:
            lines.append(record)
        else:
            marks.append(record)
            if abs(record.length_mm - MARK_LEN_MM) > MARK_LEN_TOL_MM:
                warnings.append(
                    f"{record.id}: longitud {record.length_mm:.1f} mm no es 40,0 de marca"
                )
    return lines, marks, warnings


# ── Anillo ──────────────────────────────────────────────────────────────────
def _endpoint_key(point: tuple[float, float]) -> tuple[float, float]:
    return (round(point[0], 1), round(point[1], 1))


def _order_ring(lines: Sequence[PathRecord], tol: float = ENDPOINT_TOL_MM) -> list[PathRecord]:
    """Encadena los tramos por extremos coincidentes; devuelve el anillo ordenado."""
    if len(lines) < 3:
        raise TrackImportError("menos de 3 tramos de linea para formar la pista")
    buckets: dict[tuple[float, float], list[tuple[str, int]]] = defaultdict(list)
    by_id = {record.id: record for record in lines}
    for record in lines:
        buckets[_endpoint_key(record.points[0])].append((record.id, 0))
        buckets[_endpoint_key(record.points[-1])].append((record.id, 1))
    partner: dict[tuple[str, int], tuple[str, int]] = {}
    for key, items in buckets.items():
        unique = sorted(set(items))
        if len(unique) == 1:
            raise TrackImportError(f"extremo suelto cerca de {key}: {unique}")
        if len(unique) > 2:
            raise TrackImportError(f"empalme ambiguo cerca de {key}: {unique}")
        first, second = unique
        if first[0] == second[0]:
            raise TrackImportError(f"tramo {first[0]} empalma consigo mismo en {key}")
        partner[first] = second
        partner[second] = first

    start_id = lines[0].id
    order: list[PathRecord] = []
    entry = 0  # entramos por points[0] del primer tramo
    current_id = start_id
    visited: set[str] = set()
    while True:
        record = by_id[current_id]
        if current_id in visited:
            break
        visited.add(current_id)
        if entry == 0:
            oriented = record
        else:
            oriented = PathRecord(
                id=record.id,
                points=list(reversed(record.points)),
                length_mm=record.length_mm,
                stroke_mm=record.stroke_mm,
                color=record.color,
                document_index=record.document_index,
            )
        order.append(oriented)
        exit_point = oriented.points[-1]
        key = _endpoint_key(exit_point)
        match = None
        for candidate in buckets[key]:
            if candidate != (current_id, 1 - entry):
                match = candidate
                break
        if match is None:
            raise TrackImportError(f"hueco en la pista cerca de {key}")
        next_id, next_entry = match
        if next_id == start_id:
            break
        current_id = next_id
        entry = next_entry

    if len(order) != len(lines):
        missing = sorted(set(by_id) - {record.id for record in order})
        raise TrackImportError(f"anillo incompleto; faltan {missing}")
    return order


def _build_polyline(order: Sequence[PathRecord], tol: float = ENDPOINT_TOL_MM) -> list[tuple[float, float]]:
    points: list[tuple[float, float]] = []
    for record in order:
        local = list(record.points)
        if points and distance(points[-1], local[-1]) < distance(points[-1], local[0]):
            local = list(reversed(local))
        if not points:
            points.extend(local)
        else:
            if distance(points[-1], local[0]) > tol:
                raise TrackImportError(
                    f"discontinuidad de {distance(points[-1], local[0]):.2f} mm en {record.id}"
                )
            points.extend(local[1:])
    if len(points) > 1 and distance(points[0], points[-1]) > tol:
        raise TrackImportError(
            f"la polilinea no cierra: hueco {distance(points[0], points[-1]):.2f} mm"
        )
    if len(points) > 1 and distance(points[0], points[-1]) <= tol:
        points = points[:-1]
    return points


def _cumulative(points: Sequence[tuple[float, float]]) -> list[float]:
    cumulative = [0.0]
    for index in range(len(points)):
        cumulative.append(
            cumulative[-1] + distance(points[index], points[(index + 1) % len(points)])
        )
    return cumulative


def _project_midpoint(
    points: Sequence[tuple[float, float]],
    cumulative: Sequence[float],
    mark: PathRecord,
):
    midpoint = (
        (mark.points[0][0] + mark.points[-1][0]) / 2.0,
        (mark.points[0][1] + mark.points[-1][1]) / 2.0,
    )
    return midpoint, project_point(points, cumulative, midpoint)


# ── Auto-intersecciones ─────────────────────────────────────────────────────
def _segment_intersection(a, b, c, d) -> Optional[tuple[float, float]]:
    x1, y1 = a
    x2, y2 = b
    x3, y3 = c
    x4, y4 = d
    denominator = (x2 - x1) * (y4 - y3) - (y2 - y1) * (x4 - x3)
    if abs(denominator) < 1e-12:
        return None
    t = ((x3 - x1) * (y4 - y3) - (y3 - y1) * (x4 - x3)) / denominator
    u = ((x3 - x1) * (y2 - y1) - (y3 - y1) * (x2 - x1)) / denominator
    if -1e-9 <= t <= 1.0 + 1e-9 and -1e-9 <= u <= 1.0 + 1e-9:
        return (x1 + t * (x2 - x1), y1 + t * (y2 - y1))
    return None


def _bbox(points: Sequence[tuple[float, float]]) -> tuple[float, float, float, float]:
    xs = [point[0] for point in points]
    ys = [point[1] for point in points]
    return min(xs), min(ys), max(xs), max(ys)


def _bbox_overlap(first, second, pad: float = 0.0) -> bool:
    ax0, ay0, ax1, ay1 = first
    bx0, by0, bx1, by1 = second
    return not (
        ax1 + pad < bx0 or bx1 + pad < ax0 or ay1 + pad < by0 or by1 + pad < ay0
    )


def _count_crossings(order: Sequence[PathRecord]) -> list[dict]:
    """Auto-intersecciones entre tramos no consecutivos del anillo (D12)."""
    count = len(order)
    crossings: list[dict] = []
    seen: list[tuple[float, float]] = []
    boxes = [_bbox(record.points) for record in order]
    for i in range(count):
        for j in range(i + 1, count):
            consecutive = (j == i + 1) or (i == 0 and j == count - 1)
            if consecutive:
                continue
            if not _bbox_overlap(boxes[i], boxes[j]):
                continue
            first = order[i].points
            second = order[j].points
            for s in range(len(first) - 1):
                for t in range(len(second) - 1):
                    point = _segment_intersection(
                        first[s], first[s + 1], second[t], second[t + 1]
                    )
                    if point is None:
                        continue
                    shared = any(
                        distance(point, vertex) < ENDPOINT_TOL_MM
                        for vertex in (
                            first[s],
                            first[s + 1],
                            second[t],
                            second[t + 1],
                        )
                    )
                    if shared:
                        continue
                    if any(
                        distance(point, previous) < CROSSING_DEDUP_MM
                        for previous in seen
                    ):
                        continue
                    seen.append(point)
                    crossings.append(
                        {
                            "a": order[i].id,
                            "b": order[j].id,
                            "point": [point[0], point[1]],
                        }
                    )
    return crossings


# ── Import ──────────────────────────────────────────────────────────────────
def import_track(
    svg_path: Path,
    start_id: str = DEFAULT_START_ID,
    end_id: str = DEFAULT_END_ID,
    line_min_mm: float = LINE_MIN_MM,
) -> ImportResult:
    svg_path = Path(svg_path)
    if not svg_path.exists():
        raise TrackImportError(f"no existe el SVG: {svg_path}")
    white, ignored = _walk(svg_path)
    if not white:
        raise TrackImportError("no hay trazos blancos en MODELSKETCH_VISIBLE")
    lines, marks, warnings = _classify(white, line_min_mm)

    by_id = {record.id: record for record in marks}
    if start_id not in by_id:
        raise TrackImportError(f"falta START {start_id} entre las marcas")
    if end_id not in by_id:
        raise TrackImportError(f"falta END {end_id} entre las marcas")

    order = _order_ring(lines)
    points = _build_polyline(order)
    cumulative = _cumulative(points)
    perimeter = cumulative[-1]

    start_midpoint, start_proj = _project_midpoint(points, cumulative, by_id[start_id])
    end_midpoint, end_proj = _project_midpoint(points, cumulative, by_id[end_id])
    start_s = start_proj.arclength_mm
    end_s = end_proj.arclength_mm
    lap = (end_s - start_s) % perimeter
    if lap < perimeter / 2.0:
        # La orientacion buena es el arco largo START->END (~10,28 m), no el
        # segmento de 500 mm (D8).
        points = list(reversed(points))
        cumulative = _cumulative(points)
        perimeter = cumulative[-1]
        start_midpoint, start_proj = _project_midpoint(
            points, cumulative, by_id[start_id]
        )
        end_midpoint, end_proj = _project_midpoint(points, cumulative, by_id[end_id])
        start_s = start_proj.arclength_mm
        end_s = end_proj.arclength_mm
        lap = (end_s - start_s) % perimeter
        warnings.append("anillo invertido: se recorre hacia el arco largo START->END")

    sector_marks: list[Mark] = []
    for record in marks:
        if record.id in (start_id, end_id):
            continue
        midpoint, projection = _project_midpoint(points, cumulative, record)
        side = -(
            projection.tangent[0] * (midpoint[1] - projection.point[1])
            - projection.tangent[1] * (midpoint[0] - projection.point[0])
        )
        offset = (projection.arclength_mm - start_s) % perimeter
        sector_marks.append(
            Mark(
                id=record.id,
                midpoint=midpoint,
                segment=(record.points[0], record.points[-1]),
                s_mm=projection.arclength_mm,
                offset_mm=offset,
                distance_mm=projection.distance_mm,
                side=side,
                in_lap=offset < lap,
            )
        )
    sector_marks.sort(key=lambda mark: mark.offset_mm)

    crossings = _count_crossings(order)

    for record in white:
        if record.stroke_mm is not None and abs(record.stroke_mm - STROKE_LINE_MM) > 0.5:
            warnings.append(
                f"{record.id}: trazo {record.stroke_mm:.2f} mm (nominal {STROKE_LINE_MM:.1f})"
            )
    if not sector_marks:
        warnings.append("sin marcas de sector (solo START/END)")

    return ImportResult(
        svg=svg_path,
        profile=track_config.profile(svg_path),
        lines=lines,
        marks=marks,
        start_id=start_id,
        end_id=end_id,
        points=points,
        cumulative=cumulative,
        perimeter_mm=perimeter,
        start_s_mm=start_s,
        end_s_mm=end_s,
        lap_mm=lap,
        start_point=start_proj.point,
        start_tangent=start_proj.tangent,
        end_point=end_proj.point,
        end_tangent=end_proj.tangent,
        sector_marks=sector_marks,
        crossings=crossings,
        ignored=ignored,
        warnings=warnings,
    )


def build_track(svg_path: Path, **kwargs) -> Track:
    result = import_track(svg_path, **kwargs)
    return Track(
        points=result.points,
        cumulative=result.cumulative,
        perimeter_mm=result.perimeter_mm,
        start_s_mm=result.start_s_mm,
        end_s_mm=result.end_s_mm,
        lap_mm=result.lap_mm,
        start_point=result.start_point,
        start_tangent=result.start_tangent,
        end_point=result.end_point,
        end_tangent=result.end_tangent,
        marks=list(result.sector_marks),
        left_marks=list(result.sector_marks),
        right_marks=[],
        out_of_lap=[mark for mark in result.sector_marks if not mark.in_lap],
        expected_marks=len(result.sector_marks),
        warnings=list(result.warnings),
    )


def load_track_auto(svg_path: Path, **kwargs) -> Track:
    """Carga la pista correcta segun el perfil (D6/D12)."""
    svg_path = Path(svg_path)
    prof = track_config.profile(svg_path)
    if prof == track_config.PROFILE_OPR:
        from compare_track_svg import load_track as load_opr_track

        return load_opr_track(svg_path, **kwargs)
    return build_track(svg_path, **kwargs)


def result_dict(result: ImportResult, assert_lap: Optional[float], tol: float) -> dict:
    payload = {
        "format": 1,
        "tool": "track_import",
        "svg": str(result.svg),
        "profile": result.profile,
        "lap_mm": result.lap_mm,
        "perimeter_mm": result.perimeter_mm,
        "start_s_mm": result.start_s_mm,
        "end_s_mm": result.end_s_mm,
        "start_id": result.start_id,
        "end_id": result.end_id,
        "start_point": list(result.start_point),
        "end_point": list(result.end_point),
        "line_paths": len(result.lines),
        "mark_paths": len(result.marks),
        "sector_marks": [
            {
                "id": mark.id,
                "offset_mm": mark.offset_mm,
                "distance_mm": mark.distance_mm,
                "side": mark.side,
                "in_lap": mark.in_lap,
                "midpoint": list(mark.midpoint),
            }
            for mark in result.sector_marks
        ],
        "crossings": {
            "count": len(result.crossings),
            "method": (
                "self-intersection of the ordered centerline: segment pairs of "
                "non-consecutive line paths, endpoints excluded"
            ),
            "items": result.crossings,
        },
        "ignored": result.ignored,
        "warnings": result.warnings,
    }
    if assert_lap is not None:
        low = assert_lap * (1.0 - tol)
        high = assert_lap * (1.0 + tol)
        passed = low <= result.lap_mm <= high
        payload["assert"] = {
            "lap_mm": assert_lap,
            "tol": tol,
            "range": [low, high],
            "pass": passed,
        }
    return payload


# ── Self-test ───────────────────────────────────────────────────────────────
def _rectangle_svg() -> str:
    """Rectangulo 4000x2000 mm (perimetro 12000); START/END a 500 mm.

    Todo esta dentro de `MODELSKETCH_VISIBLE`; el borde negro, el logo blanco
    en `g56` y la PNG deben ignorarse.
    """
    parts = [
        '<svg xmlns="http://www.w3.org/2000/svg" '
        'xmlns:inkscape="http://www.inkscape.org/namespaces/inkscape" '
        'viewBox="0 0 4200 2200">',
        '<g inkscape:label="MODELSKETCH_VISIBLE" id="g97-4">',
        '<g transform="translate(100,100)">',
    ]
    width = 'style="fill:none;stroke:#ffffff;stroke-width:19"'
    black = 'style="fill:none;stroke:#000000;stroke-width:19"'

    def line(x1, y1, x2, y2, attrs=width, ident=None):
        ident = f' id="{ident}"' if ident else ""
        parts.append(
            f'<path{ident} d="M {x1},{y1} L {x2},{y2}" {attrs}/>'
        )

    # Anillo: A(0,0)->B(4000,0)->C(4000,2000)->D(0,2000)->A
    line(0, 0, 4000, 0, width, "line-ab")
    line(4000, 0, 4000, 2000, width, "line-bc")
    line(4000, 2000, 0, 2000, width, "line-cd")
    line(0, 2000, 0, 0, width, "line-da")
    # Borde negro que debe ignorarse.
    line(-50, -50, 4050, -50, black, "border")

    # START/END en el borde inferior (separados 500 mm).
    line(1500, 0, 1500, -40, width, "path54")
    line(1000, 0, 1000, -40, width, "path55")

    # 20 marcas de 40 mm dentro del rectangulo (mismo lado).
    inside = [
        (200, 60, 240, 60),
        (500, 60, 540, 60),
        (800, 60, 840, 60),
        (1200, 60, 1240, 60),
        (1800, 60, 1840, 60),
        (2200, 60, 2240, 60),
        (2600, 60, 2640, 60),
        (3000, 60, 3040, 60),
        (3400, 60, 3440, 60),
        (3800, 60, 3840, 60),
        (3940, 400, 3940, 440),
        (3940, 900, 3940, 940),
        (3940, 1400, 3940, 1440),
        (3940, 1800, 3940, 1840),
        (3600, 1940, 3640, 1940),
        (2800, 1940, 2840, 1940),
        (2000, 1940, 2040, 1940),
        (1200, 1940, 1240, 1940),
        (400, 1940, 440, 1940),
        (60, 1200, 60, 1240),
    ]
    for mark_index, (x1, y1, x2, y2) in enumerate(inside, 1):
        line(x1, y1, x2, y2, width, f"mark{mark_index:02d}")

    parts.append("</g>")
    parts.append("</g>")
    # Logo blanco fuera de la capa: no debe contar.
    parts.append(
        '<g id="g56"><path id="logo" d="M 10,10 L 50,10 L 50,50 Z" '
        'style="fill:#ffffff;stroke:#ffffff;stroke-width:19"/></g>'
    )
    parts.append('<image id="image1" x="0" y="0" width="10" height="10" href="data:,"/>')
    parts.append("</svg>")
    return "\n".join(parts)


def _transform_svg() -> str:
    return (
        '<svg xmlns="http://www.w3.org/2000/svg" '
        'xmlns:inkscape="http://www.inkscape.org/namespaces/inkscape" '
        'viewBox="0 0 1000 1000">'
        '<g inkscape:label="MODELSKETCH_VISIBLE" id="g97-4">'
        '<g transform="translate(100,50)">'
        '<path id="t1" d="M 0,0 L 100,0" '
        'style="fill:none;stroke:#ffffff;stroke-width:19"/>'
        '<g transform="matrix(2,0,0,2,0,0)">'
        '<path id="t2" d="M 0,100 L 100,100" '
        'style="fill:none;stroke:#ffffff;stroke-width:9.5"/>'
        "</g>"
        '<g transform="rotate(90 0 0)">'
        '<path id="t3" d="M 0,0 L 100,0" '
        'style="fill:none;stroke:#ffffff;stroke-width:19"/>'
        "</g>"
        "</g></g></svg>"
    )


def _selftest() -> int:
    import tempfile

    cases = 0
    failures: list[str] = []

    def check(name: str, condition: bool, detail: str = "") -> None:
        nonlocal cases
        cases += 1
        if not condition:
            failures.append(f"{name}: {detail}")

    with tempfile.TemporaryDirectory(prefix="track-import-") as folder:
        base = Path(folder)

        # Transformadas: translate + scale(2) + rotate(90).
        transform_svg = base / "transform.svg"
        transform_svg.write_text(_transform_svg(), encoding="utf-8")
        white, _ = _walk(transform_svg)
        by_id = {record.id: record for record in white}
        t1 = by_id["t1"]
        check(
            "transform.translate",
            distance(t1.points[0], (100.0, 50.0)) < 1e-6,
            str(t1.points[0]),
        )
        check("transform.length", abs(t1.length_mm - 100.0) < 1e-6, f"{t1.length_mm}")
        t2 = by_id["t2"]
        check(
            "transform.matrix_scale_length",
            abs(t2.length_mm - 200.0) < 1e-6,
            f"{t2.length_mm}",
        )
        check(
            "transform.stroke_scaled",
            t2.stroke_mm is not None and abs(t2.stroke_mm - 19.0) < 1e-6,
            f"{t2.stroke_mm}",
        )
        t3 = by_id["t3"]
        check(
            "transform.rotate",
            distance(t3.points[-1], (100.0, 150.0)) < 1e-6,
            str(t3.points[-1]),
        )

        # Pista sintetica.
        svg = base / "track.svg"
        svg.write_text(_rectangle_svg(), encoding="utf-8")
        result = import_track(svg)
        check("ring.perimeter", abs(result.perimeter_mm - 12000.0) < 1.0, f"{result.perimeter_mm}")
        check("ring.lines", len(result.lines) == 4, str([r.id for r in result.lines]))
        check(
            "classify.marks",
            len(result.marks) == 22,
            f"{len(result.marks)} ({[r.id for r in result.marks]})",
        )
        check(
            "classify.sector",
            len(result.sector_marks) == 20,
            f"{len(result.sector_marks)}",
        )
        check(
            "classify.line_min",
            all(record.length_mm >= 100.0 for record in result.lines),
            str([round(r.length_mm, 1) for r in result.lines]),
        )
        check(
            "classify.mark_len",
            all(abs(r.length_mm - 40.0) < 0.01 for r in result.marks),
            str([round(r.length_mm, 2) for r in result.marks]),
        )
        # orientacion: arco largo START(1500)->END(1000) = 11500.
        check("orient.lap", abs(result.lap_mm - 11500.0) < 1.0, f"{result.lap_mm}")
        check("orient.long_arc", result.lap_mm > result.perimeter_mm / 2.0, f"{result.lap_mm}")
        check("orient.start_s", abs(result.start_s_mm - 1500.0) < 1.0, f"{result.start_s_mm}")
        check(
            "marks.side_consistent",
            len({round(mark.side, 0) for mark in result.sector_marks}) == 1,
            str(sorted({round(mark.side, 1) for mark in result.sector_marks})),
        )
        check(
            "marks.offsets_sorted",
            [mark.offset_mm for mark in result.sector_marks]
            == sorted(mark.offset_mm for mark in result.sector_marks),
            "",
        )
        check("crossings.simple", result.crossings == [], str(result.crossings))
        ignored_ids = set(result.ignored.get("non_white", []))
        check("ignore.border", "border" in ignored_ids, str(ignored_ids))
        check(
            "ignore.logo",
            "logo" not in {record.id for record in result.lines + result.marks},
            "logo incluido",
        )

        # Hueco y duplicado: `_order_ring` debe fallar con un tramo que falta.
        broken = [record for record in result.lines if record.id != "line-bc"]
        broken = [replace(record) for record in broken]
        # _order_ring recibe PathRecord con id/points; el orden importa.
        try:
            _order_ring(broken)
            gap_failed = False
        except TrackImportError:
            gap_failed = True
        check("ring.gap_detected", gap_failed, "no detecto el hueco")

        duplicated = [replace(record) for record in result.lines]
        duplicated.append(replace(result.lines[0]))
        try:
            _order_ring(duplicated)
            duplicate_failed = False
        except TrackImportError:
            duplicate_failed = True
        check("ring.duplicate_detected", duplicate_failed, "no detecto el duplicado")

    if failures:
        print(f"track_import self-test: FAIL ({cases - len(failures)}/{cases})")
        for failure in failures:
            print(f"  - {failure}")
        return 1
    print(f"track_import self-test: PASS ({cases}/{cases})")
    return 0


# ── CLI ─────────────────────────────────────────────────────────────────────
def _parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Importa la pista nueva a mm y valida D10.1.")
    parser.add_argument("svg", nargs="?", type=Path, help="SVG de la pista")
    parser.add_argument("--start-id", default=DEFAULT_START_ID, help="id de START")
    parser.add_argument("--end-id", default=DEFAULT_END_ID, help="id de END")
    parser.add_argument("--line-min-mm", type=float, default=LINE_MIN_MM)
    parser.add_argument("--assert-lap-mm", type=float, help="D10.1: longitud START->END")
    parser.add_argument("--tol", type=float, default=0.02, help="tolerancia relativa")
    parser.add_argument("--out", type=Path, help="escribe el JSON en esta ruta")
    parser.add_argument("--json", action="store_true", help="imprime el JSON")
    parser.add_argument("--self-test", action="store_true")
    return parser.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = _parse_args(argv)
    if args.self_test:
        return _selftest()
    if args.svg is None:
        print("falta el SVG (o --self-test)", file=sys.stderr)
        return 2
    try:
        result = import_track(
            args.svg,
            start_id=args.start_id,
            end_id=args.end_id,
            line_min_mm=args.line_min_mm,
        )
    except (TrackImportError, CompareError, ET.ParseError, OSError) as error:
        print(f"track_import: FAIL ({error})", file=sys.stderr)
        return 2

    payload = result_dict(result, args.assert_lap_mm, args.tol)
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(
            json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8"
        )
    if args.json or args.out is None:
        print(json.dumps(payload, indent=2, sort_keys=True))

    summary = (
        f"track_import: perfil={result.profile} lineas={len(result.lines)} "
        f"marcas={len(result.sector_marks)} lap={result.lap_mm:.1f} mm "
        f"perimetro={result.perimeter_mm:.1f} mm cruces={len(result.crossings)}"
    )
    print(summary, file=sys.stderr)
    if result.warnings:
        for warning in result.warnings:
            print(f"  aviso: {warning}", file=sys.stderr)

    if "assert" in payload and not payload["assert"]["pass"]:
        print(
            f"track_import D10.1: FAIL (lap={result.lap_mm:.1f} mm, "
            f"rango {payload['assert']['range'][0]:.1f}-"
            f"{payload['assert']['range'][1]:.1f})",
            file=sys.stderr,
        )
        return 1
    if "assert" in payload:
        print("track_import D10.1: PASS", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())

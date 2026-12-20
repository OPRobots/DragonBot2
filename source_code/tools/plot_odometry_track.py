#!/usr/bin/env python3
"""Dibuja la trayectoria de una o varias capturas sobre la pista real (B2).

Contexto
--------
F4.3e2 necesita una comparativa visual 900/1200/1500 de las 9 vueltas del
barrido B2. La pose del EKF y la linea reconstruida (D14) viven en coordenadas
de la pista real (`robotracer-track.svg`, 1 unidad = 1 mm, `viewBox
0 0 3002 1502`); `tools/reconstruct_track_line.py` las calcula y
`tools/compare_track_svg.py` las proyecta sobre el SVG. Este script reutiliza
ambos para escribir dos vistas por captura:

- `overlay.svg`: el **SVG real de la pista** (capas, transformadas y `defs`
  originales) con las trayectorias dibujadas encima. Sirve para ver el paso por
  las curvas y las marcas sobre el circuito tal cual.
- `plot.svg`: la misma trayectoria sobre un lienzo limpio (fondo blanco,
  rejilla, ejes en mm, linea central del SVG, START/END y escala). Es la vista
  que se puede comparar entre vueltas sin que el dibujo de la pista la tape.

Con varias capturas, el `plot.svg`/`overlay.svg` de salida es la comparativa:
un color por velocidad (900 azul, 1200 verde, 1500 rojo, 2000 morado) y una entrada de
leyenda por vuelta con `d_theta`, `error_end` y veredicto D33 (los umbrales
salen del ROADMAP, no de la captura). El instrumento no modifica la captura ni
el firmware.

Uso
---
    python3 tools/plot_odometry_track.py <captura.csv> --out <prefijo> \\
        [--label b2-900-1] [--title "..."] [--pose] [--line-frame] \\
        [--derived] [--svg <track.svg>]
    python3 tools/plot_odometry_track.py 900-1.csv 900-2.csv 900-3.csv \\
        --label 900-1 --label 900-2 --label 900-3 --out <prefijo>
    python3 tools/plot_odometry_track.py --self-test

`--out <prefijo>` escribe `<prefijo>-overlay.svg` y `<prefijo>-plot.svg`.
`--overlay`/`--plot` permiten fijar solo una de las dos rutas. `--pose` anade
la trayectoria del eje (discontinua) ademas de la linea reconstruida (D14).
`--derived` lee la tabla del mapa del CSV y marca en cian las fronteras con
`flags & 0x0001` (`DERIVED`, F2.1/D34), con una linea discontinua a su
proyeccion sobre la linea central del SVG. El overlay amplia su `viewBox` si la
trayectoria o los marcadores salen del dibujo de la pista.
`--start-anchor-offset-mm` fija (o `--no-start-anchor-offset` desactiva) el
offset de anclaje robot->SVG a lo largo de la tangente de START: se aplica por
igual a pose y linea mediante `frame_similarity` y no modifica la captura, la
odometria ni el RTMAP crudos.

Salida distinta de 0 si la captura no se puede leer, si el SVG no tiene las
marcas esperadas o si falla el self-test.
"""

from __future__ import annotations

import argparse
import html
import math
import re
import sys
import tempfile
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional, Sequence

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

from analyze_robotracer_map import MapDump, parse_dump  # noqa: E402
from compare_track_svg import (  # noqa: E402
    CompareError,
    Track,
    project_point,
)
import track_config  # noqa: E402
from track_import import load_track_auto as load_track  # noqa: E402
DEFAULT_SVG = track_config.DEFAULT_SVG
from reconstruct_track_line import (  # noqa: E402
    ARRAY_CENTER_MM,
    FIRST_CURVE_MM,
    START_ANCHOR_OFFSET_MM,
    ArrayGeometry,
    InstrumentError,
    Projector,
    analyze,
    frame_similarity,
    load_capture,
    metadata_start_frame,
    prepare_capture,
    reconstruct_line,
    resolve_start_anchor_offset,
    robot_points,
    to_svg_down,
    window,
)

# ── Presentacion (no es criterio de aceptacion) ─────────────────────────────
SPEED_COLORS = {
    "900": "#3fa9f5",
    "1200": "#46d069",
    "1500": "#ff5a5a",
    "2000": "#c084fc",
}
FALLBACK_COLORS = ("#d0a0ff", "#ffd24d", "#9ad0ff", "#ff9ad0", "#a0ffe0")
OVERLAY_BG = "#101014"
PLOT_BG = "#ffffff"
PLOT_GRID = "#e2e2e6"
PLOT_CENTERLINE = "#b9b9c2"
PLOT_TEXT = "#1b1b20"
GRID_MM = 500.0
PAD_MM = 150.0
PANEL_MARGIN_MM = 120.0
PANEL_WIDTH_MM = 900.0
PANEL_PAD_MM = 48.0
PANEL_MIN_HEIGHT_MM = 1520.0
PANEL_SECTION_GAP_MM = 64.0
PANEL_TITLE_SIZE = 32.0
PANEL_SECTION_SIZE = 24.0
PANEL_LABEL_SIZE = 22.0
PANEL_VALUE_SIZE = 24.0
PANEL_NOTE_SIZE = 16.0
PANEL_TRACE_ROW_MM = 70.0
PANEL_METRIC_ROW_MM = 92.0
PANEL_QUALITY_ROW_MM = 92.0
TRACK_BASE_OPACITY = 0.55
TRACK_OPACITY_STYLE_ID = "f43e-track-opacity"


SECTOR_FLAG_DERIVED = 0x0001


@dataclass
class DerivedBoundary:
    sector_index: int
    sample_index: int
    point: tuple[float, float]
    projection: tuple[float, float]


@dataclass
class Run:
    label: str
    capture: Path
    line: list[tuple[float, float]]
    pose: list[tuple[float, float]]
    metrics: dict
    color: str
    derived: list[DerivedBoundary] = field(default_factory=list)


@dataclass(frozen=True)
class PanelLayout:
    """Panel lateral del overlay (F1b/F1c)."""

    x: float
    y: float
    width: float
    viewbox: tuple[float, float, float, float]
    height: float = 0.0

    @property
    def title_origin(self) -> tuple[float, float]:
        return (self.x + 20.0, self.y + 46.0)

    @property
    def legend_origin(self) -> tuple[float, float]:
        return (self.x + 20.0, self.y + 60.0)

    def bounds(self) -> tuple[float, float, float, float]:
        height = self.height if self.height > 0.0 else max(self.viewbox[3] - self.y, 1.0)
        return (self.x, self.y, self.x + self.width, self.y + height)


def derived_from_dump(
    dump: MapDump, track: Track, similarity
) -> list[DerivedBoundary]:
    """Fronteras `DERIVED` del mapa, sobre el punto de contacto de la linea."""
    samples = {sample.index: sample for sample in dump.samples}
    boundaries: list[DerivedBoundary] = []
    for sector in sorted(dump.sectors, key=lambda item: item.index):
        if not (sector.flags & SECTOR_FLAG_DERIVED):
            continue
        sample = samples.get(sector.start)
        if sample is None:
            continue
        x = sample.x_mm + ARRAY_CENTER_MM * math.cos(sample.theta_rad)
        y = sample.y_mm + ARRAY_CENTER_MM * math.sin(sample.theta_rad)
        point = to_svg_down([(x, y)], similarity)[0]
        projection = project_point(track.points, track.cumulative, point)
        boundaries.append(
            DerivedBoundary(
                sector_index=sector.index,
                sample_index=sector.start,
                point=point,
                projection=projection.point,
            )
        )
    return boundaries


def speed_color(label: str, index: int) -> str:
    for speed, color in SPEED_COLORS.items():
        if speed in label:
            return color
    return FALLBACK_COLORS[index % len(FALLBACK_COLORS)]


def build_run(
    capture: Path,
    track: Track,
    geometry: ArrayGeometry,
    line_frame: bool,
    label: Optional[str] = None,
    index: int = 0,
    derived: bool = False,
    start_anchor_offset_mm: Optional[float] = None,
    start_anchor_disabled: bool = False,
) -> Run:
    data, meta = load_capture(capture)
    prepared = prepare_capture(data, meta)
    rows = window(prepared)
    anchor_offset, anchor_source = resolve_start_anchor_offset(
        meta,
        explicit_mm=start_anchor_offset_mm,
        disabled=start_anchor_disabled,
    )
    start_frame = metadata_start_frame(meta)
    line_robot, _clipped, _used = reconstruct_line(rows, geometry)
    if len(line_robot) < 2:
        raise InstrumentError(f"{capture}: la linea reconstruida tiene <2 muestras")
    pose_robot = robot_points(rows)
    similarity = frame_similarity(track, anchor_offset)
    metrics = analyze(
        rows,
        track,
        Projector(track),
        geometry,
        FIRST_CURVE_MM,
        line_frame=line_frame,
        start_anchor_offset_mm=anchor_offset,
        start_anchor_source=anchor_source,
        start_frame=start_frame,
    )
    name = label or capture.stem
    boundaries = (
        derived_from_dump(parse_dump(capture), track, similarity) if derived else []
    )
    return Run(
        label=name,
        capture=capture,
        line=to_svg_down(line_robot, similarity),
        pose=to_svg_down(pose_robot, similarity),
        metrics=metrics,
        color=speed_color(name, index),
        derived=boundaries,
    )


# ── Primitivas SVG ──────────────────────────────────────────────────────────
def _fmt(value: float) -> str:
    return f"{value:.1f}"


def polyline(points: Sequence[tuple[float, float]], **attrs: str) -> str:
    coords = " ".join(f"{_fmt(x)},{_fmt(y)}" for x, y in points)
    extra = " ".join(f'{key.replace("_", "-")}="{value}"' for key, value in attrs.items())
    return f'<polyline points="{coords}" {extra}/>'


def circle(point: tuple[float, float], radius: float, **attrs: str) -> str:
    extra = " ".join(f'{key.replace("_", "-")}="{value}"' for key, value in attrs.items())
    return f'<circle cx="{_fmt(point[0])}" cy="{_fmt(point[1])}" r="{radius}" {extra}/>'


def text(
    point: tuple[float, float],
    content: str,
    size: float,
    fill: str,
    anchor: str = "start",
    weight: str = "normal",
    class_name: Optional[str] = None,
    data_width: Optional[float] = None,
) -> str:
    extra = f' class="{class_name}"' if class_name else ""
    width = f' data-width="{_fmt(data_width)}"' if data_width is not None else ""
    return (
        f'<text{extra} x="{_fmt(point[0])}" y="{_fmt(point[1])}" fill="{fill}" '
        f'font-family="monospace" font-size="{size}" font-weight="{weight}" '
        f'text-anchor="{anchor}"{width}>{html.escape(content)}</text>'
    )


def _bounds(points: Sequence[tuple[float, float]]) -> tuple[float, float, float, float]:
    xs = [point[0] for point in points]
    ys = [point[1] for point in points]
    return min(xs), min(ys), max(xs), max(ys)


def _metrics_legend(run: Run, line_frame: bool) -> str:
    metrics = run.metrics
    d33 = "PASS" if metrics["d33_pass"] else "FAIL"
    frame = "linea" if line_frame else "pose"
    pieces = [
        run.label,
        f"d_theta {metrics['d_theta_deg']:+.1f} deg",
        f"error_end {metrics['error_end_mm']:.1f} mm ({frame})",
        f"scale {metrics['scale']:.4f}" if metrics["scale"] else "scale -",
        f"offset {metrics.get('start_anchor_offset_mm', 0.0):.1f} mm ({metrics.get('start_frame', 'legacy')})",
        f"d33 {d33}",
    ]
    return "  ".join(pieces)


def _track_centerline(track: Track) -> str:
    closed = list(track.points) + [track.points[0]]
    return polyline(
        closed,
        fill="none",
        stroke=PLOT_CENTERLINE,
        stroke_width="9",
        stroke_linejoin="round",
    )


def _start_end_markers(track: Track, size: float, text_size: float) -> list[str]:
    parts = [
        circle(track.start_point, size, fill="#22c55e", stroke="#0a3d1c", stroke_width="2"),
        circle(track.end_point, size, fill="#ef4444", stroke="#4a0d0d", stroke_width="2"),
        text(
            (track.start_point[0] + size * 1.6, track.start_point[1] - size * 0.8),
            "START",
            text_size,
            "#22c55e",
        ),
        text(
            (track.end_point[0] + size * 1.6, track.end_point[1] - size * 0.8),
            "END",
            text_size,
            "#ef4444",
        ),
    ]
    return parts


def _marks(track: Track, radius: float) -> list[str]:
    return [
        circle(mark.midpoint, radius, fill="#ffd24d", fill_opacity="0.85", stroke="#5a4300", stroke_width="1")
        for mark in track.left_marks
    ]


def trajectories(runs: Sequence[Run], pose: bool, width: float) -> list[str]:
    parts: list[str] = []
    for run in runs:
        parts.append(
            polyline(
                run.line,
                fill="none",
                stroke=run.color,
                stroke_width=f"{width}",
                stroke_linejoin="round",
                stroke_linecap="round",
                stroke_opacity="0.95",
            )
        )
        if pose:
            parts.append(
                polyline(
                    run.pose,
                    fill="none",
                    stroke=run.color,
                    stroke_width=f"{width * 0.55:.1f}",
                    stroke_dasharray=f"{width * 2:.1f} {width * 1.5:.1f}",
                    stroke_linejoin="round",
                    stroke_linecap="round",
                    stroke_opacity="0.55",
                )
            )
    return parts


def derived_markers(
    runs: Sequence[Run], size: float, text_size: float, color: str
) -> list[str]:
    parts: list[str] = []
    for run in runs:
        for boundary in run.derived:
            x, y = boundary.point
            px, py = boundary.projection
            parts.append(
                f'<line x1="{_fmt(x)}" y1="{_fmt(y)}" x2="{_fmt(px)}" y2="{_fmt(py)}" '
                f'stroke="{color}" stroke-width="{size * 0.12:.1f}" '
                f'stroke-dasharray="{size * 0.45:.1f} {size * 0.3:.1f}" '
                'stroke-opacity="0.8"/>'
            )
            half = size * 0.5
            parts.append(
                f'<g class="derived-boundary" data-sector="{boundary.sector_index}" '
                f'data-sample="{boundary.sample_index}">'
                f'<polygon points="{_fmt(x)},{_fmt(y - half)} {_fmt(x + half)},{_fmt(y)} '
                f'{_fmt(x)},{_fmt(y + half)} {_fmt(x - half)},{_fmt(y)}" '
                f'fill="{color}" stroke="#004d56" stroke-width="{size * 0.1:.1f}"/>'
                f'{text((x + half * 1.3, y - half * 0.9), f"D{boundary.sector_index}", text_size, color, weight="bold")}'
                "</g>"
            )
    return parts


def legend(
    runs: Sequence[Run],
    line_frame: bool,
    origin: tuple[float, float],
    size: float,
    text_fill: str,
    box_fill: str,
    box_opacity: str,
    width_hint: float,
) -> list[str]:
    line_height = size * 1.55
    has_derived = any(run.derived for run in runs)
    box_width = width_hint
    box_height = line_height * (len(runs) + 1 + (1 if has_derived else 0)) + size
    x, y = origin
    parts = [
        f'<rect x="{_fmt(x)}" y="{_fmt(y)}" width="{_fmt(box_width)}" '
        f'height="{_fmt(box_height)}" fill="{box_fill}" fill-opacity="{box_opacity}" '
        f'stroke="{text_fill}" stroke-opacity="0.25" rx="10"/>'
    ]
    for index, run in enumerate(runs):
        row_y = y + size + line_height * index
        parts.append(
            f'<rect x="{_fmt(x + size * 0.6)}" y="{_fmt(row_y - size * 0.7)}" '
            f'width="{_fmt(size * 1.2)}" height="{_fmt(size * 0.8)}" '
            f'fill="{run.color}"/>'
        )
        parts.append(text((x + size * 2.4, row_y), _metrics_legend(run, line_frame), size, text_fill))
    parts.append(
        text(
            (x + size * 2.4, y + size + line_height * len(runs)),
            "linea solida = linea reconstruida (D14); discontinua = pose del eje",
            size * 0.9,
            text_fill,
        )
    )
    if has_derived:
        parts.append(
            text(
                (x + size * 2.4, y + size + line_height * (len(runs) + 1)),
                "cian = frontera DERIVED (0x0001); discontinua = proyeccion al centro",
                size * 0.9,
                text_fill,
            )
        )
    return parts


def scale_bar(origin: tuple[float, float], length_mm: float, size: float, fill: str) -> list[str]:
    x, y = origin
    return [
        f'<line x1="{_fmt(x)}" y1="{_fmt(y)}" x2="{_fmt(x + length_mm)}" y2="{_fmt(y)}" '
        f'stroke="{fill}" stroke-width="{size * 0.35:.1f}"/>',
        text((x, y - size * 0.6), f"{length_mm / 1000.0:.1f} m", size, fill),
    ]


# ── overlay: SVG real de la pista + trayectorias ────────────────────────────
def read_viewbox(svg_text: str) -> tuple[float, float, float, float]:
    """Primer `viewBox` del SVG como `(x0, y0, x1, y1)`."""
    match = re.search(r'viewBox\s*=\s*"([^"]+)"', svg_text)
    if not match:
        raise ValueError("el SVG no tiene viewBox")
    values = [float(value) for value in re.split(r"[,\s]+", match.group(1).strip())]
    if len(values) != 4:
        raise ValueError(f"viewBox invalido: {match.group(1)!r}")
    x0, y0, width, height = values
    return x0, y0, x0 + width, y0 + height


_RECT_RE = re.compile(r"<rect\b[^>]*>", re.DOTALL)
_FILL_STYLE_RE = re.compile(r"fill\s*:\s*(#[0-9a-fA-F]{3,8})", re.IGNORECASE)
_FILL_ATTR_RE = re.compile(r'fill\s*=\s*"(#[0-9a-fA-F]{3,8})"', re.IGNORECASE)


def detect_background_color(svg_text: str, fallback: str = "#000000") -> str:
    """Color del primer `<rect>` con `fill:#...` (inline); fallback si no hay."""
    for match in _RECT_RE.finditer(svg_text):
        tag = match.group(0)
        style = re.search(r'style\s*=\s*"([^"]*)"', tag, re.IGNORECASE)
        if style:
            fill = _FILL_STYLE_RE.search(style.group(1))
            if fill:
                return fill.group(1).lower()
        fill = _FILL_ATTR_RE.search(tag)
        if fill:
            return fill.group(1).lower()
    return fallback.lower()


def panel_layout(
    viewbox: tuple[float, float, float, float],
    points: Sequence[tuple[float, float]],
    margin: float = PANEL_MARGIN_MM,
) -> PanelLayout:
    """Panel vertical a la derecha del circuito (D14)."""
    _x0, y0, x1, y1 = viewbox
    max_x = max((point[0] for point in points), default=x1)
    y = y0 + 40.0
    return PanelLayout(
        x=max(x1, max_x) + margin,
        y=y,
        width=PANEL_WIDTH_MM,
        viewbox=viewbox,
        height=max(y1 - y, PANEL_MIN_HEIGHT_MM),
    )


def _overlay_shapes(
    track: Track, runs: Sequence[Run], pose: bool
) -> list[str]:
    parts = _marks(track, 9)
    parts.extend(_start_end_markers(track, 14, 34))
    parts.extend(trajectories(runs, pose, 9))
    parts.extend(derived_markers(runs, 20, 30, "#00e5ff"))
    return parts


def _panel_icon(
    kind: str, x: float, y: float, size: float = 22.0, color: str = "#f2f2f2"
) -> str:
    """Icono inline del panel (siempre `<path>`/`<line>`/`<circle>`)."""
    stroke = f'fill="none" stroke="{color}" stroke-width="2.6" stroke-linecap="round"'
    if kind == "arrow":
        return (
            f'<path class="f43e-icon-arrow" d="M {_fmt(x)} {_fmt(y + size)} '
            f'L {_fmt(x + size)} {_fmt(y)} L {_fmt(x)} {_fmt(y)}" {stroke}/>'
        )
    if kind == "flag":
        return (
            f'<path class="f43e-icon-flag" d="M {_fmt(x)} {_fmt(y)} '
            f'L {_fmt(x)} {_fmt(y + size)} M {_fmt(x)} {_fmt(y)} '
            f'L {_fmt(x + size * 0.75)} {_fmt(y + size * 0.3)} '
            f'L {_fmt(x)} {_fmt(y + size * 0.6)}" {stroke}/>'
        )
    if kind == "ruler":
        return (
            f'<line class="f43e-icon-ruler" x1="{_fmt(x)}" y1="{_fmt(y + size)}" '
            f'x2="{_fmt(x + size)}" y2="{_fmt(y)}" {stroke}/>'
        )
    if kind == "dots":
        return (
            f'<circle class="f43e-icon-dots" cx="{_fmt(x + size * 0.3)}" '
            f'cy="{_fmt(y + size * 0.6)}" r="{_fmt(size * 0.18)}" fill="{color}"/>'
            f'<circle class="f43e-icon-dots" cx="{_fmt(x + size * 0.7)}" '
            f'cy="{_fmt(y + size * 0.35)}" r="{_fmt(size * 0.18)}" fill="{color}"/>'
        )
    if kind == "line":
        return (
            f'<line class="f43e-icon-line" x1="{_fmt(x)}" y1="{_fmt(y + size)}" '
            f'x2="{_fmt(x + size)}" y2="{_fmt(y)}" {stroke}/>'
        )
    if kind == "wave":
        return (
            f'<path class="f43e-icon-wave" d="M {_fmt(x)} {_fmt(y + size * 0.6)} '
            f'Q {_fmt(x + size * 0.25)} {_fmt(y)} {_fmt(x + size * 0.5)} '
            f'{_fmt(y + size * 0.6)} T {_fmt(x + size)} {_fmt(y + size * 0.6)}" '
            f'{stroke}/>'
        )
    if kind == "check":
        return (
            f'<path class="f43e-icon-check" d="M {_fmt(x)} {_fmt(y + size * 0.5)} '
            f'L {_fmt(x + size * 0.35)} {_fmt(y + size * 0.85)} '
            f'L {_fmt(x + size)} {_fmt(y + size * 0.15)}" {stroke}/>'
        )
    if kind == "cross":
        return (
            f'<path class="f43e-icon-cross" d="M {_fmt(x)} {_fmt(y)} '
            f'L {_fmt(x + size)} {_fmt(y + size)} M {_fmt(x + size)} {_fmt(y)} '
            f'L {_fmt(x)} {_fmt(y + size)}" {stroke}/>'
        )
    return ""


def _text_width(content: str, size: float) -> float:
    return len(content) * size * 0.6


def _panel_value(
    value, digits: int, suffix: str = "", sign: bool = False
) -> str:
    if value is None:
        return "-"
    try:
        number = float(value)
    except (TypeError, ValueError):
        return str(value)
    spec = f"{{:+.{digits}f}}" if sign else f"{{:.{digits}f}}"
    return spec.format(number) + suffix


def _panel_fragment(
    runs: Sequence[Run],
    line_frame: bool,
    title: str,
    panel: PanelLayout,
) -> str:
    run = runs[0] if runs else None
    metrics = run.metrics if run is not None else {}
    trace_color = run.color if run is not None else FALLBACK_COLORS[0]
    x0, y0, x1, y1 = panel.viewbox
    x = panel.x + PANEL_PAD_MM
    width = panel.width
    height = panel.height if panel.height > 0.0 else max(y1 - y0, 1.0)
    bottom = panel.y + height
    tick_x = panel.x + width - PANEL_PAD_MM - 22.0

    scale = metrics.get("scale")
    scale_ok = scale is not None and scale <= 1.04
    error_end = metrics.get("error_end_mm")
    error_ok = error_end is not None and error_end <= 500.0
    first_marks = metrics.get("first_marks") or []
    first_worst = max(
        (mark.get("line_error_mm", float("inf")) for mark in first_marks),
        default=None,
    )
    first_ok = (
        bool(first_marks)
        and first_worst is not None
        and first_worst <= 150.0
    )
    line_residual = metrics.get("line_residual_mean_mm")
    pose_residual = metrics.get("pose_residual_mean_mm")
    line_ok = (
        line_residual is not None
        and pose_residual is not None
        and line_residual < pose_residual
    )
    quality_ok = scale_ok and error_ok and first_ok and line_ok

    parts = [
        f'<g id="f43e-panel" data-x="{_fmt(panel.x)}" '
        f'data-y="{_fmt(panel.y)}" '
        f'data-viewbox="{_fmt(x0)} {_fmt(y0)} {_fmt(x1)} {_fmt(y1)}" '
        f'data-width="{_fmt(width)}" data-height="{_fmt(height)}" '
        f'data-start-frame="{html.escape(str(metrics.get("start_frame", "legacy")))}" '
        f'data-start-anchor-offset-mm="{float(metrics.get("start_anchor_offset_mm", 0.0)):.1f}" '
        f'data-start-anchor-offset-source="{html.escape(str(metrics.get("start_anchor_offset_source", "default")))}" '
        f'data-d33="{"pass" if quality_ok else "fail"}">'
    ]

    # 1) Cabecera: solo pista + timestamp.
    head = title.partition(" | ")[0]
    cy = panel.y + PANEL_PAD_MM
    title_y = cy + PANEL_TITLE_SIZE
    parts.append(
        text((x, title_y), head, PANEL_TITLE_SIZE, "#f2f2f2", weight="bold")
    )
    cy = title_y + 8.0

    # 2) Trazas: linea, pose y circuito original atenuado.
    cy += PANEL_SECTION_GAP_MM
    parts.append(
        text((x, cy), "TRAZAS", PANEL_SECTION_SIZE, "#ffd24d", weight="bold")
    )
    cy += 16.0
    traces = (
        (
            "f43e-key-solid",
            f'stroke="{trace_color}" stroke-width="6"',
            "Línea reconstruida",
            "array de 24 sensores",
        ),
        (
            "f43e-key-dashed",
            f'stroke="{trace_color}" stroke-width="4" stroke-dasharray="18 13.5"',
            "Pose odometría",
            "pose del eje",
        ),
        (
            "f43e-key-base",
            'stroke="#ffffff" stroke-opacity="0.55" stroke-width="6"',
            "Circuito original",
            "fondo de la pista atenuado",
        ),
    )
    for class_name, stroke_attrs, label, note in traces:
        middle = cy + PANEL_TRACE_ROW_MM / 2.0
        parts.append(
            f'<line class="{class_name}" x1="{_fmt(x)}" y1="{_fmt(middle)}" '
            f'x2="{_fmt(x + 90.0)}" y2="{_fmt(middle)}" {stroke_attrs}/>'
        )
        parts.append(
            text((x + 110.0, middle + 7.0), label, PANEL_LABEL_SIZE, "#f2f2f2")
        )
        parts.append(
            text((x + 110.0, middle + 28.0), note, PANEL_NOTE_SIZE, "#a8a8b4")
        )
        cy += PANEL_TRACE_ROW_MM

    # 3) Metricas: d_theta, muestras, longitud y residual.
    cy += PANEL_SECTION_GAP_MM
    parts.append(
        text((x, cy), "MÉTRICAS", PANEL_SECTION_SIZE, "#ffd24d", weight="bold")
    )
    cy += 16.0
    length_mm = metrics.get("line_arc_length_mm")
    if length_mm is None:
        length_mm = metrics.get("line_length_mm")
    rows = (
        (
            "arrow",
            "d_theta",
            _panel_value(metrics.get("d_theta_deg"), 1, " deg", sign=True)
            if metrics.get("d_theta_deg") is not None
            else "-",
            "giro residual en meta",
        ),
        (
            "dots",
            "muestras",
            str(metrics.get("line_samples", "-")),
            "puntos de la línea",
        ),
        (
            "line",
            "longitud",
            (
                f"{float(length_mm) / 1000.0:.2f} m"
                if length_mm is not None
                else "-"
            ),
            "arco reconstruido",
        ),
        (
            "wave",
            "residual",
            _panel_value(metrics.get("line_residual_mean_mm"), 1, " mm"),
            "error medio a la pista",
        ),
    )
    for icon, label, value, note in rows:
        row_y = cy + PANEL_METRIC_ROW_MM / 2.0 + 8.0
        parts.append(_panel_icon(icon, x, row_y - 20.0))
        parts.append(text((x + 40.0, row_y), label, PANEL_LABEL_SIZE, "#f2f2f2"))
        parts.append(
            text(
                (x + 300.0, row_y),
                value,
                PANEL_VALUE_SIZE,
                "#ffffff",
                weight="bold",
                data_width=_text_width(value, PANEL_VALUE_SIZE),
            )
        )
        parts.append(
            text((x + 40.0, row_y + 30.0), note, PANEL_NOTE_SIZE, "#a8a8b4")
        )
        cy += PANEL_METRIC_ROW_MM

    # 4) Calidad: 4 criterios con tick verde/X roja.
    cy += PANEL_SECTION_GAP_MM
    parts.append(
        text((x, cy), "CALIDAD", PANEL_SECTION_SIZE, "#ffd24d", weight="bold")
    )
    cy += 16.0
    quality_rows = (
        (
            "ruler",
            "escala",
            _panel_value(scale, 4),
            "<= 1.04",
            "escala de la línea",
            scale_ok,
        ),
        (
            "flag",
            "error END",
            _panel_value(error_end, 1, " mm"),
            "<= 500 mm",
            "residuo al punto de meta",
            error_ok,
        ),
        (
            "dots",
            "marcas iniciales",
            (
                f"{float(first_worst):.1f} mm"
                if first_worst is not None and first_worst != float("inf")
                else "-"
            ),
            "<= 150 mm",
            "peor de las 3 primeras",
            first_ok,
        ),
        (
            "line",
            "ajuste línea/pose",
            (
                f"{float(line_residual):.1f} / {float(pose_residual):.1f} mm"
                if line_residual is not None and pose_residual is not None
                else "-"
            ),
            "L < P",
            "L=línea · P=pose · debe ser L < P",
            line_ok,
        ),
    )
    for icon, label, value, threshold, note, passed in quality_rows:
        row_y = cy + PANEL_QUALITY_ROW_MM / 2.0 + 8.0
        parts.append(_panel_icon(icon, x, row_y - 20.0))
        parts.append(text((x + 40.0, row_y), label, PANEL_LABEL_SIZE, "#f2f2f2"))
        parts.append(
            text(
                (x + 300.0, row_y),
                value,
                PANEL_VALUE_SIZE,
                "#ffffff",
                weight="bold",
                data_width=_text_width(value, PANEL_VALUE_SIZE),
            )
        )
        parts.append(
            text((x + 600.0, row_y), threshold, PANEL_NOTE_SIZE, "#d8d8e0")
        )
        parts.append(
            text((x + 40.0, row_y + 30.0), note, PANEL_NOTE_SIZE, "#a8a8b4")
        )
        tick_class = "f43e-quality-pass" if passed else "f43e-quality-fail"
        tick_kind = "check" if passed else "cross"
        tick_color = "#22c55e" if passed else "#ef4444"
        parts.append(
            _panel_icon(
                tick_kind,
                tick_x,
                row_y - 20.0,
                size=22.0,
                color=tick_color,
            ).replace(
                f'class="f43e-icon-{tick_kind}"',
                f'class="f43e-icon-{tick_kind} {tick_class}"',
                1,
            )
        )
        cy += PANEL_QUALITY_ROW_MM

    # 5) Pie: solo la barra de escala.
    parts.extend(scale_bar((x, bottom - 52.0), 500.0, PANEL_NOTE_SIZE, "#f2f2f2"))
    parts.append("</g>")
    return "\n".join(parts)


def overlay_fragment(
    track: Track,
    runs: Sequence[Run],
    pose: bool,
    line_frame: bool,
    title: str,
    panel: Optional[PanelLayout] = None,
) -> str:
    parts = ['<g id="f43e-overlay">']
    parts.extend(_overlay_shapes(track, runs, pose))
    if panel is None:
        legend_width = max(
            [len(_metrics_legend(run, line_frame)) for run in runs]
            + ([70] if any(run.derived for run in runs) else [0])
        )
        parts.extend(
            legend(
                runs,
                line_frame,
                origin=(40, 100),
                size=30,
                text_fill="#f2f2f2",
                box_fill=OVERLAY_BG,
                box_opacity="0.85",
                width_hint=60 + 17.5 * legend_width,
            )
        )
        parts.append(text((40, 72), title, 30, "#f2f2f2", weight="bold"))
        parts.extend(scale_bar((2400, 1440), 500.0, 30, "#f2f2f2"))
        parts.append("</g>")
        return "\n".join(parts)
    parts.append("</g>")
    parts.append(_panel_fragment(runs, line_frame, title, panel))
    return "\n".join(parts)


def _insert_after_svg_open(raw: str, snippet: str) -> str:
    match = re.search(r"<svg\b[^>]*>", raw, re.DOTALL)
    if not match:
        return snippet + "\n" + raw
    return raw[: match.end()] + "\n" + snippet + "\n" + raw[match.end() :]


def _rewrite_viewbox(
    raw: str, viewbox: tuple[float, float, float, float]
) -> str:
    """Reescribe `viewBox`/`width`/`height` solo en el tag `<svg>` raíz."""
    match = re.search(r"<svg\b[^>]*>", raw, re.DOTALL)
    if not match:
        return raw
    x0, y0, x1, y1 = viewbox
    width, height = x1 - x0, y1 - y0
    tag = match.group(0).rstrip()
    closing = ">"
    body = tag[:-1].rstrip() if tag.endswith(">") else tag
    if body.endswith("/"):
        body = body[:-1].rstrip()
        closing = "/>"
    attributes = (
        ("viewBox", f"{x0:.1f} {y0:.1f} {width:.1f} {height:.1f}"),
        ("width", f"{width / 10.0:.4g}cm"),
        ("height", f"{height / 10.0:.4g}cm"),
    )
    for name, value in attributes:
        pattern = rf'\b{name}="[^"]*"'
        if re.search(pattern, body):
            body = re.sub(pattern, f'{name}="{value}"', body, count=1)
        else:
            body = f'{body} {name}="{value}"'
    return raw[: match.start()] + body + closing + raw[match.end() :]


def render_overlay(
    track_svg: Path,
    fragment: str,
    out: Path,
    extra_points: Sequence[tuple[float, float]] = (),
    *,
    background: Optional[str] = None,
    panel: Optional[PanelLayout] = None,
    viewbox: Optional[tuple[float, float, float, float]] = None,
) -> None:
    raw = track_svg.read_text(encoding="utf-8")
    declaration = raw.find("?>")
    if declaration != -1:
        raw = raw[declaration + 2 :]
    match = re.search(r'viewBox="([^"]+)"', raw)
    if viewbox is not None:
        base = viewbox
    elif match:
        values = [float(value) for value in re.split(r"[,\s]+", match.group(1).strip())]
        if len(values) != 4:
            raise ValueError(f"viewBox invalido: {match.group(1)!r}")
        base = (values[0], values[1], values[0] + values[2], values[1] + values[3])
    else:
        base = None

    need_expand = bool(extra_points) or panel is not None
    final = base
    if need_expand and base is not None:
        x0, y0, x1, y1 = base
        for x, y in extra_points:
            x0, x1 = min(x0, x), max(x1, x)
            y0, y1 = min(y0, y), max(y1, y)
        if panel is not None:
            px0, py0, px1, py1 = panel.bounds()
            x0, y0 = min(x0, px0), min(y0, py0)
            x1, y1 = max(x1, px1), max(y1, py1)
        pad = 80.0
        final = (x0 - pad, y0 - pad, x1 + pad, y1 + pad)
        raw = _rewrite_viewbox(raw, final)
    elif viewbox is not None:
        raw = _rewrite_viewbox(raw, viewbox)
        final = viewbox

    style = (
        f'<style id="{TRACK_OPACITY_STYLE_ID}">'
        'path[style*="stroke:#ffffff"], path[style*="stroke:#efefef"], '
        f'path[style*="stroke:#fff"] {{ opacity: {TRACK_BASE_OPACITY:.2f}; }}'
        "</style>"
    )
    if background is not None and final is not None:
        color = (
            detect_background_color(raw)
            if str(background).lower() == "auto"
            else str(background)
        )
        bx0, by0, bx1, by1 = final
        snippet = (
            f'<rect class="overlay-background" x="{_fmt(bx0)}" '
            f'y="{_fmt(by0)}" width="{_fmt(bx1 - bx0)}" '
            f'height="{_fmt(by1 - by0)}" fill="{color}"/>'
        )
        raw = _insert_after_svg_open(raw, snippet)
        raw = raw.replace(snippet, snippet + "\n" + style, 1)
    else:
        raw = _insert_after_svg_open(raw, style)

    close = raw.rindex("</svg>")
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(raw[:close] + "\n" + fragment + "\n" + raw[close:], encoding="utf-8")


# ── plot: lienzo limpio, rejilla, ejes y escala ─────────────────────────────
def plot_bounds(track: Track, runs: Sequence[Run]) -> tuple[float, float, float, float]:
    points = list(track.points)
    for run in runs:
        points.extend(run.line)
        points.extend(run.pose)
    x0, y0, x1, y1 = _bounds(points)
    return x0 - PAD_MM, y0 - PAD_MM, x1 + PAD_MM, y1 + PAD_MM


def legend_height(runs: Sequence[Run], size: float) -> float:
    return size * 1.55 * (len(runs) + 1) + size


def render_plot(track: Track, runs: Sequence[Run], pose: bool, line_frame: bool, title: str, out: Path) -> None:
    x0, y0, x1, y1 = plot_bounds(track, runs)
    width, height = x1 - x0, y1 - y0
    header = 80 + legend_height(runs, 30)
    view_y = y0 - header
    view_h = height + header
    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="{_fmt(x0)} {_fmt(view_y)} '
        f'{_fmt(width)} {_fmt(view_h)}" width="{width / 1000:.3f}m" height="{view_h / 1000:.3f}m">',
        f'<rect x="{_fmt(x0)}" y="{_fmt(view_y)}" width="{_fmt(width)}" '
        f'height="{_fmt(view_h)}" fill="{PLOT_BG}"/>',
        f'<line x1="{_fmt(x0)}" y1="{_fmt(y0)}" x2="{_fmt(x1)}" y2="{_fmt(y0)}" '
        f'stroke="{PLOT_TEXT}" stroke-width="3"/>',
    ]
    # rejilla + etiquetas cada 500 mm
    step = GRID_MM
    gx = math.ceil(x0 / step) * step
    while gx <= x1:
        parts.append(
            f'<line x1="{_fmt(gx)}" y1="{_fmt(y0)}" x2="{_fmt(gx)}" y2="{_fmt(y1)}" '
            f'stroke="{PLOT_GRID}" stroke-width="2"/>'
        )
        parts.append(text((gx + 4, y0 + 26), f"{gx:.0f}", 17, "#8a8a95"))
        gx += step
    gy = math.ceil(y0 / step) * step
    while gy <= y1:
        parts.append(
            f'<line x1="{_fmt(x0)}" y1="{_fmt(gy)}" x2="{_fmt(x1)}" y2="{_fmt(gy)}" '
            f'stroke="{PLOT_GRID}" stroke-width="2"/>'
        )
        parts.append(text((x0 + 6, gy - 5), f"{gy:.0f}", 17, "#8a8a95"))
        gy += step
    parts.append(_track_centerline(track))
    parts.extend(_marks(track, 6))
    parts.extend(_start_end_markers(track, 10, 20))
    parts.extend(trajectories(runs, pose, 8))
    parts.extend(derived_markers(runs, 14, 22, "#00838f"))
    parts.append(text((x0 + 20, view_y + 46), title, 30, PLOT_TEXT, weight="bold"))
    legend_width = max(
        [len(_metrics_legend(run, line_frame)) for run in runs]
        + ([70] if any(run.derived for run in runs) else [0])
    )
    parts.extend(
        legend(
            runs,
            line_frame,
            origin=(x0 + 20, view_y + 60),
            size=30,
            text_fill=PLOT_TEXT,
            box_fill="#ffffff",
            box_opacity="0.9",
            width_hint=32 + 17.5 * legend_width,
        )
    )
    parts.extend(scale_bar((x1 - 640, y1 - 60), 500.0, 30, PLOT_TEXT))
    parts.append("</svg>")
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text("\n".join(parts) + "\n", encoding="utf-8")


# ── Self-test ───────────────────────────────────────────────────────────────
def _selftest(tmp: Path) -> int:
    from reconstruct_track_line import _selftest_stadium_svg

    failures: list[str] = []
    cases = 0

    def check(name: str, condition: bool, detail: str = "") -> None:
        nonlocal cases
        cases += 1
        if not condition:
            failures.append(f"{name}{(': ' + detail) if detail else ''}")

    svg_path = tmp / "track.svg"
    svg_path.write_text(_selftest_stadium_svg(), encoding="utf-8")
    ids = [f"Sketch_w{index:04d}" for index in range(2, 7)]
    track = load_track(svg_path, expected_marks=5, left_mark_ids=ids)

    line_a = [(150.0 + 10.0 * i, 120.0) for i in range(40)]
    pose_a = [(x - 90.0, y) for x, y in line_a]
    metrics_ok = {
        "d_theta_deg": -5.8,
        "error_end_mm": 102.6,
        "scale": 0.981,
        "d33_pass": True,
        "first_marks": [
            {"line_error_mm": 80.0},
            {"line_error_mm": 90.0},
            {"line_error_mm": 100.0},
        ],
        "line_residual_mean_mm": 20.0,
        "pose_residual_mean_mm": 30.0,
        "line_samples": 40,
        "line_arc_length_mm": 900.0,
    }
    metrics_bad = {
        "d_theta_deg": -20.99,
        "error_end_mm": 505.8,
        "scale": 0.978,
        "d33_pass": False,
        "first_marks": [{"line_error_mm": 200.0}],
        "line_residual_mean_mm": 40.0,
        "pose_residual_mean_mm": 30.0,
        "line_samples": 40,
        "line_arc_length_mm": 900.0,
    }
    runs = [
        Run("b2-900", Path("a.csv"), line_a, pose_a, metrics_ok, speed_color("b2-900", 0)),
        Run("b2-1500", Path("b.csv"), line_a, pose_a, metrics_bad, speed_color("b2-1500", 1)),
    ]
    check("color.speed_900", runs[0].color == SPEED_COLORS["900"], runs[0].color)
    check("color.speed_1500", runs[1].color == SPEED_COLORS["1500"], runs[1].color)
    check("color.fallback", speed_color("otra", 7) == FALLBACK_COLORS[7 % len(FALLBACK_COLORS)])

    fragment = overlay_fragment(track, runs, True, True, "titulo <&>")
    check("overlay.escapes_title", "titulo &lt;&amp;&gt;" in fragment)
    check("overlay.two_lines", fragment.count("<polyline") == 4)  # line+pose por run
    check("overlay.legend_label", "b2-900" in fragment and "d33 FAIL" in fragment)

    overlay_path = tmp / "out-overlay.svg"
    render_overlay(svg_path, fragment, overlay_path)
    overlay_tree = ET.parse(overlay_path).getroot()
    overlay_ids = {elem.get("id") for elem in overlay_tree.iter() if elem.get("id")}
    check("overlay.parses", overlay_tree.tag.endswith("svg"))
    check("overlay.keeps_track", "g4902" in overlay_ids, str(sorted(overlay_ids)[:5]))
    check("overlay.keeps_sketch", "Sketch_w0001" in overlay_ids)
    check("overlay.has_group", "f43e-overlay" in overlay_ids)
    overlay_text = overlay_path.read_text(encoding="utf-8")
    check("overlay.no_nan", "nan" not in overlay_text.lower())
    check("overlay.legacy_no_panel", "f43e-panel" not in overlay_text)
    check("overlay.legacy_no_background", "overlay-background" not in overlay_text)

    viewbox = read_viewbox(svg_path.read_text(encoding="utf-8"))
    check("viewbox.read", viewbox == (0.0, 0.0, 1200.0, 600.0), str(viewbox))
    check(
        "background.fallback",
        detect_background_color("<svg></svg>") == "#000000",
    )
    check(
        "background.style",
        detect_background_color(
            '<svg><rect style="fill:#123456;fill-opacity:1"/></svg>'
        )
        == "#123456",
    )
    check(
        "background.attr",
        detect_background_color('<svg><rect fill="#ABCDEF"/></svg>')
        == "#abcdef",
    )
    check(
        "background.none_skip",
        detect_background_color(
            '<svg><rect style="fill:none"/><rect fill="#010203"/></svg>'
        )
        == "#010203",
    )
    panel = panel_layout(viewbox, line_a + pose_a)
    check(
        "panel.x",
        panel.x >= max(viewbox[2], max(x for x, _ in line_a + pose_a)) + 120.0,
        str(panel.x),
    )
    check(
        "panel.geometry",
        panel.y == 40.0
        and panel.width == 900.0
        and panel.height >= 1320.0,
        f"{panel.y}/{panel.width}/{panel.height}",
    )

    panel_fragment = overlay_fragment(
        track, runs, True, True, "panel <&>", panel=panel
    )
    panel_body = panel_fragment.split('id="f43e-panel"', 1)[1]
    check("panel.group", 'id="f43e-panel"' in panel_fragment)
    check("panel.no_polyline", "<polyline" not in panel_body)
    check("panel.dashed", "stroke-dasharray" in panel_body)
    check("panel.simple_header", "Overlay odometria" not in panel_body)
    check("panel.trace_color", 'stroke="#3fa9f5"' in panel_body)
    check("panel.trace_base", "f43e-key-base" in panel_body)
    check(
        "panel.trace_base_style",
        'stroke="#ffffff"' in panel_body
        and 'stroke-opacity="0.55"' in panel_body,
    )
    for class_name in (
        "f43e-key-solid",
        "f43e-key-dashed",
        "f43e-quality-pass",
    ):
        check(f"panel.icon.{class_name}", class_name in panel_body)
    for label in (
        "TRAZAS",
        "MÉTRICAS",
        "CALIDAD",
        "Línea reconstruida",
        "Pose odometría",
        "Circuito original",
        "fondo de la pista atenuado",
        "ajuste línea/pose",
        "L=línea · P=pose · debe ser L &lt; P",
    ):
        check(f"panel.label.{label}", label in panel_body)
    check("panel.d33_pass", 'data-d33="pass"' in panel_fragment)
    check("panel.no_visible_d33", "D33 PASS" not in panel_body and "D33 FAIL" not in panel_body)
    check("panel.no_threshold_note", "verde: dentro de umbral" not in panel_body)
    check("panel.no_footer_note", "fondo: pista" not in panel_body)
    section_ys = []
    for name in ("TRAZAS", "MÉTRICAS", "CALIDAD"):
        match = re.search(
            rf'<text[^>]*y="([-\d.]+)"[^>]*>{name}</text>', panel_body
        )
        section_ys.append(float(match.group(1)) if match else None)
    check(
        "panel.section_gap",
        all(
            section_ys[index] is not None
            and section_ys[index + 1] is not None
            and section_ys[index + 1] - section_ys[index] >= 30.0
            for index in range(len(section_ys) - 1)
        ),
        str(section_ys),
    )
    check("panel.value_data_width", 'data-width=' in panel_body)
    check("panel.ajuste_value", "20.0 / 30.0 mm" in panel_body)
    check("panel.ajuste_desc", "L=línea · P=pose · debe ser L &lt; P" in panel_body)
    worst_width = _text_width("999.9 / 999.9 mm", PANEL_VALUE_SIZE)
    real_width = _text_width("63.2 / 57.0 mm", PANEL_VALUE_SIZE)
    check(
        "panel.no_overlap_worst",
        300.0 + worst_width <= 600.0 - 4.0,
        f"{300.0 + worst_width:.1f} > {600.0 - 4.0:.1f}",
    )
    check(
        "panel.no_overlap_real",
        300.0 + real_width <= 600.0 - 4.0,
        f"{300.0 + real_width:.1f} > {600.0 - 4.0:.1f}",
    )
    check("panel.escapes_title", "panel &lt;&amp;&gt;" in panel_body)

    mixed_fragment = overlay_fragment(
        track, [runs[1]], True, True, "mixed", panel=panel
    )
    mixed_body = mixed_fragment.split('id="f43e-panel"', 1)[1]
    check("panel.d33_fail", 'data-d33="fail"' in mixed_fragment)
    check(
        "panel.mixed_no_visible_d33",
        "D33 PASS" not in mixed_body and "D33 FAIL" not in mixed_body,
    )
    check("panel.quality_fail", "f43e-quality-fail" in mixed_body)

    outside = (2000.0, 100.0)
    panel_path = tmp / "panel-overlay.svg"
    render_overlay(
        svg_path,
        panel_fragment,
        panel_path,
        extra_points=list(line_a) + list(pose_a) + [outside],
        background="auto",
        panel=panel,
        viewbox=viewbox,
    )
    panel_text = panel_path.read_text(encoding="utf-8")
    check(
        "track_opacity.style",
        'id="f43e-track-opacity"' in panel_text
        and 'path[style*="stroke:#ffffff"]' in panel_text
        and 'path[style*="stroke:#efefef"]' in panel_text
        and 'path[style*="stroke:#fff"]' in panel_text
        and "opacity: 0.55" in panel_text,
    )
    final = read_viewbox(panel_text)
    check("panel.expands", final[2] >= panel.x + panel.width, str(final))
    check("panel.covers_outside", final[2] >= outside[0] + 80.0 - 0.2, str(final))
    background_match = re.search(
        r'<rect class="overlay-background" x="([-\d.]+)" y="([-\d.]+)" '
        r'width="([-\d.]+)" height="([-\d.]+)" fill="([^"]+)"/>',
        panel_text,
    )
    check("background.rect", background_match is not None)
    if background_match:
        bx, by, bw, bh, fill = background_match.groups()
        check(
            "background.covers",
            abs(float(bx) - final[0]) <= 0.2
            and abs(float(by) - final[1]) <= 0.2
            and abs(float(bx) + float(bw) - final[2]) <= 0.2
            and abs(float(by) + float(bh) - final[3]) <= 0.2,
            f"{bx},{by},{bw},{bh} vs {final}",
        )
        check("background.color", fill == "#000000", fill)
    check(
        "background.first",
        panel_text.index("overlay-background")
        < panel_text.index("<path")
        < panel_text.index("f43e-overlay"),
    )

    root_svg = (
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 10 10">'
        '<rect width="7" height="3"/></svg>'
    )
    rewritten = _rewrite_viewbox(root_svg, (0.0, 0.0, 20.0, 20.0))
    check(
        "rewrite.root_viewbox",
        'viewBox="0.0 0.0 20.0 20.0"' in rewritten,
        rewritten,
    )
    check(
        "rewrite.root_size",
        'width="2cm"' in rewritten and 'height="2cm"' in rewritten,
        rewritten,
    )
    check(
        "rewrite.nested_rect",
        '<rect width="7" height="3"/>' in rewritten,
        rewritten,
    )
    root_no_size = (
        '<svg xmlns="http://www.w3.org/2000/svg">'
        '<rect width="7" height="3"/></svg>'
    )
    rewritten_no_size = _rewrite_viewbox(root_no_size, (0.0, 0.0, 20.0, 20.0))
    check(
        "rewrite.adds_missing",
        'viewBox="0.0 0.0 20.0 20.0"' in rewritten_no_size
        and 'width="2cm"' in rewritten_no_size
        and 'height="2cm"' in rewritten_no_size
        and '<rect width="7" height="3"/>' in rewritten_no_size,
        rewritten_no_size,
    )

    plot_path = tmp / "out-plot.svg"
    render_plot(track, runs, True, True, "titulo", plot_path)
    plot_tree = ET.parse(plot_path).getroot()
    plot_text = plot_path.read_text(encoding="utf-8")
    check("plot.parses", plot_tree.tag.endswith("svg"))
    check("plot.has_grid", plot_text.count('stroke="#e2e2e6"') >= 4)
    check("plot.has_centerline", 'stroke="#b9b9c2"' in plot_text)
    check("plot.has_start_end", ">START<" in plot_text and ">END<" in plot_text)
    check("plot.has_scale_bar", ">0.5 m<" in plot_text)
    check("plot.no_nan", "nan" not in plot_text.lower())
    check(
        "plot.line_count",
        plot_text.count("<polyline") == 1 + 2 * 2,  # centro de pista + line+pose por run
        str(plot_text.count("<polyline")),
    )

    # F2.1: fronteras DERIVED del mapa marcadas sobre la trayectoria.
    from analyze_robotracer_map import MapDump, Sample, Sector

    dump = MapDump(
        samples=[Sample(0, 0.0, 0.0, 0.0)],
        sectors=[
            Sector(0, 0, 1, "turn", 1, 100, 0, 0, 0, 1),
            Sector(1, 1, 2, "straight", 0, 100, 0, 0, 0, 0),
        ],
    )
    derived = derived_from_dump(dump, track, frame_similarity(track))
    check("derived.count", len(derived) == 1, str(len(derived)))
    check(
        "derived.only_flag",
        derived and derived[0].sector_index == 0 and derived[0].sample_index == 0,
        str(derived),
    )
    run_derived = Run(
        "b2-900",
        Path("a.csv"),
        line_a,
        pose_a,
        metrics_ok,
        speed_color("b2-900", 0),
        derived,
    )
    derived_fragment = overlay_fragment(track, [run_derived], False, True, "derived")
    check("overlay.derived_marker", 'data-sector="0"' in derived_fragment and "D0" in derived_fragment)
    check("overlay.derived_legend", "DERIVED" in derived_fragment)
    render_plot(track, [run_derived], False, True, "derived", tmp / "derived-plot.svg")
    derived_plot = (tmp / "derived-plot.svg").read_text(encoding="utf-8")
    check("plot.derived_marker", 'data-sector="0"' in derived_plot and "D0" in derived_plot)

    # Una captura real de fixture: el pipeline completo (CSV -> run -> SVG).
    start_heading = math.atan2(-track.start_tangent[1], track.start_tangent[0])
    cos_r, sin_r = math.cos(-start_heading), math.sin(-start_heading)

    def to_robot(point_up):
        x = point_up[0] - track.start_point[0]
        y = point_up[1] + track.start_point[1]
        return (cos_r * x - sin_r * y, sin_r * x + cos_r * y)

    up_points = [(x, -y) for x, y in track.points]
    cumulative = [0.0]
    for index in range(len(up_points)):
        cumulative.append(
            cumulative[-1]
            + math.dist(up_points[index], up_points[(index + 1) % len(up_points)])
        )
    perimeter = cumulative[-1]

    def line_at(s_value: float):
        s_value %= perimeter
        lo, hi = 0, len(cumulative) - 1
        while lo < hi:
            mid = (lo + hi) // 2
            if cumulative[mid] < s_value:
                lo = mid + 1
            else:
                hi = mid
        index = max(1, lo)
        span = cumulative[index] - cumulative[index - 1]
        ratio = 0.0 if span <= 0 else (s_value - cumulative[index - 1]) / span
        a = up_points[(index - 1) % len(up_points)]
        b = up_points[index % len(up_points)]
        return (a[0] + ratio * (b[0] - a[0]), a[1] + ratio * (b[1] - a[1]))

    rows = {"x": [], "y": [], "theta_deg": [], "line_offset": []}
    for step in range(int(round(track.lap_mm / 10.0)) + 1):
        s_value = track.start_s_mm + step * 10.0
        line_point = line_at(s_value)
        next_point = line_at(s_value + 1.0)
        heading = math.atan2(next_point[1] - line_point[1], next_point[0] - line_point[0])
        axle = (
            line_point[0] - 111.6 * math.cos(heading),
            line_point[1] - 111.6 * math.sin(heading),
        )
        robot = to_robot(axle)
        rows["x"].append(robot[0])
        rows["y"].append(robot[1])
        rows["theta_deg"].append(math.degrees(heading - start_heading))
        rows["line_offset"].append(0.0)
    end = len(rows["x"]) - 1
    csv_path = tmp / "synthetic.csv"
    csv_path.write_text(
        "# map,begin,format=1,version=1,valid=1,finalize=1,samples=1,"
        "start_distance_mm=0,end_distance_mm=1600,"
        f"end_x_mm={rows['x'][end]:.6f},end_y_mm={rows['y'][end]:.6f},"
        f"end_theta_rad={math.radians(rows['theta_deg'][end]):.9f}\n"
        "t,pos_x,pos_y,angle,linear_speed,angular_speed,line_offset,slip\n"
        + "\n".join(
            f"{step * 10},{rows['x'][step]:.4f},{rows['y'][step]:.4f},"
            f"{rows['theta_deg'][step]:.5f},900.0,0.0,{rows['line_offset'][step]:.1f},0"
            for step in range(len(rows["x"]))
        )
        + "\n",
        encoding="utf-8",
    )
    run = build_run(
        csv_path, track, ArrayGeometry(), True, "sintetica",
        start_anchor_offset_mm=0.0,
    )
    check("pipeline.line_points", len(run.line) > 100, str(len(run.line)))
    check("pipeline.metrics", run.metrics["scale"] is not None)
    run_offset = build_run(
        csv_path, track, ArrayGeometry(), True, "sintetica",
        start_anchor_offset_mm=START_ANCHOR_OFFSET_MM,
    )
    tangent = track.start_tangent
    shift = (
        abs(run_offset.line[0][0] - run.line[0][0] + START_ANCHOR_OFFSET_MM * tangent[0])
        + abs(run_offset.line[0][1] - run.line[0][1] + START_ANCHOR_OFFSET_MM * tangent[1])
    )
    check("pipeline.start_anchor_offset", shift < 1e-6, f"shift={shift:.6f}")
    check(
        "pipeline.start_anchor_metrics",
        abs(run_offset.metrics["start_anchor_offset_mm"] - START_ANCHOR_OFFSET_MM) < 1e-9
        and abs(run_offset.metrics["scale"] - run.metrics["scale"]) < 1e-9
        and abs(run_offset.metrics["d_theta_deg"] - run.metrics["d_theta_deg"]) < 1e-9,
        str(run_offset.metrics.get("start_anchor_offset_mm")),
    )
    # D21: captura vieja (sin frame) -> auto 47; captura nueva
    # (frame=start_mark/start_x=-47) -> auto 0 sin doble correccion; override
    # explicito y --no-start-anchor-offset mandan; linea y pose comparten frame.
    run_auto_old = build_run(
        csv_path, track, ArrayGeometry(), True, "sintetica-auto"
    )
    check(
        "d21.auto_old_offset_47",
        abs(run_auto_old.metrics["start_anchor_offset_mm"] - START_ANCHOR_OFFSET_MM) < 1e-9
        and run_auto_old.metrics["start_anchor_offset_source"] == "legacy_default"
        and run_auto_old.metrics["start_frame"] == "legacy"
        and abs(run_auto_old.line[0][0] - run_offset.line[0][0]) < 1e-6,
        f"{run_auto_old.metrics.get('start_anchor_offset_mm')} "
        f"{run_auto_old.metrics.get('start_anchor_offset_source')}",
    )
    new_csv = tmp / "synthetic-d21.csv"
    new_text = csv_path.read_text(encoding="utf-8").replace(
        "start_distance_mm=0,end_distance_mm=1600,",
        "frame=start_mark,start_distance_mm=0,end_distance_mm=1600,"
        "start_x_mm=-47.00,start_y_mm=0.00,start_theta_deg=0.00,",
        1,
    )
    new_csv.write_text(new_text, encoding="utf-8")
    run_new_auto = build_run(
        new_csv, track, ArrayGeometry(), True, "sintetica-d21"
    )
    check(
        "d21.auto_new_offset_0",
        run_new_auto.metrics["start_anchor_offset_mm"] == 0.0
        and run_new_auto.metrics["start_anchor_offset_source"]
        == "metadata:frame=start_mark"
        and run_new_auto.metrics["start_frame"] == "start_mark"
        and abs(run_new_auto.line[0][0] - run.line[0][0]) < 1e-6
        and abs(run_new_auto.line[0][1] - run.line[0][1]) < 1e-6
        and abs(run_new_auto.pose[0][0] - run.pose[0][0]) < 1e-6
        and abs(run_new_auto.pose[0][1] - run.pose[0][1]) < 1e-6,
        f"{run_new_auto.metrics.get('start_anchor_offset_mm')} "
        f"{run_new_auto.metrics.get('start_anchor_offset_source')}",
    )
    run_new_override = build_run(
        new_csv,
        track,
        ArrayGeometry(),
        True,
        "sintetica-d21-override",
        start_anchor_offset_mm=START_ANCHOR_OFFSET_MM,
    )
    check(
        "d21.explicit_override",
        run_new_override.metrics["start_anchor_offset_mm"] == START_ANCHOR_OFFSET_MM
        and run_new_override.metrics["start_anchor_offset_source"]
        == "flag:start_anchor_offset_mm"
        and abs(run_new_override.line[0][0] - run_new_auto.line[0][0]) > 1.0
        and abs(run_new_override.pose[0][0] - run_new_auto.pose[0][0]) > 1.0,
        f"{run_new_override.metrics.get('start_anchor_offset_mm')}",
    )
    run_new_disabled = build_run(
        csv_path,
        track,
        ArrayGeometry(),
        True,
        "sintetica-disabled",
        start_anchor_disabled=True,
    )
    check(
        "d21.disabled_offset_0",
        run_new_disabled.metrics["start_anchor_offset_mm"] == 0.0
        and run_new_disabled.metrics["start_anchor_offset_source"]
        == "flag:no_start_anchor_offset",
        f"{run_new_disabled.metrics.get('start_anchor_offset_source')}",
    )
    check(
        "d21.overlay_legend_frame_offset",
        "offset 0.0 mm (start_mark)" in _metrics_legend(run_new_auto, True)
        and "offset 47.0 mm (legacy)" in _metrics_legend(run_auto_old, True),
        _metrics_legend(run_new_auto, True),
    )

    render_plot(track, [run], False, True, "sintetica", tmp / "pipeline-plot.svg")
    check("pipeline.plot", (tmp / "pipeline-plot.svg").stat().st_size > 1000)

    if failures:
        print(f"plot_odometry_track self-test: FAIL ({len(failures)}/{cases})")
        for failure in failures:
            print(f"  - {failure}")
        return 1
    print(f"plot_odometry_track self-test: PASS ({cases}/{cases})")
    return 0


# ── CLI ─────────────────────────────────────────────────────────────────────
def _parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Dibuja la trayectoria de capturas de odometria sobre la pista real."
    )
    parser.add_argument("captures", nargs="*", type=Path, help="capturas CSV/volcado")
    parser.add_argument("--svg", type=Path, default=DEFAULT_SVG, help="SVG de la pista")
    parser.add_argument("--out", type=Path, help="prefijo: <prefijo>-overlay.svg y -plot.svg")
    parser.add_argument("--overlay", type=Path, help="ruta del overlay (SVG real + trayectorias)")
    parser.add_argument("--plot", type=Path, help="ruta del plot (lienzo limpio)")
    parser.add_argument("--label", action="append", default=[], help="nombre de la vuelta")
    parser.add_argument("--title", help="titulo del dibujo")
    parser.add_argument("--pose", action="store_true", help="anade la pose del eje (discontinua)")
    parser.add_argument(
        "--line-frame",
        action="store_true",
        help="evalua error_end en marco de linea (F4.3d2/M-2)",
    )
    parser.add_argument(
        "--derived",
        action="store_true",
        help="marca las fronteras DERIVED (flags 0x0001) del mapa del CSV",
    )
    anchor_group = parser.add_mutually_exclusive_group()
    anchor_group.add_argument(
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
    anchor_group.add_argument(
        "--no-start-anchor-offset",
        action="store_true",
        help="desactiva el offset de anclaje START (equivalente a offset 0)",
    )
    parser.add_argument("--self-test", action="store_true", help="self-test con fixtures")
    return parser.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = _parse_args(argv)
    if args.self_test:
        with tempfile.TemporaryDirectory(prefix="f43e-plot-") as folder:
            return _selftest(Path(folder))

    if not args.captures:
        print("faltan capturas (o --self-test)", file=sys.stderr)
        return 2
    if args.out is None and args.overlay is None and args.plot is None:
        print("falta --out, --overlay o --plot", file=sys.stderr)
        return 2
    if args.label and len(args.label) != len(args.captures):
        print(
            f"--label se repite una vez por captura ({len(args.label)} != {len(args.captures)})",
            file=sys.stderr,
        )
        return 2

    anchor_offset = args.start_anchor_offset_mm
    anchor_disabled = args.no_start_anchor_offset

    try:
        track = load_track(args.svg)
        geometry = ArrayGeometry()
        runs = [
            build_run(
                capture,
                track,
                geometry,
                args.line_frame,
                args.label[index] if args.label else None,
                index,
                args.derived,
                anchor_offset,
                start_anchor_disabled=anchor_disabled,
            )
            for index, capture in enumerate(args.captures)
        ]
    except (CompareError, InstrumentError, OSError) as error:
        print(f"f43e plot: FAIL ({error})", file=sys.stderr)
        return 2

    order = {"900": 0, "1200": 1, "1500": 2}
    runs.sort(key=lambda run: order.get(next((s for s in order if s in run.label), ""), 9))

    title = args.title or "Trayectoria reconstruida (D14) sobre la pista real"
    overlay_path = args.overlay
    plot_path = args.plot
    if args.out is not None:
        overlay_path = overlay_path or args.out.with_name(args.out.name + "-overlay.svg")
        plot_path = plot_path or args.out.with_name(args.out.name + "-plot.svg")

    if overlay_path is not None:
        fragment = overlay_fragment(track, runs, args.pose, args.line_frame, title)
        extra_points = [
            point
            for run in runs
            for point in run.line + run.pose + [item.point for item in run.derived]
        ]
        try:
            render_overlay(args.svg, fragment, overlay_path, extra_points)
        except (OSError, ValueError) as error:
            print(f"f43e plot: FAIL overlay ({error})", file=sys.stderr)
            return 2
    if plot_path is not None:
        render_plot(track, runs, args.pose, args.line_frame, title, plot_path)

    for run in runs:
        d33 = "PASS" if run.metrics["d33_pass"] else "FAIL"
        print(
            f"# f43e,plot,label={run.label},capture={run.capture},"
            f"d_theta_deg={run.metrics['d_theta_deg']:.2f},"
            f"error_end_mm={run.metrics['error_end_mm']:.1f},"
            f"scale={run.metrics['scale']:.4f},d33={d33},"
            f"derived={len(run.derived)}"
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())

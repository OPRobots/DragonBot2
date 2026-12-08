#!/usr/bin/env python3
"""Compara la pista real en SVG con el mapa de una vuelta del robot (F2/D25).

El SVG `robotracer-track.svg` esta en milimetros (`viewBox="0 0 3002 1502"`,
1 unidad = 1 mm). La capa `pista` (`g4902`) aplica un flip de Y; la herramienta
compone todas las transformadas, proyecta las marcas sobre la linea central y
compara la distancia de arco de cada marca con las fronteras de sector del mapa
del robot.

Uso:
    python3 tools/compare_track_svg.py --self-test
    python3 tools/compare_track_svg.py --guide
    python3 tools/compare_track_svg.py evidence/<captura>.csv
    python3 tools/compare_track_svg.py evidence/<captura>.csv --assert \
        --overlay evidence/<captura>-overlay.svg --json evidence/<captura>-svg.json
    python3 tools/compare_track_svg.py evidence/<captura>.csv --fallback \
        --overlay evidence/<captura>-overlay.svg --json evidence/<captura>-svg.json
    python3 tools/compare_track_svg.py evidence/<captura>.csv --assert-shape \
        --json evidence/<captura>-svg.json

Salida distinta de 0 si falla el self-test o, con `--assert`, si el numero de
marcas emparejadas no coincide con el esperado (26 por D25) o hay
`missing`/`extra`. `--fallback` usa el criterio D25 aceptado (>=80 % de marcas,
0 huerfanas a >200 mm y <=36 sectores) mientras el comparador logico queda para
F3/PCB. `--assert-shape` aplica el go/no-go F2.0 (error_end <= 500 mm y
scale <= 1.04). La comparacion es un instrumento de diagnostico: no cambia
firmware ni cierra D25 por si sola.
"""

from __future__ import annotations

import argparse
import copy
import json
import math
import re
import sys
import tempfile
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterable, Optional, Sequence

# ── Contrato D25 (ROADMAP), no se deriva de la captura ─────────────────────
EXPECTED_LEFT_MARKS = 26
# Radio de busqueda del emparejamiento; no es un criterio de aceptacion. 150 mm
# es ~1,4 % de la vuelta y queda por encima del error de odometria observado.
DEFAULT_TOLERANCE_MM = 150.0
# D25 (revisada 2026-11-25): fallback aceptable mientras el comparador logico
# queda para F3/PCB. Umbrales del contrato, no de la captura.
FALLBACK_MIN_MATCHED_RATIO = 0.8
FALLBACK_MAX_ORPHAN_MM = 200.0
FALLBACK_MAX_SECTORS = 36
# F2.0 (D33): go/no-go de forma del mapa. Umbrales del ROADMAP, no se derivan
# de la captura. Si falla, parar y abrir spike de odometria/EKF antes de F2.1.
F2_MAX_END_ERROR_MM = 500.0
F2_MAX_SCALE = 1.04
# Separacion nominal marca-linea central en el SVG (medida en la pista real).
MARK_OFFSET_MM = 60.0
MARK_OFFSET_TOL_MM = 10.0
TRACK_ID = "Sketch_w0001"
START_ID = "Sketch_w0024"
END_ID = "Sketch_w0023"
# D25: 26 marcas izquierdas de la pista de aceptacion.
LEFT_MARK_IDS = tuple(
    [f"Sketch_w{i:04d}" for i in range(2, 23)]
    + [f"Sketch_w{i:04d}" for i in range(25, 30)]
)
DEFAULT_SVG = (
    Path(__file__).resolve().parents[1]
    / ".work"
    / "features"
    / "track_overlays"
    / "tracks"
    / "robotracer-track-opr.svg"
)

GUIDE = """\
GUIA DE COMPARACION — pista SVG vs mapa del robot (D25)

1. Que contiene el SVG
   - `robotracer-track.svg` es la pista real en mm (`viewBox="0 0 3002 1502"`,
     1 unidad = 1 mm). Las transformadas de los grupos se componen; la capa
     `g4902` invierte Y, por eso la herramienta pasa a un marco Y-arriba para
     decidir el lado izquierdo/derecho.
   - `Sketch_w0001` es la linea central; `Sketch_w0024` es START y
     `Sketch_w0023` es END. Las 26 marcas izquierdas son `w0002..w0022` y
     `w0025..w0029`. Las marcas estan a ~60 mm de la linea central; el
     instrumento verifica 60 +/-10 mm.
   - La vuelta util es START -> END en el sentido de avance del SVG (no se
     asume que START/END esten a 1 m: en este SVG estan a 500 mm).

2. Alineacion
   - La comparacion principal es por longitud de arco, no por un ajuste 2D
     global: el mapa del robot tiene su origen en START y la odometria deriva.
   - La distancia de cada frontera de sector se toma de la polilinea de muestras
     (`sample`) y se escala por `vuelta_svg / longitud_polilinea` para corregir
     el error de escala global.
   - El overlay ancla START y el rumbo de la tangente en START; la escala es la
     de la vuelta. El residuo en END se reporta como `error_end` y no se usa
     para deformar el mapa (un ajuste de dos puntos amplificaria ese error).
   - La direccion de avance se deduce del lado de las marcas: las 26 izquierdas
     deben quedar a la izquierda y START/END a la derecha. Si el SVG se dibuja
     al reves, la herramienta invierte la polilinea.

3. Emparejamiento
   - Emparejamiento monotono uno-a-uno por arco con `--tolerance-mm` (150 mm por
     defecto). La tolerancia es un radio de busqueda, no un umbral de
     aceptacion.
   - `matched`: marca y frontera dentro de tolerancia.
   - `missing`: marca del SVG sin frontera. Si cae en la ventana de 120 mm de un
     cruce (D8), el firmware la silencia; si no, es una marca no detectada.
   - `extra`: frontera del robot sin marca. Sospechar marca doble/falsa, rearme
     o deteccion dentro del cruce.
   - START y END no cuentan como fronteras de sector.

4. Interpretacion
   - Cruza `missing`/`extra` con `mark-raw` (runbook §0) y con la
     `Tabla por sector (D25)` del analizador.
   - `--fallback` aplica el criterio aceptado el 2026-11-25 (>=80 % de marcas
     emparejadas, 0 huerfanas a >200 mm y <=36 sectores); el comparador logico
     `S`/`R`/`L` queda para F3/PCB. `--assert` sigue exigiendo 26/26.
   - `--assert-shape` aplica el go/no-go F2.0 (D33): `error_end <= 500 mm` y
     `scale <= 1.04`. Es independiente de D25; si falla, se abre un spike de
     odometria/EKF antes de F2.1.
   - Si una marca `missing` y una frontera `extra` estan a ~una separacion de
     marca, puede ser un desplazamiento de la deteccion, no una marca perdida.
   - El SVG es nominal: las marcas pueden haberse movido (prueba temporal de
     ~20 mm). No cambies D12/D16 ni el numero esperado sin decision explicita.

5. Comandos
   python3 tools/compare_track_svg.py --self-test
   python3 tools/compare_track_svg.py evidence/<captura>.csv
   python3 tools/compare_track_svg.py evidence/<captura>.csv --assert \\
       --overlay evidence/<captura>-overlay.svg --json evidence/<captura>-svg.json
   python3 tools/compare_track_svg.py evidence/<captura>.csv --fallback \\
       --overlay evidence/<captura>-overlay.svg --json evidence/<captura>-svg.json
   python3 tools/compare_track_svg.py evidence/<captura>.csv --assert-shape \\
       --json evidence/<captura>-svg.json
"""

# ── Errores y utilidades ────────────────────────────────────────────────────
class CompareError(ValueError):
    """Error de formato o de geometria del SVG/mapa."""


def wrap_pi(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def distance(a: tuple[float, float], b: tuple[float, float]) -> float:
    return math.hypot(b[0] - a[0], b[1] - a[1])


# ── Transformadas SVG ───────────────────────────────────────────────────────
@dataclass(frozen=True)
class Affine:
    """Matriz SVG [a c e; b d f; 0 0 1]."""

    a: float = 1.0
    b: float = 0.0
    c: float = 0.0
    d: float = 1.0
    e: float = 0.0
    f: float = 0.0

    def apply(self, point: tuple[float, float]) -> tuple[float, float]:
        x, y = point
        return (self.a * x + self.c * y + self.e, self.b * x + self.d * y + self.f)

    def __mul__(self, other: "Affine") -> "Affine":
        """self * other: aplica `other` y despues `self` (orden SVG)."""
        return Affine(
            self.a * other.a + self.c * other.b,
            self.b * other.a + self.d * other.b,
            self.a * other.c + self.c * other.d,
            self.b * other.c + self.d * other.d,
            self.a * other.e + self.c * other.f + self.e,
            self.b * other.e + self.d * other.f + self.f,
        )


_TRANSFORM_RE = re.compile(r"([a-zA-Z]+)\s*\(([^)]*)\)")
_NUMBER_RE = re.compile(r"[-+]?(?:\d+\.\d*|\.\d+|\d+)(?:[eE][-+]?\d+)?")


def parse_transform(value: Optional[str]) -> Affine:
    if not value:
        return Affine()
    matrix = Affine()
    for name, payload in _TRANSFORM_RE.findall(value):
        numbers = [float(item) for item in _NUMBER_RE.findall(payload)]
        name = name.strip().lower()
        if name == "matrix":
            if len(numbers) != 6:
                raise CompareError(f"matrix invalida: {payload!r}")
            item = Affine(*numbers)
        elif name == "translate":
            if len(numbers) not in (1, 2):
                raise CompareError(f"translate invalido: {payload!r}")
            tx = numbers[0]
            ty = numbers[1] if len(numbers) == 2 else 0.0
            item = Affine(1, 0, 0, 1, tx, ty)
        elif name == "scale":
            if len(numbers) not in (1, 2):
                raise CompareError(f"scale invalido: {payload!r}")
            sx = numbers[0]
            sy = numbers[1] if len(numbers) == 2 else sx
            item = Affine(sx, 0, 0, sy, 0, 0)
        elif name == "rotate":
            if len(numbers) not in (1, 3):
                raise CompareError(f"rotate invalido: {payload!r}")
            angle = math.radians(numbers[0])
            cos_a = math.cos(angle)
            sin_a = math.sin(angle)
            rotation = Affine(cos_a, sin_a, -sin_a, cos_a, 0, 0)
            if len(numbers) == 3:
                cx, cy = numbers[1], numbers[2]
                item = Affine(1, 0, 0, 1, cx, cy) * rotation * Affine(1, 0, 0, 1, -cx, -cy)
            else:
                item = rotation
        elif name == "skewx":
            item = Affine(1, 0, math.tan(math.radians(numbers[0])), 1, 0, 0)
        elif name == "skewy":
            item = Affine(1, math.tan(math.radians(numbers[0])), 0, 1, 0, 0)
        else:
            raise CompareError(f"transformada SVG no soportada: {name}")
        matrix = matrix * item
    return matrix


# ── Parser de `d` (M/L/H/V/C/S/Q/T/A/Z) ─────────────────────────────────────
_PATH_TOKEN_RE = re.compile(
    r"[MmLlHhVvCcSsQqTtAaZz]|[-+]?(?:\d+\.\d*|\.\d+|\d+)(?:[eE][-+]?\d+)?"
)


def _sample_cubic(
    p0: tuple[float, float],
    p1: tuple[float, float],
    p2: tuple[float, float],
    p3: tuple[float, float],
    steps: int = 20,
) -> list[tuple[float, float]]:
    points: list[tuple[float, float]] = []
    for index in range(1, steps + 1):
        t = index / steps
        mt = 1.0 - t
        x = mt**3 * p0[0] + 3 * mt * mt * t * p1[0] + 3 * mt * t * t * p2[0] + t**3 * p3[0]
        y = mt**3 * p0[1] + 3 * mt * mt * t * p1[1] + 3 * mt * t * t * p2[1] + t**3 * p3[1]
        points.append((x, y))
    return points


def _sample_quadratic(
    p0: tuple[float, float],
    p1: tuple[float, float],
    p2: tuple[float, float],
    steps: int = 20,
) -> list[tuple[float, float]]:
    points: list[tuple[float, float]] = []
    for index in range(1, steps + 1):
        t = index / steps
        mt = 1.0 - t
        points.append(
            (
                mt * mt * p0[0] + 2 * mt * t * p1[0] + t * t * p2[0],
                mt * mt * p0[1] + 2 * mt * t * p1[1] + t * t * p2[1],
            )
        )
    return points


def _sample_arc(
    start: tuple[float, float],
    rx: float,
    ry: float,
    phi_deg: float,
    large_arc: int,
    sweep: int,
    end: tuple[float, float],
    step_mm: float = 1.0,
) -> list[tuple[float, float]]:
    """Convierte un arco SVG a puntos (implementacion del apendice F.6.5)."""
    x1, y1 = start
    x2, y2 = end
    if rx == 0.0 or ry == 0.0:
        return [end]
    if distance(start, end) < 1e-12:
        return []
    rx = abs(rx)
    ry = abs(ry)
    phi = math.radians(phi_deg)
    cos_phi = math.cos(phi)
    sin_phi = math.sin(phi)
    dx = (x1 - x2) / 2.0
    dy = (y1 - y2) / 2.0
    x1p = cos_phi * dx + sin_phi * dy
    y1p = -sin_phi * dx + cos_phi * dy
    lam = (x1p * x1p) / (rx * rx) + (y1p * y1p) / (ry * ry)
    if lam > 1.0:
        scale = math.sqrt(lam)
        rx *= scale
        ry *= scale
    numerator = rx * rx * ry * ry - rx * rx * y1p * y1p - ry * ry * x1p * x1p
    denominator = rx * rx * y1p * y1p + ry * ry * x1p * x1p
    coefficient = math.sqrt(max(0.0, numerator / denominator)) if denominator else 0.0
    if int(large_arc) == int(sweep):
        coefficient = -coefficient
    cxp = coefficient * rx * y1p / ry
    cyp = -coefficient * ry * x1p / rx
    cx = cos_phi * cxp - sin_phi * cyp + (x1 + x2) / 2.0
    cy = sin_phi * cxp + cos_phi * cyp + (y1 + y2) / 2.0

    def angle(ux: float, uy: float, vx: float, vy: float) -> float:
        norm = math.hypot(ux, uy) * math.hypot(vx, vy)
        if norm == 0.0:
            return 0.0
        cosine = max(-1.0, min(1.0, (ux * vx + uy * vy) / norm))
        result = math.acos(cosine)
        return -result if ux * vy - uy * vx < 0.0 else result

    ux = (x1p - cxp) / rx
    uy = (y1p - cyp) / ry
    vx = (-x1p - cxp) / rx
    vy = (-y1p - cyp) / ry
    theta1 = angle(1.0, 0.0, ux, uy)
    delta = angle(ux, uy, vx, vy)
    if int(sweep) == 0 and delta > 0.0:
        delta -= 2.0 * math.pi
    if int(sweep) == 1 and delta < 0.0:
        delta += 2.0 * math.pi
    steps = max(2, min(4000, int(abs(delta) * max(rx, ry) / max(step_mm, 1e-6)) + 1))
    points: list[tuple[float, float]] = []
    for index in range(1, steps + 1):
        theta = theta1 + delta * index / steps
        points.append(
            (
                cx + cos_phi * rx * math.cos(theta) - sin_phi * ry * math.sin(theta),
                cy + sin_phi * rx * math.cos(theta) + cos_phi * ry * math.sin(theta),
            )
        )
    return points


def path_points(path_data: str, step_mm: float = 1.0) -> list[tuple[float, float]]:
    """Aplana un `d` SVG a una polilinea local."""
    tokens = _PATH_TOKEN_RE.findall(path_data)
    if not tokens:
        raise CompareError("path vacio")
    points: list[tuple[float, float]] = []
    index = 0
    command: Optional[str] = None
    x = y = 0.0
    start_x = start_y = 0.0
    last_command: Optional[str] = None
    last_cubic_control: Optional[tuple[float, float]] = None
    last_quadratic_control: Optional[tuple[float, float]] = None

    def number() -> float:
        nonlocal index
        if index >= len(tokens):
            raise CompareError(f"faltan numeros en path: {path_data!r}")
        value = float(tokens[index])
        index += 1
        return value

    def flush(point: tuple[float, float]) -> None:
        if not points or distance(points[-1], point) > 1e-9:
            points.append(point)

    while index < len(tokens):
        token = tokens[index]
        if token.isalpha():
            command = token
            index += 1
            if command in ("Z", "z"):
                flush((start_x, start_y))
                x, y = start_x, start_y
                last_command = "Z"
                last_cubic_control = None
                last_quadratic_control = None
                command = None
                continue
        if command is None:
            raise CompareError(f"path sin comando: {path_data!r}")
        relative = command.islower()
        upper = command.upper()

        if upper == "M":
            nx = number()
            ny = number()
            if relative:
                nx += x
                ny += y
            x, y = nx, ny
            start_x, start_y = x, y
            flush((x, y))
            command = "l" if relative else "L"
            last_command = "M"
            last_cubic_control = None
            last_quadratic_control = None
        elif upper == "L":
            nx = number()
            ny = number()
            if relative:
                nx += x
                ny += y
            x, y = nx, ny
            flush((x, y))
            last_command = "L"
            last_cubic_control = None
            last_quadratic_control = None
        elif upper == "H":
            nx = number()
            if relative:
                nx += x
            x = nx
            flush((x, y))
            last_command = "H"
            last_cubic_control = None
            last_quadratic_control = None
        elif upper == "V":
            ny = number()
            if relative:
                ny += y
            y = ny
            flush((x, y))
            last_command = "V"
            last_cubic_control = None
            last_quadratic_control = None
        elif upper == "C":
            x1 = number()
            y1 = number()
            x2 = number()
            y2 = number()
            nx = number()
            ny = number()
            if relative:
                x1 += x
                y1 += y
                x2 += x
                y2 += y
                nx += x
                ny += y
            for point in _sample_cubic((x, y), (x1, y1), (x2, y2), (nx, ny)):
                flush(point)
            x, y = nx, ny
            last_command = "C"
            last_cubic_control = (x2, y2)
            last_quadratic_control = None
        elif upper == "S":
            x2 = number()
            y2 = number()
            nx = number()
            ny = number()
            if relative:
                x2 += x
                y2 += y
                nx += x
                ny += y
            if last_command == "C" and last_cubic_control is not None:
                x1 = 2.0 * x - last_cubic_control[0]
                y1 = 2.0 * y - last_cubic_control[1]
            else:
                x1, y1 = x, y
            for point in _sample_cubic((x, y), (x1, y1), (x2, y2), (nx, ny)):
                flush(point)
            x, y = nx, ny
            last_command = "C"
            last_cubic_control = (x2, y2)
            last_quadratic_control = None
        elif upper == "Q":
            x1 = number()
            y1 = number()
            nx = number()
            ny = number()
            if relative:
                x1 += x
                y1 += y
                nx += x
                ny += y
            for point in _sample_quadratic((x, y), (x1, y1), (nx, ny)):
                flush(point)
            x, y = nx, ny
            last_command = "Q"
            last_quadratic_control = (x1, y1)
            last_cubic_control = None
        elif upper == "T":
            nx = number()
            ny = number()
            if relative:
                nx += x
                ny += y
            if last_command == "Q" and last_quadratic_control is not None:
                x1 = 2.0 * x - last_quadratic_control[0]
                y1 = 2.0 * y - last_quadratic_control[1]
            else:
                x1, y1 = x, y
            for point in _sample_quadratic((x, y), (x1, y1), (nx, ny)):
                flush(point)
            x, y = nx, ny
            last_command = "Q"
            last_quadratic_control = (x1, y1)
            last_cubic_control = None
        elif upper == "A":
            rx = number()
            ry = number()
            phi = number()
            large = int(round(number()))
            sweep = int(round(number()))
            nx = number()
            ny = number()
            if relative:
                nx += x
                ny += y
            for point in _sample_arc((x, y), rx, ry, phi, large, sweep, (nx, ny), step_mm):
                flush(point)
            x, y = nx, ny
            last_command = "A"
            last_cubic_control = None
            last_quadratic_control = None
        else:
            raise CompareError(f"comando SVG no soportado: {command}")
    return points


# ── Proyeccion sobre la polilinea de la pista ───────────────────────────────
@dataclass(frozen=True)
class Projection:
    distance_mm: float
    arclength_mm: float
    point: tuple[float, float]
    tangent: tuple[float, float]
    segment: int


@dataclass
class Mark:
    id: str
    midpoint: tuple[float, float]
    segment: tuple[tuple[float, float], tuple[float, float]]
    s_mm: float
    offset_mm: float
    distance_mm: float
    side: float
    in_lap: bool
    status: str = "missing"
    match_index: Optional[int] = None
    delta_mm: Optional[float] = None


@dataclass
class Track:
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
    marks: list[Mark]
    left_marks: list[Mark]
    right_marks: list[Mark]
    out_of_lap: list[Mark]
    expected_marks: int
    warnings: list[str] = field(default_factory=list)


def _make_cumulative(points: Sequence[tuple[float, float]]) -> list[float]:
    cumulative = [0.0]
    for index in range(len(points)):
        cumulative.append(
            cumulative[-1] + distance(points[index], points[(index + 1) % len(points)])
        )
    return cumulative


def project_point(
    points: Sequence[tuple[float, float]],
    cumulative: Sequence[float],
    point: tuple[float, float],
) -> Projection:
    count = len(points)
    best: Optional[Projection] = None
    for index in range(count):
        a = points[index]
        b = points[(index + 1) % count]
        vx = b[0] - a[0]
        vy = b[1] - a[1]
        length_sq = vx * vx + vy * vy
        if length_sq == 0.0:
            continue
        t = ((point[0] - a[0]) * vx + (point[1] - a[1]) * vy) / length_sq
        t = max(0.0, min(1.0, t))
        q = (a[0] + t * vx, a[1] + t * vy)
        dist = distance(point, q)
        if best is None or dist < best.distance_mm:
            length = math.sqrt(length_sq)
            tangent = (vx / length, vy / length)
            best = Projection(
                distance_mm=dist,
                arclength_mm=cumulative[index] + t * length,
                point=q,
                tangent=tangent,
                segment=index,
            )
    if best is None:
        raise CompareError("no se pudo proyectar el punto: pista degenerada")
    return best


def _project_marks(
    points: Sequence[tuple[float, float]],
    cumulative: Sequence[float],
    mark_paths: dict[str, list[tuple[float, float]]],
) -> list[Mark]:
    marks: list[Mark] = []
    for mark_id, path in mark_paths.items():
        if len(path) < 2:
            raise CompareError(f"marca {mark_id} sin dos puntos")
        start = path[0]
        end = path[-1]
        midpoint = ((start[0] + end[0]) / 2.0, (start[1] + end[1]) / 2.0)
        projection = project_point(points, cumulative, midpoint)
        side = -(projection.tangent[0] * (midpoint[1] - projection.point[1])
                 - projection.tangent[1] * (midpoint[0] - projection.point[0]))
        marks.append(
            Mark(
                id=mark_id,
                midpoint=midpoint,
                segment=(start, end),
                s_mm=projection.arclength_mm,
                offset_mm=0.0,
                distance_mm=projection.distance_mm,
                side=side,
                in_lap=False,
            )
        )
    return marks


def _reverse_points(points: list[tuple[float, float]]) -> list[tuple[float, float]]:
    # La polilinea es un anillo sin punto duplicado: invertir el orden conserva
    # el cierre last->first.
    return list(reversed(points))


def load_track(
    svg_path: Path,
    expected_marks: int = EXPECTED_LEFT_MARKS,
    left_mark_ids: Optional[Sequence[str]] = None,
) -> Track:
    if not svg_path.exists():
        raise CompareError(f"no existe el SVG: {svg_path}")
    if left_mark_ids is None:
        left_mark_ids = LEFT_MARK_IDS
    left_mark_ids = tuple(left_mark_ids)
    tree = ET.parse(svg_path)
    root = tree.getroot()

    elements: dict[str, tuple[ET.Element, Affine]] = {}
    stack: list[tuple[ET.Element, Affine]] = [(root, Affine())]
    while stack:
        element, parent_transform = stack.pop()
        own = parse_transform(element.get("transform"))
        current = parent_transform * own
        element_id = element.get("id")
        if element_id:
            elements[element_id] = (element, current)
        for child in reversed(list(element)):
            stack.append((child, current))

    warnings: list[str] = []
    if TRACK_ID not in elements:
        raise CompareError(f"falta la pista {TRACK_ID}")
    track_element, track_transform = elements[TRACK_ID]
    local_track = path_points(track_element.get("d", ""))
    if len(local_track) < 4:
        raise CompareError("la pista tiene menos de 4 puntos")
    points = [track_transform.apply(point) for point in local_track]
    # Quitar el punto de cierre duplicado si el path ya vuelve al inicio.
    if distance(points[0], points[-1]) <= 0.5:
        points = points[:-1]
    else:
        warnings.append(
            f"la pista no cierra: hueco={distance(points[0], points[-1]):.2f} mm"
        )
    if len(points) < 4:
        raise CompareError("la pista tiene menos de 4 puntos tras el cierre")

    mark_paths: dict[str, list[tuple[float, float]]] = {}
    for mark_id in (*left_mark_ids, START_ID, END_ID):
        if mark_id not in elements:
            raise CompareError(f"falta la marca {mark_id}")
        element, transform = elements[mark_id]
        local_mark = path_points(element.get("d", ""))
        if len(local_mark) < 2:
            raise CompareError(f"la marca {mark_id} no es una linea")
        mark_paths[mark_id] = [transform.apply(point) for point in local_mark]

    cumulative = _make_cumulative(points)
    marks = _project_marks(points, cumulative, mark_paths)
    left_count = sum(1 for mark in marks if mark.side > 0.0)
    right_count = sum(1 for mark in marks if mark.side < 0.0)
    if left_count < right_count:
        points = _reverse_points(points)
        cumulative = _make_cumulative(points)
        marks = _project_marks(points, cumulative, mark_paths)
        warnings.append("pista invertida: se recorre en el sentido que deja las marcas a la izquierda")

    by_id = {mark.id: mark for mark in marks}
    # Las marcas izquierdas deben quedar a la izquierda (side > 0) y START/END a
    # la derecha (side < 0). Un fallo aqui invalida la orientacion.
    for mark_id in left_mark_ids:
        if by_id[mark_id].side <= 0.0:
            raise CompareError(f"{mark_id} no queda a la izquierda de la pista")
    for mark_id in (START_ID, END_ID):
        if by_id[mark_id].side >= 0.0:
            raise CompareError(f"{mark_id} no queda a la derecha de la pista")

    perimeter = cumulative[-1]
    start = by_id[START_ID]
    end = by_id[END_ID]
    start_s = start.s_mm
    end_s = end.s_mm
    lap = (end_s - start_s) % perimeter
    if lap < 1000.0:
        raise CompareError(
            f"vuelta START->END demasiado corta: {lap:.1f} mm (revisa START/END)"
        )

    for mark in marks:
        mark.offset_mm = (mark.s_mm - start_s) % perimeter
        mark.in_lap = mark.offset_mm < lap
    left_marks = sorted(
        [mark for mark in marks if mark.id in left_mark_ids and mark.in_lap],
        key=lambda item: item.offset_mm,
    )
    out_of_lap = [
        mark for mark in marks if mark.id in left_mark_ids and not mark.in_lap
    ]
    right_marks = [by_id[START_ID], by_id[END_ID]]

    if len(left_marks) != expected_marks:
        warnings.append(
            f"marcas izquierdas en la vuelta: {len(left_marks)} (esperadas {expected_marks})"
        )
    for mark in left_marks:
        if abs(mark.distance_mm - MARK_OFFSET_MM) > MARK_OFFSET_TOL_MM:
            warnings.append(
                f"{mark.id}: separacion a la linea central {mark.distance_mm:.1f} mm "
                f"(nominal {MARK_OFFSET_MM:.0f} +/- {MARK_OFFSET_TOL_MM:.0f})"
            )

    start_projection = project_point(points, cumulative, start.midpoint)
    end_projection = project_point(points, cumulative, end.midpoint)
    return Track(
        points=points,
        cumulative=cumulative,
        perimeter_mm=perimeter,
        start_s_mm=start_s,
        end_s_mm=end_s,
        lap_mm=lap,
        start_point=start_projection.point,
        start_tangent=start_projection.tangent,
        end_point=end_projection.point,
        end_tangent=end_projection.tangent,
        marks=marks,
        left_marks=left_marks,
        right_marks=right_marks,
        out_of_lap=out_of_lap,
        expected_marks=expected_marks,
        warnings=warnings,
    )


# ── Mapa del robot ──────────────────────────────────────────────────────────
@dataclass
class Boundary:
    index: int
    offset_mm: float
    raw_mm: float
    sample_index: int
    sector_index: int
    sector_type: str
    sector_length_mm: int
    status: str = "extra"
    match_mark: Optional[str] = None
    delta_mm: Optional[float] = None


@dataclass
class RobotMap:
    path: Path
    samples: list[tuple[float, float]]
    cumulative: list[float]
    total_mm: float
    sector_count: int
    boundaries: list[Boundary]
    scale: float = 1.0
    end_pose: tuple[float, float] = (0.0, 0.0)
    warnings: list[str] = field(default_factory=list)


def _parse_map_csv(path: Path) -> RobotMap:
    if not path.exists():
        raise CompareError(f"no existe el mapa: {path}")
    try:
        from analyze_robotracer_map import parse_dump
    except ImportError:
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        from analyze_robotracer_map import parse_dump

    dump = parse_dump(path)
    if len(dump.samples) < 2:
        raise CompareError(f"el mapa no tiene muestras: {path}")
    samples = sorted(dump.samples, key=lambda item: item.index)
    points = [(sample.x_mm, sample.y_mm) for sample in samples]
    cumulative = [0.0]
    for first, second in zip(points, points[1:]):
        cumulative.append(cumulative[-1] + distance(first, second))
    total = cumulative[-1]
    if total <= 1.0:
        raise CompareError(f"el mapa no tiene recorrido: {total:.2f} mm")

    boundaries: list[Boundary] = []
    seen: set[int] = set()
    for sector in sorted(dump.sectors, key=lambda item: item.index):
        sample_index = max(0, min(sector.end, len(points) - 1))
        if sample_index in seen:
            continue
        seen.add(sample_index)
        raw = cumulative[sample_index]
        boundaries.append(
            Boundary(
                index=len(boundaries),
                offset_mm=raw,
                raw_mm=raw,
                sample_index=sample_index,
                sector_index=sector.index,
                sector_type=sector.type,
                sector_length_mm=sector.length_mm,
            )
        )
    if not boundaries:
        raise CompareError(f"el mapa no tiene sectores: {path}")

    end_pose = points[-1]
    map_begin = dump.map_begin
    try:
        end_pose = (
            float(map_begin.get("end_x_mm", end_pose[0])),
            float(map_begin.get("end_y_mm", end_pose[1])),
        )
    except ValueError:
        pass

    return RobotMap(
        path=path,
        samples=points,
        cumulative=cumulative,
        total_mm=total,
        sector_count=len(dump.sectors),
        boundaries=boundaries,
        end_pose=end_pose,
    )


def prepare_boundaries(robot_map: RobotMap, lap_mm: float) -> list[Boundary]:
    """Escala y descarta START/END; devuelve solo fronteras interiores."""
    robot_map.scale = lap_mm / robot_map.total_mm
    interior: list[Boundary] = []
    for boundary in robot_map.boundaries:
        scaled = boundary.raw_mm * robot_map.scale
        if boundary.raw_mm <= 1.0 or boundary.raw_mm >= robot_map.total_mm - 1.0:
            continue
        interior.append(
            Boundary(
                index=len(interior),
                offset_mm=scaled,
                raw_mm=boundary.raw_mm,
                sample_index=boundary.sample_index,
                sector_index=boundary.sector_index,
                sector_type=boundary.sector_type,
                sector_length_mm=boundary.sector_length_mm,
            )
        )
    interior.sort(key=lambda item: item.offset_mm)
    for index, boundary in enumerate(interior):
        boundary.index = index
    return interior


# ── Emparejamiento monotono ─────────────────────────────────────────────────
def match_sequences(
    marks: Sequence[Mark],
    boundaries: Sequence[Boundary],
    tolerance_mm: float,
) -> list[tuple[int, int]]:
    """Empareja marcas y fronteras en orden, permitiendo saltos (DP)."""
    mark_count = len(marks)
    boundary_count = len(boundaries)
    if mark_count == 0 or boundary_count == 0:
        return []
    infinity = float("inf")
    cost = [[infinity] * (boundary_count + 1) for _ in range(mark_count + 1)]
    for i in range(mark_count + 1):
        cost[i][0] = i * tolerance_mm
    for j in range(boundary_count + 1):
        cost[0][j] = j * tolerance_mm
    for i in range(1, mark_count + 1):
        for j in range(1, boundary_count + 1):
            best = min(
                cost[i - 1][j] + tolerance_mm,
                cost[i][j - 1] + tolerance_mm,
            )
            delta = abs(marks[i - 1].offset_mm - boundaries[j - 1].offset_mm)
            if delta <= tolerance_mm:
                best = min(best, cost[i - 1][j - 1] + delta)
            cost[i][j] = best

    pairs: list[tuple[int, int]] = []
    i, j = mark_count, boundary_count
    while i > 0 or j > 0:
        if i > 0 and j > 0:
            delta = abs(marks[i - 1].offset_mm - boundaries[j - 1].offset_mm)
            if delta <= tolerance_mm and cost[i][j] == cost[i - 1][j - 1] + delta:
                pairs.append((i - 1, j - 1))
                i -= 1
                j -= 1
                continue
        if i > 0 and cost[i][j] == cost[i - 1][j] + tolerance_mm:
            i -= 1
            continue
        if j > 0 and cost[i][j] == cost[i][j - 1] + tolerance_mm:
            j -= 1
            continue
        raise CompareError("fallo al reconstruir el emparejamiento")
    pairs.reverse()
    return pairs


def compare(
    track: Track,
    robot_map: RobotMap,
    tolerance_mm: float = DEFAULT_TOLERANCE_MM,
) -> tuple[list[Mark], list[Boundary], list[tuple[Mark, Boundary, float]]]:
    boundaries = prepare_boundaries(robot_map, track.lap_mm)
    marks = [copy.copy(mark) for mark in track.left_marks]
    for mark in marks:
        mark.status = "missing"
        mark.match_index = None
        mark.delta_mm = None
    for boundary in boundaries:
        boundary.status = "extra"
        boundary.match_mark = None
        boundary.delta_mm = None
    pairs = match_sequences(marks, boundaries, tolerance_mm)
    matched_marks: list[Mark] = []
    matched_boundaries: set[int] = set()
    matches: list[tuple[Mark, Boundary, float]] = []
    for mark_index, boundary_index in pairs:
        mark = marks[mark_index]
        boundary = boundaries[boundary_index]
        delta = boundary.offset_mm - mark.offset_mm
        mark.status = "matched"
        mark.match_index = boundary_index
        mark.delta_mm = delta
        boundary.status = "matched"
        boundary.match_mark = mark.id
        boundary.delta_mm = delta
        matched_marks.append(mark)
        matched_boundaries.add(boundary_index)
        matches.append((mark, boundary, delta))

    for mark in marks:
        if mark.status != "matched":
            nearest = min(
                boundaries,
                key=lambda item: abs(item.offset_mm - mark.offset_mm),
                default=None,
            )
            if nearest is not None:
                mark.delta_mm = nearest.offset_mm - mark.offset_mm
    for index, boundary in enumerate(boundaries):
        if index not in matched_boundaries:
            nearest = min(
                marks,
                key=lambda item: abs(item.offset_mm - boundary.offset_mm),
                default=None,
            )
            if nearest is not None:
                boundary.delta_mm = boundary.offset_mm - nearest.offset_mm
    return marks, boundaries, matches


# ── Alineacion 2D para el overlay ───────────────────────────────────────────
@dataclass(frozen=True)
class Similarity:
    scale: float
    rotation_rad: float
    tx: float
    ty: float

    def apply_up(self, point: tuple[float, float]) -> tuple[float, float]:
        cos_r = math.cos(self.rotation_rad)
        sin_r = math.sin(self.rotation_rad)
        x, y = point
        return (
            self.scale * (cos_r * x - sin_r * y) + self.tx,
            self.scale * (sin_r * x + cos_r * y) + self.ty,
        )

    def apply_svg(self, point: tuple[float, float]) -> tuple[float, float]:
        x, y = self.apply_up(point)
        return (x, -y)


def fallback_verdict(
    expected_marks: int,
    sector_count: int,
    marks: Sequence[Mark],
    boundaries: Sequence[Boundary],
) -> dict:
    """D25 fallback: >=80 % de marcas, 0 huerfanas a >200 mm y <=36 sectores.

    Es el criterio aceptado por el usuario (2026-11-25) mientras el comparador
    logico `S`/`R`/`L` queda para F3/PCB. No sustituye a `--assert` (26/26),
    que sigue siendo el diagnostico estricto.
    """
    matched = [mark for mark in marks if mark.status == "matched"]
    missing = [mark for mark in marks if mark.status != "matched"]
    extra = [boundary for boundary in boundaries if boundary.status != "matched"]
    min_matched = math.ceil(expected_marks * FALLBACK_MIN_MATCHED_RATIO)
    max_extra_delta = 0.0
    orphans = 0
    for boundary in extra:
        nearest = min(
            (abs(mark.offset_mm - boundary.offset_mm) for mark in marks),
            default=math.inf,
        )
        max_extra_delta = max(max_extra_delta, nearest)
        if nearest > FALLBACK_MAX_ORPHAN_MM:
            orphans += 1
    passed = (
        len(matched) >= min_matched
        and orphans == 0
        and sector_count <= FALLBACK_MAX_SECTORS
    )
    return {
        "min_matched": min_matched,
        "matched": len(matched),
        "missing": len(missing),
        "extra": len(extra),
        "sectors": sector_count,
        "max_sectors": FALLBACK_MAX_SECTORS,
        "max_extra_delta_mm": max_extra_delta,
        "orphans_gt_200mm": orphans,
        "orphan_threshold_mm": FALLBACK_MAX_ORPHAN_MM,
        "pass": passed,
    }


def shape_verdict(
    scale: float,
    end_error_mm: float,
    max_end_error_mm: float = F2_MAX_END_ERROR_MM,
    max_scale: float = F2_MAX_SCALE,
) -> dict:
    """Go/no-go F2.0 de forma del mapa (D33): escala y residuo en END.

    Umbrales del ROADMAP, no de la captura: `error_end <= 500 mm` y
    `scale <= 1.04`. Si falla, F2.0 se detiene y se abre un spike de
    odometria/EKF antes de F2.1. No sustituye al criterio D25 (`--fallback`).
    """
    checks = {
        "scale": scale <= max_scale,
        "end_error": end_error_mm <= max_end_error_mm,
    }
    return {
        "scale": scale,
        "max_scale": max_scale,
        "end_error_mm": end_error_mm,
        "max_end_error_mm": max_end_error_mm,
        "checks": checks,
        "pass": all(checks.values()),
    }


def alignment_for(track: Track, robot_map: RobotMap) -> tuple[Similarity, float, float]:
    """Ancla START+rumbo y escala por la vuelta; END se usa como diagnostico.

    Un ajuste de dos puntos START->END amplifica el error de la pose final del
    robot (la polilinea es cordal y el END real puede estar desplazado). Por eso
    el overlay se ancla en START y en el rumbo de la pista, con la escala global
    de la vuelta; el residuo en END se reporta como `error_end` y no deforma el
    mapa.
    """
    start_up = (track.start_point[0], -track.start_point[1])
    end_up = (track.end_point[0], -track.end_point[1])
    start_heading = math.atan2(-track.start_tangent[1], track.start_tangent[0])
    similarity = Similarity(
        scale=track.lap_mm / robot_map.total_mm,
        rotation_rad=start_heading,
        tx=start_up[0],
        ty=start_up[1],
    )
    # El robot arranca con theta=0 en su propio marco; el ancla de rumbo hace
    # que ese 0 coincida con la tangente SVG. El error de rumbo no se estima
    # aparte: se reporta 0 por construccion y el residuo de END es la senal.
    heading_error = 0.0
    mapped_end = similarity.apply_up(robot_map.end_pose)
    end_error = distance(mapped_end, end_up)
    return similarity, heading_error, end_error


# ── Informe y overlay ───────────────────────────────────────────────────────
def _fmt(value: Optional[float], digits: int = 1) -> str:
    return "—" if value is None else f"{value:+.{digits}f}"


def build_report(
    track: Track,
    robot_map: RobotMap,
    marks: Sequence[Mark],
    boundaries: Sequence[Boundary],
    tolerance_mm: float,
    similarity: Similarity,
    heading_error: float,
    end_error: float,
) -> str:
    matched = [mark for mark in marks if mark.status == "matched"]
    missing = [mark for mark in marks if mark.status != "matched"]
    extra = [boundary for boundary in boundaries if boundary.status != "matched"]
    lines: list[str] = [
        "# Comparacion pista SVG vs mapa del robot (D25)",
        f"svg: perímetro={track.perimeter_mm:.1f} mm, START s={track.start_s_mm:.1f} mm, "
        f"END s={track.end_s_mm:.1f} mm, vuelta={track.lap_mm:.1f} mm",
        f"mapa: muestras={len(robot_map.samples)}, sectores={robot_map.sector_count}, "
        f"longitud_polilinea={robot_map.total_mm:.1f} mm, "
        f"end_pose=({robot_map.end_pose[0]:.1f},{robot_map.end_pose[1]:.1f}) mm",
        f"alineacion: START+rumbo, escala={similarity.scale:.6f}, "
        f"rotacion={math.degrees(similarity.rotation_rad):+.3f} deg, "
        f"error_rumbo_start={math.degrees(heading_error):+.2f} deg (anclado), "
        f"error_end={end_error:.1f} mm (residuo sin ajustar)",
        f"marcas_izquierdas: {len(track.left_marks)} (esperadas {track.expected_marks}); "
        f"fronteras_interiores: {len(boundaries)}; tolerancia={tolerance_mm:.1f} mm",
    ]
    if track.out_of_lap:
        lines.append(
            "marcas_fuera_de_vuelta: "
            + ", ".join(f"{mark.id}@{mark.offset_mm:.1f}" for mark in track.out_of_lap)
        )
    for warning in track.warnings:
        lines.append(f"aviso: {warning}")
    for warning in robot_map.warnings:
        lines.append(f"aviso: {warning}")

    verdict = "PASS" if (len(matched) == track.expected_marks and not missing and not extra) else "FAIL"
    lines.append(
        f"RESUMEN: matched={len(matched)} missing={len(missing)} extra={len(extra)} -> {verdict}"
    )
    lines.append("")
    lines.append("## Marcas")
    lines.append("id       offset_mm  estado   sector  raw_mm  scaled_mm  delta_mm")
    for mark in marks:
        if mark.status == "matched":
            boundary = boundaries[mark.match_index] if mark.match_index is not None else None
            sector = "—" if boundary is None else str(boundary.sector_index)
            raw = "—" if boundary is None else f"{boundary.raw_mm:.1f}"
            scaled = "—" if boundary is None else f"{boundary.offset_mm:.1f}"
            lines.append(
                f"{mark.id:8s} {mark.offset_mm:10.1f}  matched  {sector:>6s}  "
                f"{raw:>7s}  {scaled:>9s}  {_fmt(mark.delta_mm)}"
            )
        else:
            nearest_text = ""
            if mark.delta_mm is not None:
                nearest_text = f" (frontera mas cercana: delta={mark.delta_mm:+.1f} mm)"
            lines.append(
                f"{mark.id:8s} {mark.offset_mm:10.1f}  missing  {nearest_text}"
            )
    lines.append("")
    lines.append("## Fronteras sin marca")
    lines.append("idx  sector  tipo      raw_mm  scaled_mm  marca_cercana  delta_mm")
    for boundary in extra:
        nearest = min(marks, key=lambda item: abs(item.offset_mm - boundary.offset_mm))
        delta = boundary.offset_mm - nearest.offset_mm
        note = "" if nearest.status == "matched" else " (missing)"
        lines.append(
            f"{boundary.index:3d}  {boundary.sector_index:6d}  {boundary.sector_type:8s}  "
            f"{boundary.raw_mm:7.1f}  {boundary.offset_mm:9.1f}  "
            f"{nearest.id + note:24s}  {delta:+8.1f}"
        )
    return "\n".join(lines)


def write_json_report(
    path: Path,
    track: Track,
    robot_map: RobotMap,
    marks: Sequence[Mark],
    boundaries: Sequence[Boundary],
    tolerance_mm: float,
    similarity: Similarity,
    heading_error: float,
    end_error: float,
    max_end_error_mm: float = F2_MAX_END_ERROR_MM,
    max_scale: float = F2_MAX_SCALE,
) -> None:
    matched = [mark for mark in marks if mark.status == "matched"]
    missing = [mark for mark in marks if mark.status != "matched"]
    extra = [boundary for boundary in boundaries if boundary.status != "matched"]
    payload = {
        "svg": {
            "perimeter_mm": track.perimeter_mm,
            "start_s_mm": track.start_s_mm,
            "end_s_mm": track.end_s_mm,
            "lap_mm": track.lap_mm,
            "expected_marks": track.expected_marks,
            "left_marks": len(track.left_marks),
            "warnings": track.warnings,
        },
        "map": {
            "path": str(robot_map.path),
            "samples": len(robot_map.samples),
            "sectors": robot_map.sector_count,
            "total_mm": robot_map.total_mm,
            "scale": robot_map.scale,
            "end_pose_mm": list(robot_map.end_pose),
        },
        "alignment": {
            "scale": similarity.scale,
            "rotation_deg": math.degrees(similarity.rotation_rad),
            "heading_error_deg": math.degrees(heading_error),
            "end_error_mm": end_error,
        },
        "tolerance_mm": tolerance_mm,
        "summary": {
            "matched": len(matched),
            "missing": len(missing),
            "extra": len(extra),
            "pass": len(matched) == track.expected_marks and not missing and not extra,
        },
        "fallback": fallback_verdict(
            track.expected_marks,
            robot_map.sector_count,
            marks,
            boundaries,
        ),
        "shape": shape_verdict(
            similarity.scale,
            end_error,
            max_end_error_mm,
            max_scale,
        ),
        "marks": [
            {
                "id": mark.id,
                "offset_mm": mark.offset_mm,
                "status": mark.status,
                "sector_index": (
                    boundaries[mark.match_index].sector_index
                    if mark.match_index is not None
                    else None
                ),
                "raw_mm": (
                    boundaries[mark.match_index].raw_mm
                    if mark.match_index is not None
                    else None
                ),
                "scaled_mm": (
                    boundaries[mark.match_index].offset_mm
                    if mark.match_index is not None
                    else None
                ),
                "delta_mm": mark.delta_mm,
                "distance_to_center_mm": mark.distance_mm,
            }
            for mark in marks
        ],
        "boundaries": [
            {
                "index": boundary.index,
                "sector_index": boundary.sector_index,
                "sector_type": boundary.sector_type,
                "sample_index": boundary.sample_index,
                "raw_mm": boundary.raw_mm,
                "scaled_mm": boundary.offset_mm,
                "status": boundary.status,
                "match_mark": boundary.match_mark,
                "delta_mm": boundary.delta_mm,
            }
            for boundary in boundaries
        ],
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as handle:
        json.dump(payload, handle, indent=2, ensure_ascii=False)
        handle.write("\n")


def write_overlay(
    path: Path,
    track: Track,
    robot_map: RobotMap,
    marks: Sequence[Mark],
    boundaries: Sequence[Boundary],
    similarity: Similarity,
    tolerance_mm: float = DEFAULT_TOLERANCE_MM,
) -> None:
    all_points = list(track.points)
    robot_svg = [similarity.apply_svg(point) for point in robot_map.samples]
    all_points.extend(robot_svg)
    min_x = min(point[0] for point in all_points) - 120.0
    max_x = max(point[0] for point in all_points) + 120.0
    min_y = min(point[1] for point in all_points) - 120.0
    max_y = max(point[1] for point in all_points) + 120.0
    width = max_x - min_x
    height = max_y - min_y

    def line(points: Sequence[tuple[float, float]], **attrs: str | float) -> str:
        payload = " ".join(f"{x:.1f},{y:.1f}" for x, y in points)
        attributes = " ".join(f'{key}="{value}"' for key, value in attrs.items())
        return f'<polyline points="{payload}" {attributes}/>'

    parts: list[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="{min_x:.1f} {min_y:.1f} {width:.1f} {height:.1f}" '
        f'width="{width:.0f}mm" height="{height:.0f}mm">',
        '<rect x="{:.1f}" y="{:.1f}" width="{:.1f}" height="{:.1f}" fill="#101010"/>'.format(
            min_x, min_y, width, height
        ),
        line(track.points + [track.points[0]], fill="none", stroke="#555555", **{"stroke-width": 19, "stroke-linejoin": "round"}),
        line(track.points + [track.points[0]], fill="none", stroke="#bbbbbb", **{"stroke-width": 1}),
        line(robot_svg, fill="none", stroke="#00d0ff", **{"stroke-width": 2, "stroke-opacity": 0.85}),
    ]
    # Marcas izquierdas comparadas y START/END.
    for mark in marks:
        color = "#00ff88" if mark.status == "matched" else "#ff9900"
        width_mark = 3 if mark.status == "matched" else 7
        parts.append(
            f'<line x1="{mark.segment[0][0]:.1f}" y1="{mark.segment[0][1]:.1f}" '
            f'x2="{mark.segment[1][0]:.1f}" y2="{mark.segment[1][1]:.1f}" '
            f'stroke="{color}" stroke-width="{width_mark}"/>'
        )
        if mark.status != "matched":
            projection = project_point(track.points, track.cumulative, mark.midpoint)
            parts.append(
                f'<circle cx="{projection.point[0]:.1f}" cy="{projection.point[1]:.1f}" r="12" '
                f'fill="none" stroke="#ff9900" stroke-width="4"/>'
            )
            parts.append(
                f'<text x="{projection.point[0] + 14:.1f}" y="{projection.point[1] - 10:.1f}" '
                f'fill="#ff9900" font-family="monospace" font-size="30">{mark.id}</text>'
            )
    for mark in track.right_marks:
        color = "#3388ff" if mark.id == START_ID else "#ff55ff"
        parts.append(
            f'<line x1="{mark.segment[0][0]:.1f}" y1="{mark.segment[0][1]:.1f}" '
            f'x2="{mark.segment[1][0]:.1f}" y2="{mark.segment[1][1]:.1f}" '
            f'stroke="{color}" stroke-width="6"/>'
        )
        label = "START" if mark.id == START_ID else "END"
        projection = project_point(track.points, track.cumulative, mark.midpoint)
        parts.append(
            f'<text x="{projection.point[0] + 14:.1f}" y="{projection.point[1] - 10:.1f}" '
            f'fill="{color}" font-family="monospace" font-size="30">{label}</text>'
        )

    # Fronteras de sector del robot.
    for boundary in boundaries:
        if boundary.sample_index >= len(robot_map.samples):
            continue
        point = similarity.apply_svg(robot_map.samples[boundary.sample_index])
        color = "#00ff00" if boundary.status == "matched" else "#ff2222"
        radius = 7 if boundary.status == "matched" else 10
        parts.append(
            f'<circle cx="{point[0]:.1f}" cy="{point[1]:.1f}" r="{radius}" '
            f'fill="{color}" fill-opacity="0.85" stroke="#000" stroke-width="1"/>'
        )
        if boundary.status != "matched":
            parts.append(
                f'<text x="{point[0] + 12:.1f}" y="{point[1] + 28:.1f}" fill="#ff2222" '
                f'font-family="monospace" font-size="26">sector {boundary.sector_index}</text>'
            )

    matched = sum(1 for mark in marks if mark.status == "matched")
    missing = sum(1 for mark in marks if mark.status != "matched")
    extra = sum(1 for boundary in boundaries if boundary.status != "matched")
    legend_x = min_x + 30.0
    legend_y = min_y + 50.0
    legend = [
        f"D25 SVG vs mapa: matched={matched}/{track.expected_marks} missing={missing} extra={extra}",
        "verde=matched  naranja=marca missing  rojo=frontera extra  azul=START  magenta=END",
        f"tolerancia={tolerance_mm:.0f} mm  azul claro=trayectoria del robot",
    ]
    for index, text in enumerate(legend):
        parts.append(
            f'<text x="{legend_x:.1f}" y="{legend_y + index * 36:.1f}" fill="#ffffff" '
            f'font-family="monospace" font-size="28">{text}</text>'
        )
    parts.append("</svg>")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(parts) + "\n", encoding="utf-8")


# ── Self-test ───────────────────────────────────────────────────────────────
def _selftest_rectangle_svg(
    *,
    start_s: float = 500.0,
    end_s: float = 3500.0,
    mark_offsets: Sequence[float] = (200.0, 800.0, 1600.0, 2200.0, 2800.0),
) -> str:
    """Pista rectangular 1000x1000 mm (perimetro 4000) con marcas conocidas."""
    perimeter = 4000.0

    def point_at(s_value: float) -> tuple[float, float]:
        s_value %= perimeter
        if s_value <= 1000.0:
            return (s_value, 0.0)
        if s_value <= 2000.0:
            return (1000.0, s_value - 1000.0)
        if s_value <= 3000.0:
            return (1000.0 - (s_value - 2000.0), 1000.0)
        return (0.0, 1000.0 - (s_value - 3000.0))

    def left_offset(s_value: float) -> tuple[float, float]:
        s_value %= perimeter
        if s_value <= 1000.0:
            return (0.0, -60.0)
        if s_value <= 2000.0:
            return (60.0, 0.0)
        if s_value <= 3000.0:
            return (0.0, 60.0)
        return (-60.0, 0.0)

    def right_offset(s_value: float) -> tuple[float, float]:
        x, y = left_offset(s_value)
        return (-x, -y)

    def mark_path(center: tuple[float, float], offset: tuple[float, float]) -> str:
        return (
            f"M {center[0]:.6f},{center[1]:.6f} "
            f"l {offset[0]:.6f},{offset[1]:.6f}"
        )

    parts = [
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1200 1200">',
        '<g id="g4902" transform="translate(100,100)">',
        '<path id="Sketch_w0001" d="M 0,0 L 1000,0 L 1000,1000 L 0,1000 Z"/>',
    ]
    start_center = point_at(start_s)
    parts.append(
        f'<path id="Sketch_w0024" d="{mark_path(start_center, right_offset(start_s))}"/>'
    )
    end_center = point_at(end_s)
    parts.append(
        f'<path id="Sketch_w0023" d="{mark_path(end_center, right_offset(end_s))}"/>'
    )
    for index, offset in enumerate(mark_offsets):
        mark_id = f"Sketch_w{index + 2:04d}"
        center = point_at(start_s + offset)
        parts.append(f'<path id="{mark_id}" d="{mark_path(center, left_offset(start_s + offset))}"/>')
    parts.append("</g></svg>")
    return "\n".join(parts)


def _selftest_map_csv(
    path: Path,
    *,
    lap_mm: float,
    boundaries: Sequence[float],
    total_mm: Optional[float] = None,
    sector_starts: Optional[Sequence[int]] = None,
) -> None:
    total = total_mm if total_mm is not None else lap_mm
    spacing = 10.0
    sample_count = int(round(total / spacing)) + 1
    samples = [(min(index * spacing, total), 0.0, 0.0) for index in range(sample_count)]
    # Ajusta la ultima muestra exactamente al total.
    samples[-1] = (total, 0.0, 0.0)
    if total == 0.0:
        samples = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)]
    indices: list[int] = []
    for boundary in boundaries:
        index = int(round(boundary / spacing))
        index = max(1, min(index, len(samples) - 1))
        indices.append(index)
    indices = sorted(set(indices))
    lines = [
        f"# map,begin,format=1,version=1,magic=0x524D4150,header_size=64,spacing_mm=10,"
        f"valid=1,finalize=1,samples={len(samples)},sectors={len(indices)},"
        f"capacity_samples=10064,capacity_bytes=131072,bytes_used=1024,"
        f"start_distance_mm=0,end_distance_mm={total:.3f},"
        f"start_x_mm=0,start_y_mm=0,start_theta_rad=0,"
        f"end_x_mm={samples[-1][0]:.9g},end_y_mm=0,end_theta_rad=0,"
        f"wheel_scale_centi=250,wheel_separation_centi=11200,flags=0x0001,mode=home,crc32=0"
    ]
    for index, (x, y, theta) in enumerate(samples):
        lines.append(f"sample,{index},{x:.9g},{y:.9g},{theta:.9g}")
    starts = sector_starts if sector_starts is not None else [0] * len(indices)
    previous = 0
    for sector_index, (end_index, start_index) in enumerate(zip(indices, starts)):
        actual_start = previous if sector_index > 0 else 0
        length = int(round((end_index - actual_start) * spacing))
        lines.append(
            f"sector,{sector_index},{actual_start},{end_index},straight,0,{length},0,0,0"
        )
        previous = end_index
    lines.append("# map,end,format=1,result=ok")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def run_self_test() -> int:
    failures: list[str] = []
    cases = 0

    def check(name: str, condition: bool, detail: str = "") -> None:
        nonlocal cases
        cases += 1
        if not condition:
            failures.append(f"{name}: {detail}")

    # Parser basico e implicito.
    line_points = path_points("M 0,0 L 10,0 L 10,10 Z")
    check(
        "path-line",
        len(line_points) == 4 and line_points[0] == (0.0, 0.0) and line_points[-1] == (0.0, 0.0),
        str(line_points),
    )
    implicit = path_points("m 10,10 5,0 0,5 z")
    check(
        "path-implicit-relative",
        len(implicit) == 4
        and implicit[0] == (10.0, 10.0)
        and implicit[1] == (15.0, 10.0)
        and implicit[2] == (15.0, 15.0)
        and implicit[3] == (10.0, 10.0),
        str(implicit),
    )
    arc = path_points("M 0,0 A 10,10 0 0 1 20,0")
    check(
        "path-arc-endpoints",
        abs(distance(arc[0], (0.0, 0.0))) < 1e-6
        and abs(distance(arc[-1], (20.0, 0.0))) < 1e-6,
        str((arc[0], arc[-1])),
    )
    if len(arc) > 2:
        midpoint = arc[len(arc) // 2]
        check(
            "path-arc-radius",
            abs(math.hypot(midpoint[0] - 10.0, midpoint[1]) - 10.0) < 0.2,
            f"midpoint={midpoint}",
        )

    # Transformadas compuestas.
    transform = parse_transform("translate(10,20) scale(2)")
    check("transform-compose", transform.apply((1.0, 1.0)) == (12.0, 22.0), str(transform.apply((1.0, 1.0))))
    flip = parse_transform("matrix(1,0,0,-1,0,0)")
    check("transform-matrix", flip.apply((2.0, 3.0)) == (2.0, -3.0), str(flip.apply((2.0, 3.0))))

    # Matching: hueco, extra y falso duplicado.
    def mark(mark_id: str, offset: float) -> Mark:
        return Mark(
            id=mark_id,
            midpoint=(0.0, 0.0),
            segment=((0.0, 0.0), (1.0, 0.0)),
            s_mm=offset,
            offset_mm=offset,
            distance_mm=60.0,
            side=60.0,
            in_lap=True,
        )

    def boundary(index: int, offset: float) -> Boundary:
        return Boundary(
            index=index,
            offset_mm=offset,
            raw_mm=offset,
            sample_index=index,
            sector_index=index,
            sector_type="turn",
            sector_length_mm=100,
        )

    marks = [mark(f"m{index}", value) for index, value in enumerate((100.0, 300.0, 500.0))]
    boundaries = [boundary(0, 105.0), boundary(1, 305.0), boundary(2, 505.0)]
    pairs = match_sequences(marks, boundaries, 50.0)
    check("match-good", len(pairs) == 3, str(pairs))
    boundaries_missing = [boundary(0, 105.0), boundary(1, 505.0)]
    pairs = match_sequences(marks, boundaries_missing, 50.0)
    check("match-missing", len(pairs) == 2 and pairs[1] == (2, 1), str(pairs))
    boundaries_extra = [boundary(0, 105.0), boundary(1, 305.0), boundary(2, 505.0), boundary(3, 700.0)]
    pairs = match_sequences(marks, boundaries_extra, 50.0)
    check("match-extra", len(pairs) == 3, str(pairs))
    boundaries_double = [boundary(0, 105.0), boundary(1, 305.0), boundary(2, 490.0), boundary(3, 510.0)]
    pairs = match_sequences(marks, boundaries_double, 50.0)
    check("match-double", len(pairs) == 3 and pairs[-1][1] in (2, 3), str(pairs))

    # Pista sintetica completa: 5 marcas, mapa con todas las fronteras.
    with tempfile.TemporaryDirectory(prefix="svg-compare-selftest-") as tmp:
        tmp_path = Path(tmp)
        svg_path = tmp_path / "track.svg"
        csv_path = tmp_path / "map.csv"
        svg_path.write_text(_selftest_rectangle_svg(), encoding="utf-8")
        _selftest_map_csv(
            csv_path,
            lap_mm=3000.0,
            boundaries=(200.0, 800.0, 1600.0, 2200.0, 2800.0),
        )
        synthetic_ids = tuple(f"Sketch_w{index + 2:04d}" for index in range(5))
        track = load_track(svg_path, expected_marks=5, left_mark_ids=synthetic_ids)
        check(
            "synthetic-track",
            abs(track.perimeter_mm - 4000.0) < 1e-6
            and abs(track.lap_mm - 3000.0) < 1e-6
            and len(track.left_marks) == 5,
            f"perimeter={track.perimeter_mm} lap={track.lap_mm} left={len(track.left_marks)}",
        )
        robot_map = _parse_map_csv(csv_path)
        marks5, boundaries5, matches5 = compare(track, robot_map, 50.0)
        check(
            "synthetic-good",
            len(matches5) == 5
            and all(mark.status == "matched" for mark in marks5)
            and all(boundary.status == "matched" for boundary in boundaries5),
            f"matches={len(matches5)}",
        )
        _selftest_map_csv(
            csv_path,
            lap_mm=3000.0,
            boundaries=(200.0, 800.0, 2200.0, 2800.0),
        )
        robot_map = _parse_map_csv(csv_path)
        marks5, boundaries5, matches5 = compare(track, robot_map, 50.0)
        missing = [mark for mark in marks5 if mark.status != "matched"]
        check(
            "synthetic-missing",
            len(matches5) == 4 and len(missing) == 1 and missing[0].id == "Sketch_w0004",
            f"matches={len(matches5)} missing={[mark.id for mark in missing]}",
        )
        _selftest_map_csv(
            csv_path,
            lap_mm=3000.0,
            boundaries=(200.0, 800.0, 1600.0, 2200.0, 2800.0, 2500.0),
        )
        robot_map = _parse_map_csv(csv_path)
        marks5, boundaries5, matches5 = compare(track, robot_map, 50.0)
        extra = [boundary for boundary in boundaries5 if boundary.status != "matched"]
        check(
            "synthetic-extra",
            len(matches5) == 5 and len(extra) == 1,
            f"matches={len(matches5)} extra={len(extra)}",
        )

    # R9 (low): fallback D25 como veredicto estable (>=80 % matched, 0
    # huerfanas a <=200 mm, <=36 sectores).
    def fallback_mark(index: int, offset: float, status: str) -> Mark:
        return Mark(
            id=f"w{index:04d}",
            midpoint=(0.0, 0.0),
            segment=((0.0, 0.0), (1.0, 0.0)),
            s_mm=offset,
            offset_mm=offset,
            distance_mm=60.0,
            side=60.0,
            in_lap=True,
            status=status,
        )

    def fallback_boundary(index: int, offset: float, status: str) -> Boundary:
        return Boundary(
            index=index,
            offset_mm=offset,
            raw_mm=offset,
            sample_index=index,
            sector_index=index,
            sector_type="turn",
            sector_length_mm=100,
            status=status,
        )

    fallback_marks = [fallback_mark(index, index * 100.0, "missing") for index in range(26)]
    fallback_matched_21 = [
        fallback_mark(index, index * 100.0, "matched" if index < 21 else "missing")
        for index in range(26)
    ]
    fallback_extra_near = [
        fallback_boundary(21, 2050.0, "extra"),
        fallback_boundary(22, 2100.0, "extra"),
    ]
    verdict = fallback_verdict(26, 30, fallback_matched_21, fallback_extra_near)
    check(
        "fallback-good",
        verdict["pass"] and verdict["matched"] == 21 and verdict["orphans_gt_200mm"] == 0,
        str(verdict),
    )
    fallback_matched_20 = [
        fallback_mark(index, index * 100.0, "matched" if index < 20 else "missing")
        for index in range(26)
    ]
    verdict = fallback_verdict(26, 30, fallback_matched_20, fallback_extra_near)
    check("fallback-low-matched", not verdict["pass"], str(verdict))
    verdict = fallback_verdict(
        26,
        30,
        fallback_matched_21,
        [fallback_boundary(21, 2800.0, "extra")],
    )
    check("fallback-orphan", not verdict["pass"], str(verdict))
    verdict = fallback_verdict(26, 37, fallback_matched_21, fallback_extra_near)
    check("fallback-too-many-sectors", not verdict["pass"], str(verdict))

    # F2.0 (D33): go/no-go de forma (error_end <= 500 mm, scale <= 1.04).
    verdict = shape_verdict(1.0357, 497.6)
    check(
        "shape-good",
        verdict["pass"] and verdict["max_end_error_mm"] == 500.0 and verdict["max_scale"] == 1.04,
        str(verdict),
    )
    verdict = shape_verdict(1.0, 500.1)
    check("shape-end-error", not verdict["pass"], str(verdict))
    verdict = shape_verdict(1.0401, 100.0)
    check("shape-scale", not verdict["pass"], str(verdict))
    verdict = shape_verdict(1.04, 500.0)
    check("shape-boundary", verdict["pass"], str(verdict))

    # SVG real: geometria de referencia (si esta disponible).
    if DEFAULT_SVG.exists():
        try:
            real = load_track(DEFAULT_SVG, expected_marks=EXPECTED_LEFT_MARKS)
            check(
                "real-track-perimeter",
                abs(real.perimeter_mm - 11319.7) < 1.0,
                f"perimeter={real.perimeter_mm:.3f}",
            )
            check(
                "real-track-lap",
                abs(real.lap_mm - 10819.7) < 1.0,
                f"lap={real.lap_mm:.3f}",
            )
            check(
                "real-track-marks",
                len(real.left_marks) == EXPECTED_LEFT_MARKS,
                f"left={len(real.left_marks)}",
            )
            check(
                "real-track-first-last",
                abs(real.left_marks[0].offset_mm - 319.0) < 1.0
                and abs(real.left_marks[-1].offset_mm - 10547.3) < 1.0,
                f"first={real.left_marks[0].offset_mm:.1f} last={real.left_marks[-1].offset_mm:.1f}",
            )
            check(
                "real-track-mark-distance",
                all(abs(mark.distance_mm - MARK_OFFSET_MM) <= MARK_OFFSET_TOL_MM for mark in real.left_marks),
                "alguna marca fuera de 60 +/-10 mm",
            )
        except CompareError as error:
            check("real-track", False, str(error))

    if failures:
        for failure in failures:
            print(f"self-test FAIL: {failure}")
        print(f"self-test: FAIL ({cases - len(failures)}/{cases} casos)")
        return 1
    print(f"self-test: PASS ({cases} casos)")
    return 0


# ── CLI ─────────────────────────────────────────────────────────────────────
def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Compara robotracer-track.svg con el mapa de una vuelta del robot (D25)."
    )
    parser.add_argument("csv", nargs="?", type=Path, help="volcado CSV del mapa (DEBUG_SRAM)")
    parser.add_argument("--svg", type=Path, default=DEFAULT_SVG, help="pista SVG (mm)")
    parser.add_argument(
        "--tolerance-mm",
        type=float,
        default=DEFAULT_TOLERANCE_MM,
        help="radio de emparejamiento marca-frontera (por defecto 150 mm)",
    )
    parser.add_argument(
        "--expect-marks",
        type=int,
        default=EXPECTED_LEFT_MARKS,
        help="marcas izquierdas esperadas en la vuelta (D25: 26)",
    )
    parser.add_argument("--assert", dest="assert_mode", action="store_true", help="falla si no hay 26/26")
    parser.add_argument(
        "--fallback",
        action="store_true",
        help="D25 fallback: >=80 %% de marcas, 0 huerfanas >200 mm y <=36 sectores",
    )
    parser.add_argument(
        "--assert-shape",
        action="store_true",
        help="F2.0: falla si error_end > --max-end-error-mm o scale > --max-scale",
    )
    parser.add_argument(
        "--max-end-error-mm",
        type=float,
        default=F2_MAX_END_ERROR_MM,
        help=f"error_end maximo F2.0 (def {F2_MAX_END_ERROR_MM:.0f} mm)",
    )
    parser.add_argument(
        "--max-scale",
        type=float,
        default=F2_MAX_SCALE,
        help=f"escala maxima F2.0 (def {F2_MAX_SCALE:.2f})",
    )
    parser.add_argument("--overlay", type=Path, help="escribe un SVG con la pista y el mapa alineado")
    parser.add_argument("--json", type=Path, help="escribe el informe machine-readable")
    parser.add_argument("--self-test", action="store_true", help="valida parser, geometria y matching")
    parser.add_argument("--guide", action="store_true", help="imprime las directrices de comparacion")
    args = parser.parse_args(argv)

    if args.self_test:
        return run_self_test()
    if args.guide:
        print(GUIDE)
        return 0
    if args.csv is None:
        parser.error("falta el CSV del mapa (o usa --self-test/--guide)")
    if args.tolerance_mm <= 0.0:
        parser.error("--tolerance-mm debe ser mayor que 0")
    if args.max_end_error_mm <= 0.0:
        parser.error("--max-end-error-mm debe ser mayor que 0")
    if args.max_scale <= 0.0:
        parser.error("--max-scale debe ser mayor que 0")

    try:
        track = load_track(args.svg, args.expect_marks)
        robot_map = _parse_map_csv(args.csv)
        marks, boundaries, _ = compare(track, robot_map, args.tolerance_mm)
        similarity, heading_error, end_error = alignment_for(track, robot_map)
    except CompareError as error:
        print(f"ERROR: {error}", file=sys.stderr)
        return 2

    shape = shape_verdict(
        similarity.scale,
        end_error,
        args.max_end_error_mm,
        args.max_scale,
    )

    print(build_report(
        track,
        robot_map,
        marks,
        boundaries,
        args.tolerance_mm,
        similarity,
        heading_error,
        end_error,
    ))
    if args.json is not None:
        write_json_report(
            args.json,
            track,
            robot_map,
            marks,
            boundaries,
            args.tolerance_mm,
            similarity,
            heading_error,
            end_error,
            args.max_end_error_mm,
            args.max_scale,
        )
        print(f"JSON: {args.json}")
    if args.overlay is not None:
        write_overlay(
            args.overlay,
            track,
            robot_map,
            marks,
            boundaries,
            similarity,
            args.tolerance_mm,
        )
        print(f"Overlay: {args.overlay}")

    matched = sum(1 for mark in marks if mark.status == "matched")
    missing = sum(1 for mark in marks if mark.status != "matched")
    extra = sum(1 for boundary in boundaries if boundary.status != "matched")
    strict_pass = matched == track.expected_marks and missing == 0 and extra == 0
    fallback = fallback_verdict(track.expected_marks, robot_map.sector_count, marks, boundaries)
    if args.assert_mode:
        print(
            f"D25 assert: {'PASS' if strict_pass else 'FAIL'} "
            f"(marcas={track.expected_marks}, matched={matched}, missing={missing}, extra={extra})"
        )
    if args.fallback:
        print(
            f"D25 fallback: {'PASS' if fallback['pass'] else 'FAIL'} "
            f"(matched={fallback['matched']}/{track.expected_marks}"
            f" (min={fallback['min_matched']}), missing={fallback['missing']}, "
            f"extra={fallback['extra']}, sectors={fallback['sectors']}/"
            f"{fallback['max_sectors']}, "
            f"max_extra_delta_mm={fallback['max_extra_delta_mm']:.1f}, "
            f"orphans_gt_200mm={fallback['orphans_gt_200mm']})"
        )
    if args.assert_shape:
        failed = [name for name, ok in shape["checks"].items() if not ok]
        detail = "" if not failed else f"; falla {','.join(failed)}"
        print(
            f"F2.0 forma: {'PASS' if shape['pass'] else 'FAIL'} "
            f"(scale={shape['scale']:.6f} <= {shape['max_scale']:.2f}, "
            f"error_end={shape['end_error_mm']:.1f} <= "
            f"{shape['max_end_error_mm']:.0f} mm{detail})"
        )
    if args.assert_mode and not strict_pass:
        return 1
    if args.fallback and not fallback["pass"]:
        return 1
    if args.assert_shape and not shape["pass"]:
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())

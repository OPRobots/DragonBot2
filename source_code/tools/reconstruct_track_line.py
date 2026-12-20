#!/usr/bin/env python3
"""Reconstruye la linea de la pista desde la pose y `line_offset` (F4.3d).

Contexto
--------
La pose del EKF es la del **eje** del robot; el array de sensores de linea esta
111,600 mm por delante (punto medio entre los sensores 11 y 12) y los sensores
describen un arco de R=60 mm con el centro de curvatura **detras** (entre el
array y el eje). D14 (ROADMAP) define que el mapa se evalua sobre la **linea
reconstruida**, no sobre la pose del eje:

    i   = clamp(line_offset / 80 + 11.5, 0, 23)     (indice del sensor)
    phi = (11.5 - i) * dphi                          (+ hacia la izquierda)
    x_s = L_c - R * (1 - cos phi)                    (centro detras)
    y_s = +R * sin phi                               (indice 0 = izquierda)
    p   = pose + Rot(theta) * (x_s, y_s)

`theta` se lee del log en **grados** (`odometry_get_theta_deg`) y se convierte a
radianes; `line_offset` esta en las mismas unidades que el firmware (±1000;
±920 son los sensores extremos) y cada sensor dista 80 unidades.

La alineacion con el SVG es la del propio marco de la odometria, sin escala
libre (escala=1): la longitud de la linea es diagnostico, no se corrige. Por
defecto el origen robot se ancla `START_ANCHOR_OFFSET_MM` mm (47 mm) detras del
punto START a lo largo de su tangente. Esa distancia es la separacion
longitudinal medida entre el sensor de marcas y el eje de giro: el sensor de
marcas esta 47 mm por delante del eje en el sentido de la marcha y, cuando
detecta la marca bajo el sensor, el eje (origen robot 0,0) queda 47 mm detras
de la marca. Anclar el origen robot al SVG START = -47 mm a lo largo de la
tangente de START (offset de representacion D19, aplicado por igual a pose y
linea via `frame_similarity`). Es solo anclaje
robot->SVG: no modifica la captura, la odometria ni el RTMAP crudos. Se puede
sobreescribir con `--start-anchor-offset-mm` o desactivar con
`--no-start-anchor-offset` (0 = anclaje clasico en START).

Metricas (D33/D14/D10.2)
------------------------
- `line_arc_length_mm` = longitud de arco de la linea reconstruida **sobre la
  referencia** (D10.2): se proyecta con la proyeccion consistente de rama de F0
  y se toma el avance entre la primera y la ultima muestra. Es la magnitud que
  valida D10.2; la polilinea cruda (`line_length_mm`) incluye la cuantizacion
  lateral del array (40 u = 2,34 mm) y el ruido de rumbo amplificado por el
  lever (111,6 mm), y solo vale como diagnostico / D33.
- `scale = vuelta_svg / longitud_linea` (<= 1.04 del contrato; usa la
  polilinea cruda para no cambiar D33).
- `error_end` = distancia del final de la linea al END del SVG (<= 500 mm).
  Con `--line-frame` se quita el lever del array (111,6 mm) usando el rumbo
  real de la muestra final, para que el arm no entre en `error_end`; el marco
  de la pose se reporta aparte. F4.3d2/M-2.
- posicion en las 3 primeras marcas izquierdas (<= 150 mm al punto medio de la
  marca; la marca esta a 60 mm de la linea central).
- tabla por sector (residuos de linea y de pose a la linea central del SVG);
  el residuo y `d_theta` son diagnostico, no pass/fail. F4.3d2/M-3.
- residuo en la primera curva (`--first-curve-mm`, 2 m por defecto).
- `--fit-array` prueba las 4 combinaciones (concavidad x signo) como
  cross-check; usa la polilinea cruda porque el signo del offset cambia su
  longitud. `--check-end` anade el diagnostico H2 (posicion y tangente al
  final de la vuelta, relativas a START).

Uso
---
    python3 tools/reconstruct_track_line.py <captura.csv> --out <prefijo> \\
        [--svg <track.svg>] [--fit-array] [--check-end] [--line-frame] \\
        [--start-anchor-offset-mm MM | --no-start-anchor-offset] \\
        [--json] [--line-points] [--assert-d33] [--assert-geometry]

`--assert-d33` sale distinto de 0 si falla D33 (`scale <= 1.04`,
`error_end <= 500 mm` en el marco elegido y las 3 primeras marcas <= 150 mm).
`--assert-geometry` solo exige la geometria (`scale` + 3 marcas) y deja el
`error_end` como diagnostico de pose. Los umbrales salen del ROADMAP
(D33/D14), no de la captura. El instrumento no modifica la captura ni el
firmware.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Optional, Sequence

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

from compare_track_svg import (  # noqa: E402
    CompareError,
    Projection,
    Similarity,
    Track,
    distance,
    project_point,
)
from track_import import load_track_auto as load_track  # noqa: E402
import track_config  # noqa: E402

DEFAULT_SVG = track_config.DEFAULT_SVG
from parse_odometry_log import (  # noqa: E402
    _meta_int,
    parse,
    read_capture_meta,
    reset_clip,
    segment_reset_info,
)

# ── Contrato D33/D14 (ROADMAP), no se deriva de la captura ──────────────────
MAX_SCALE = 1.04
MAX_END_ERROR_MM = 500.0
MAX_FIRST_MARK_MM = 150.0
# La marca esta a 60 mm de la linea central (MARK_OFFSET_MM en el comparador);
# su distancia esperada a la linea reconstruida es ~60 mm, no 0.
MARK_NOMINAL_MM = 60.0

# ── Geometria medida del array (usuario, 2026-12-01) ────────────────────────
SENSOR_COUNT = 24
SENSOR_CENTER_INDEX = 11.5
ARRAY_STEP_UNITS = 80.0  # line_offset por sensor
ARRAY_CLIP_UNITS = 920.0  # |line_offset| > 920: fuera del ultimo sensor
ARRAY_RADIUS_MM = 60.0
ARRAY_CENTER_MM = 111.600
ARRAY_HALF_ANGLE_DEG = 51.35

# Offset de anclaje START robot -> SVG (solo representacion/evaluacion, D19).
# Distancia longitudinal medida entre el sensor de marcas y el eje de giro: el
# sensor de marcas esta 47 mm por delante del eje en el sentido de la marcha;
# cuando la marca queda bajo el sensor, el eje (origen robot 0,0) esta 47 mm
# DETRAS de la marca. Por tanto se ancla el origen robot a -47 mm a lo largo de
# la tangente de START, aplicado a AMBAS trazas (pose y linea). No es una
# distancia lateral ni el timing de trigger (~0-3 mm); 45 mm es la medida
# alternativa/borde (~2 mm de tolerancia de montaje).
# Convencion: positivo = el origen robot (0,0) se ancla `offset` mm DETRAS de
# START a lo largo de la tangente de START, de modo que las polilineas
# robot->SVG se desplazan -offset*t_start. No cambia odometria, RTMAP,
# calibracion, firmware ni datos crudos; solo `frame_similarity` (y por tanto
# residuos, marcas y error_end de la representacion) lo aplica. `0.0` replica
# el anclaje clasico en el punto START; `--no-start-anchor-offset` lo desactiva.
START_ANCHOR_OFFSET_MM = 47.0

# D21: metadato `# map,begin` que declara que la odometria ya esta expresada
# en el marco fisico de la marca START (eje en start_x_mm=-47 al detectar START).
# En capturas nuevas el firmware aplica el offset una sola vez; las tools no
# deben volver a aplicar START_ANCHOR_OFFSET_MM. Capturas antiguas sin este
# metadato (start_x_mm=0) conservan el default 47 mm.
START_FRAME_START_MARK = "start_mark"


def metadata_start_frame(meta: Optional[dict]) -> str:
    """Frame declarado en `# map,begin` (`legacy` si no existe)."""
    if not isinstance(meta, dict):
        return "legacy"
    map_begin = meta.get("map_begin", {})
    if not isinstance(map_begin, dict):
        return "legacy"
    frame = str(map_begin.get("frame", "") or "").strip()
    if frame:
        return frame
    return "legacy"


def resolve_start_anchor_offset(
    meta: Optional[dict],
    explicit_mm: Optional[float] = None,
    disabled: bool = False,
) -> tuple[float, str]:
    """Resuelve el offset de anclaje robot->SVG sin doble correccion (D21).

    Precedencia:
    1. `disabled` (`--no-start-anchor-offset`) -> 0.0.
    2. `explicit_mm` (`--start-anchor-offset-mm`) -> valor explicito.
    3. `# map,begin` con `frame=start_mark` -> 0.0 (firmware D21 ya aplico -47).
    4. `# map,begin` con `start_x_mm ~= -47` y `start_y_mm ~= 0` -> 0.0.
    5. Captura antigua/sin metadatos -> `START_ANCHOR_OFFSET_MM` (47 mm).

    Devuelve `(offset_mm, source)` con una fuente estable para metricas/JSON.
    """
    if disabled:
        return 0.0, "flag:no_start_anchor_offset"
    if explicit_mm is not None:
        return float(explicit_mm), "flag:start_anchor_offset_mm"
    if isinstance(meta, dict):
        map_begin = meta.get("map_begin", {})
        if isinstance(map_begin, dict):
            frame = str(map_begin.get("frame", "") or "").strip()
            if frame == START_FRAME_START_MARK:
                return 0.0, f"metadata:frame={START_FRAME_START_MARK}"
            try:
                start_x = float(map_begin.get("start_x_mm"))
                start_y = float(map_begin.get("start_y_mm", "0"))
            except (TypeError, ValueError):
                start_x = start_y = None
            if (
                start_x is not None
                and start_y is not None
                and abs(start_x + START_ANCHOR_OFFSET_MM) <= 0.5
                and abs(start_y) <= 0.5
            ):
                return 0.0, "metadata:start_pose=-47"
    return START_ANCHOR_OFFSET_MM, "legacy_default"

# Unidades de firmware -> mm del centroide del array (ROADMAP line_loop_2000
# §5.1): 80 u por sensor y 4,675 mm entre sensores -> 0,0584375 mm/u.
OFFSET_MM_PER_UNIT = 4.675 / ARRAY_STEP_UNITS

# Ventana de la proyeccion consistente de rama (F0): el avance esperado se
# obtiene de la fraccion de odometria de la vuelta; 5 % de la vuelta cubre la
# guarda de escala de D38 (<=1,04) sin alcanzar la rama opuesta del cruce.
BRANCH_WINDOW_FRACTION = 0.05
BRANCH_WINDOW_MIN_MM = 150.0

END_MATCH_MAX_MM = 100.0
FIRST_CURVE_MM = 2000.0

# ── D10.2 medida independiente y cobertura (ROADMAP D10, contrato) ──────────
# La longitud independiente es la polilinea de pose + lever con `theta`
# suavizado, sin proyectar sobre el SVG. La ventana de suavizado es una escala
# **del robot**, no de la pista: 3 x el lever (3 x 111,6 = 334,8 mm), la
# distancia a la que el ruido de rumbo se amplifica por el brazo del array.
# No depende de `lap_mm`, asi que perturbar el SVG no puede mover la medida.
LINE_SMOOTH_LEVER_FACTOR = 3.0
# La cobertura/residuo contra el SVG es la segunda pata de D10.2: el arco debe
# cubrir la vuelta (+-tolerancia) sin saltos de rama y el residuo medio debe
# quedar por debajo del offset de una marca de sector (60 mm), la escala que el
# instrumento ya usa para "estar sobre la linea".
MAX_LINE_RESIDUAL_MEAN_MM = 60.0


class InstrumentError(ValueError):
    """Error de formato o de datos de la captura."""


# ── Geometria del array ─────────────────────────────────────────────────────
@dataclass(frozen=True)
class ArrayGeometry:
    concavity: str = "center-back"  # center-back | center-front
    sign: int = 1  # +1 = indice 0 a la izquierda
    center_mm: float = ARRAY_CENTER_MM
    radius_mm: float = ARRAY_RADIUS_MM
    half_angle_deg: float = ARRAY_HALF_ANGLE_DEG
    sensor_count: int = SENSOR_COUNT
    center_index: float = SENSOR_CENTER_INDEX

    @property
    def phi_step_rad(self) -> float:
        return math.radians(self.half_angle_deg) / (self.center_index)

    def sensor_point(self, line_offset: float) -> tuple[float, float]:
        index = line_offset / ARRAY_STEP_UNITS + self.center_index
        index = max(0.0, min(float(self.sensor_count - 1), index))
        phi = (self.center_index - index) * self.phi_step_rad
        bulge = self.radius_mm * (1.0 - math.cos(phi))
        x = (
            self.center_mm - bulge
            if self.concavity == "center-back"
            else self.center_mm + bulge
        )
        y = self.sign * self.radius_mm * math.sin(phi)
        return x, y

    def as_dict(self) -> dict:
        return {
            "concavity": self.concavity,
            "sign": self.sign,
            "center_mm": self.center_mm,
            "radius_mm": self.radius_mm,
            "half_angle_deg": self.half_angle_deg,
            "sensor_count": self.sensor_count,
            "center_index": self.center_index,
            "phi_step_rad": self.phi_step_rad,
            "step_units": ARRAY_STEP_UNITS,
            "clip_units": ARRAY_CLIP_UNITS,
        }

    def label(self) -> str:
        side = "izquierda" if self.sign > 0 else "derecha"
        return f"{self.concavity}/indice0-{side}"


def _wrap_deg(angle: float) -> float:
    return (angle + 180.0) % 360.0 - 180.0


def _percentile(values: Sequence[float], fraction: float) -> Optional[float]:
    if not values:
        return None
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


def offset_to_mm(line_offset: float) -> float:
    """Convierte `line_offset` (unidades de firmware) a mm (`ROADMAP` §5.1)."""
    return line_offset * OFFSET_MM_PER_UNIT


def l1_summary(
    offsets: Sequence[float],
    clip_units: float = ARRAY_CLIP_UNITS,
    valid: Optional[Sequence[bool]] = None,
) -> dict:
    """L1 fisico: error lateral medido por `line_offset`, en mm.

    `offsets` son unidades de firmware. Se descartan las muestras clipadas
    (`|offset| > clip_units`) y, si se pasa `valid`, las que el llamante marque
    como no utilizables (p. ej. ventanas de cruce congeladas). El `e_rms` es la
    RMS del offset en mm; `p95`/`max` tambien en mm.
    """
    values: list[float] = []
    clipped = 0
    excluded = 0
    for index, offset in enumerate(offsets):
        if abs(offset) > clip_units:
            clipped += 1
            continue
        if valid is not None and index < len(valid) and not valid[index]:
            excluded += 1
            continue
        values.append(offset_to_mm(offset))
    clean = [abs(value) for value in values]
    return {
        "samples": len(values),
        "clipped": clipped,
        "excluded": excluded,
        "e_rms_mm": math.sqrt(_mean([value * value for value in values]))
        if values
        else None,
        "mean_mm": _mean(values),
        "p95_mm": _percentile(clean, 0.95),
        "max_mm": max(clean) if clean else None,
    }


# ── Captura ─────────────────────────────────────────────────────────────────
@dataclass
class Capture:
    data: dict
    meta: dict
    first: int
    last: int
    end_source: str
    end_match_mm: Optional[float]
    reset: dict

    @property
    def samples(self) -> int:
        return len(self.data["t"])

    @property
    def window(self) -> int:
        return self.last - self.first + 1


def load_capture(path: Path) -> tuple[dict, dict]:
    datasets = parse(path)
    if not datasets:
        raise InstrumentError(f"no hay bloques de odometria en {path}")
    dataset = max(datasets, key=lambda item: len(item["data"]["t"]))
    data = dataset["data"]
    for field in ("pos_x", "pos_y", "angle", "line_offset"):
        if field not in data:
            raise InstrumentError(
                f"la captura no tiene '{field}'; se requiere el log de odometria "
                "(ligero o completo)"
            )
    return data, read_capture_meta(path)


def _find_reset(data, start_distance_mm: Optional[int] = None) -> tuple[Optional[int], str]:
    try:
        return reset_clip(data, start_distance_mm)
    except KeyError:
        return None, "none"


def _start_distance_mm(meta) -> Optional[int]:
    value = _meta_int(meta.get("map_begin", {}), "start_distance_mm", -1)
    return value if value > 0 else None


def _map_end_pose(meta) -> Optional[tuple[float, float]]:
    map_begin = meta["map_begin"]
    if str(map_begin.get("valid", "0")) not in ("1", "true", "True"):
        return None
    try:
        return float(map_begin["end_x_mm"]), float(map_begin["end_y_mm"])
    except (KeyError, TypeError, ValueError):
        return None


def prepare_capture(data, meta) -> Capture:
    total = len(data["t"])
    reset_index, reset_source = _find_reset(data, _start_distance_mm(meta))
    reset = segment_reset_info(data, reset_index, reset_source)
    first = reset_index if reset_index is not None else 0

    last = total - 1
    end_source = "log_end"
    end_match = None
    end_pose = _map_end_pose(meta)
    if end_pose is not None:
        px, py = data["pos_x"], data["pos_y"]
        best = min(
            range(first, total),
            key=lambda i: math.hypot(px[i] - end_pose[0], py[i] - end_pose[1]),
        )
        best_distance = math.hypot(px[best] - end_pose[0], py[best] - end_pose[1])
        if best_distance <= END_MATCH_MAX_MM:
            last = best
            end_source = "map_end_pose"
            end_match = best_distance

    if last <= first:
        raise InstrumentError(
            "la ventana util tiene menos de 2 muestras (reset/END mal detectados)"
        )
    return Capture(data, meta, first, last, end_source, end_match, reset)


def window(capture: Capture) -> dict:
    data = capture.data
    sl = slice(capture.first, capture.last + 1)
    rows = {
        "t": data["t"][sl],
        "x": data["pos_x"][sl],
        "y": data["pos_y"][sl],
        "theta_deg": data["angle"][sl],
        "line_offset": data["line_offset"][sl],
    }
    # F1: `sample_distances` usa la misma magnitud que el firmware
    # (`(left_mm + right_mm) / 2 - start_distance_mm`). El log completo la trae
    # por fila; el ligero no y cae al fallback documentado.
    if "left_mm" in data and "right_mm" in data:
        rows["left_mm"] = data["left_mm"][sl]
        rows["right_mm"] = data["right_mm"][sl]
    return rows


# ── Reconstruccion y alineacion ─────────────────────────────────────────────
def robot_points(rows: dict) -> list[tuple[float, float]]:
    return list(zip(rows["x"], rows["y"]))


def reconstruct_line(
    rows: dict, geometry: ArrayGeometry
) -> tuple[list[tuple[float, float]], int, list[int]]:
    points: list[tuple[float, float]] = []
    used: list[int] = []
    clipped = 0
    for index, (px, py, theta_deg, offset) in enumerate(
        zip(rows["x"], rows["y"], rows["theta_deg"], rows["line_offset"])
    ):
        if abs(offset) > ARRAY_CLIP_UNITS:
            clipped += 1
            continue
        sx, sy = geometry.sensor_point(offset)
        theta = math.radians(theta_deg)
        c, s = math.cos(theta), math.sin(theta)
        points.append((px + c * sx - s * sy, py + s * sx + c * sy))
        used.append(index)
    return points, clipped, used


def _median_sample_spacing(rows: dict) -> float:
    """Paso mediano entre muestras consecutivas de la pose (mm)."""
    xs = rows["x"]
    ys = rows["y"]
    if len(xs) < 2:
        return 10.0
    steps = [
        math.hypot(xs[index] - xs[index - 1], ys[index] - ys[index - 1])
        for index in range(1, len(xs))
    ]
    ordered = sorted(step for step in steps if step > 0.0)
    if not ordered:
        return 10.0
    return ordered[len(ordered) // 2]


def _odd_window_samples(window_mm: float, spacing_mm: float) -> int:
    """Numero impar de muestras para una media movil centrada."""
    raw = int(round(window_mm / spacing_mm)) if spacing_mm > 0.0 else 1
    if raw % 2 == 0:
        raw += 1
    return max(3, raw)


def smooth_theta_deg(theta_deg: Sequence[float], samples: int) -> list[float]:
    """Media movil centrada de `theta_deg` (unwrapped, sin circularidad)."""
    if samples <= 1 or len(theta_deg) < 2:
        return list(theta_deg)
    half = samples // 2
    prefix = [0.0]
    for value in theta_deg:
        prefix.append(prefix[-1] + value)
    count = len(theta_deg)
    smoothed: list[float] = []
    for index in range(count):
        low = max(0, index - half)
        high = min(count, index + half + 1)
        smoothed.append((prefix[high] - prefix[low]) / (high - low))
    return smoothed


def line_independent_length(rows: dict, geometry: ArrayGeometry) -> dict:
    """Longitud de la linea reconstruida sin usar el SVG (D10.2, independiente).

    Mide la polilinea de `pose + Rot(theta_suavizado) * array`. A diferencia del
    arco proyectado sobre el SVG (que es tautologico: `reference_arclength`
    reparte la odometria sobre la vuelta y una ondulacion lateral no cambia el
    arco), esta magnitud SI crece si la reconstruccion se alarga: conserva la
    sensibilidad a la longitud. La ventana de suavizado es 3 x lever (334,8 mm),
    una escala del robot: no usa `lap_mm` ni ninguna magnitud del SVG.
    """
    spacing = _median_sample_spacing(rows)
    window_mm = LINE_SMOOTH_LEVER_FACTOR * geometry.center_mm

    def length_for(window: float) -> float:
        samples = _odd_window_samples(window, spacing)
        smooth_rows = dict(rows)
        smooth_rows["theta_deg"] = smooth_theta_deg(rows["theta_deg"], samples)
        points, _, used = reconstruct_line(smooth_rows, geometry)
        # Si hay muestras clipadas se corta la polilinea en el hueco: no se
        # suma una cuerda artificial entre dos tramos separados.
        total = 0.0
        for index in range(1, len(points)):
            if used[index] - used[index - 1] == 1:
                total += math.hypot(
                    points[index][0] - points[index - 1][0],
                    points[index][1] - points[index - 1][1],
                )
        return total

    nominal = length_for(window_mm)
    low = length_for(window_mm * 0.7)
    high = length_for(window_mm * 1.3)
    return {
        "length_mm": nominal,
        "window_mm": window_mm,
        "window_low_mm": window_mm * 0.7,
        "window_high_mm": window_mm * 1.3,
        "samples": _odd_window_samples(window_mm, spacing),
        "spacing_mm": spacing,
        "min_mm": min(low, nominal, high),
        "max_mm": max(low, nominal, high),
    }


def d10_2_checks(
    metrics: dict, nominal_mm: float, tolerance: float
) -> tuple[dict, float, float]:
    """D10.2 exige DOS medidas: longitud independiente y cobertura/residuo SVG."""
    low = nominal_mm * (1.0 - tolerance)
    high = nominal_mm * (1.0 + tolerance)
    independent = metrics.get("line_independent_length_mm")
    arc = metrics.get("line_arc_length_mm")
    ratio = metrics.get("line_arc_length_ratio")
    residual = metrics.get("line_residual_mean_mm")
    fallbacks = (metrics.get("line_arc") or {}).get("fallbacks")
    checks = {
        "independent_length": (
            independent is not None and low <= independent <= high
        ),
        "coverage": (
            arc is not None
            and low <= arc <= high
            and ratio is not None
            and (1.0 - tolerance) <= ratio <= (1.0 + tolerance)
        ),
        "residual": (
            residual is not None and residual <= MAX_LINE_RESIDUAL_MEAN_MM
        ),
        "fallbacks": fallbacks == 0,
    }
    return checks, low, high


def frame_similarity(
    track: Track,
    start_anchor_offset_mm: float = START_ANCHOR_OFFSET_MM,
) -> Similarity:
    """Transformada marco robot -> marco SVG Y-arriba (START + rumbo de START).

    `start_anchor_offset_mm` es la distancia longitudinal sensor de marcas-eje
    (47 mm): el sensor de marcas esta 47 mm por delante del eje y, al detectar
    la marca, el eje (origen robot) queda 47 mm detras de la marca. Anclar el
    origen robot al SVG START equivale a desplazarlo `offset` mm detras de
    START a lo largo de la tangente de START (pose y linea se mueven
    `-offset * t_start` en SVG). Es un offset de anclaje de representacion:
    afecta por igual a pose y linea, no a la odometria/RTMAP crudos.
    """
    tangent_x, tangent_y = track.start_tangent
    norm = math.hypot(tangent_x, tangent_y)
    if norm == 0.0:
        raise ValueError("start_tangent nulo: no se puede aplicar el offset de anclaje")
    tx_unit, ty_unit = tangent_x / norm, tangent_y / norm
    start_heading = math.atan2(-ty_unit, tx_unit)
    return Similarity(
        scale=1.0,
        rotation_rad=start_heading,
        tx=track.start_point[0] - start_anchor_offset_mm * tx_unit,
        ty=-track.start_point[1] + start_anchor_offset_mm * ty_unit,
    )


def to_svg_down(
    points: Sequence[tuple[float, float]], similarity: Similarity
) -> list[tuple[float, float]]:
    return [(x, -y) for x, y in (similarity.apply_up(point) for point in points)]


def polyline_mm(points: Sequence[tuple[float, float]]) -> float:
    return sum(
        math.hypot(points[i][0] - points[i - 1][0], points[i][1] - points[i - 1][1])
        for i in range(1, len(points))
    )


def pose_path_lengths(rows: dict) -> list[float]:
    """Longitud de odometria acumulada por muestra (marco robot)."""
    xs = rows["x"]
    ys = rows["y"]
    lengths = [0.0]
    for index in range(1, len(xs)):
        lengths.append(
            lengths[-1] + math.hypot(xs[index] - xs[index - 1], ys[index] - ys[index - 1])
        )
    return lengths


def reference_arclength(rows: dict, track: Track) -> list[float]:
    """Longitud de arco esperada de una vuelta completa, muestra a muestra.

    Asume que la ventana util corresponde a una vuelta (START -> END, como en
    las capturas F3: reset de START y END por `map,end_pose`). La fraccion de
    odometria recorrida se reparte sobre `lap_mm`, de `start_s` a
    `start_s + lap_mm`.
    """
    lengths = pose_path_lengths(rows)
    total = lengths[-1]
    if total <= 1.0:
        raise InstrumentError("la captura no tiene recorrido de odometria")
    if not 0.5 * track.lap_mm <= total <= 1.5 * track.lap_mm:
        raise InstrumentError(
            "proyeccion consistente: la ventana no es una vuelta completa "
            f"(odometria {total:.0f} mm vs lap {track.lap_mm:.0f} mm); "
            "usa la proyeccion legacy para tramos"
        )
    return [
        track.start_s_mm + (length / total) * track.lap_mm for length in lengths
    ]


class Projector:
    """Proyeccion exacta a la polilinea del SVG con una rejilla uniforme.

    Una busqueda lineal es O(puntos_muestra x segmentos_svg); con ~1000
    muestras y ~5000 segmentos son varios segundos por analisis. La rejilla
    indexa los segmentos por celda y busca en anillos crecientes; el resultado
    es el mismo que `compare_track_svg.project_point` (se self-testea).
    """

    def __init__(self, track: Track, cell_mm: float = 100.0):
        self.track = track
        self.cell = cell_mm
        self.count = len(track.points)
        self.grid: dict[tuple[int, int], list[int]] = {}
        for index in range(self.count):
            first = track.points[index]
            second = track.points[(index + 1) % self.count]
            x0, x1 = sorted((first[0], second[0]))
            y0, y1 = sorted((first[1], second[1]))
            for cell_x in range(
                int(math.floor(x0 / cell_mm)), int(math.floor(x1 / cell_mm)) + 1
            ):
                for cell_y in range(
                    int(math.floor(y0 / cell_mm)), int(math.floor(y1 / cell_mm)) + 1
                ):
                    self.grid.setdefault((cell_x, cell_y), []).append(index)
        xs = [point[0] for point in track.points]
        ys = [point[1] for point in track.points]
        span = max(max(xs) - min(xs), max(ys) - min(ys), cell_mm)
        self.max_ring = int(span / cell_mm) + 2
        # F0: indice por longitud de arco para restringir la proyeccion a una
        # ventana de rama sin recorrer los ~5000 segmentos del SVG.
        self.s_bucket_mm = 50.0
        self._s_buckets: Optional[dict[int, list[int]]] = None
        self._s_bucket_count = 0

    def _project_segment(self, index: int, point: tuple[float, float]):
        points = self.track.points
        cumulative = self.track.cumulative
        first = points[index]
        second = points[(index + 1) % self.count]
        vx = second[0] - first[0]
        vy = second[1] - first[1]
        length_sq = vx * vx + vy * vy
        if length_sq == 0.0:
            return None
        ratio = ((point[0] - first[0]) * vx + (point[1] - first[1]) * vy) / length_sq
        ratio = max(0.0, min(1.0, ratio))
        projected = (first[0] + ratio * vx, first[1] + ratio * vy)
        length = math.sqrt(length_sq)
        return Projection(
            distance_mm=distance(point, projected),
            arclength_mm=cumulative[index] + ratio * length,
            point=projected,
            tangent=(vx / length, vy / length),
            segment=index,
        )

    def project(self, point: tuple[float, float]) -> Projection:
        cell_x = int(math.floor(point[0] / self.cell))
        cell_y = int(math.floor(point[1] / self.cell))
        seen: set[int] = set()
        best: Optional[Projection] = None
        for ring in range(0, self.max_ring + 1):
            for gx, gy in self._ring_cells(cell_x, cell_y, ring):
                for index in self.grid.get((gx, gy), ()):
                    if index in seen:
                        continue
                    seen.add(index)
                    candidate = self._project_segment(index, point)
                    if candidate is not None and (
                        best is None or candidate.distance_mm < best.distance_mm
                    ):
                        best = candidate
            if best is not None and best.distance_mm <= ring * self.cell:
                return best
        if best is None:
            return project_point(self.track.points, self.track.cumulative, point)
        return best

    @staticmethod
    def _ring_cells(cx: int, cy: int, ring: int) -> Iterable[tuple[int, int]]:
        if ring == 0:
            yield (cx, cy)
            return
        for offset in range(-ring, ring + 1):
            yield (cx + offset, cy - ring)
            yield (cx + offset, cy + ring)
        for offset in range(-ring + 1, ring):
            yield (cx - ring, cy + offset)
            yield (cx + ring, cy + offset)

    def _ensure_s_index(self) -> None:
        if self._s_buckets is not None:
            return
        bucket = self.s_bucket_mm
        count = max(1, int(math.ceil(self.track.perimeter_mm / bucket)))
        buckets: dict[int, list[int]] = {}
        for index in range(self.count):
            start = self.track.cumulative[index]
            end = start + distance(
                self.track.points[index], self.track.points[(index + 1) % self.count]
            )
            for key in range(int(math.floor(start / bucket)), int(math.floor(end / bucket)) + 1):
                buckets.setdefault(key % count, []).append(index)
        self._s_buckets = buckets
        self._s_bucket_count = count

    def project_in_window(
        self, point: tuple[float, float], low_mm: float, high_mm: float
    ) -> Optional[Projection]:
        """Proyeccion mas cercana dentro de una ventana de longitud de arco.

        Se aceptan los segmentos cuyo intervalo `[s, s+largo]` cruza
        `[low_mm, high_mm]` y se elige el de menor distancia euclidea; el
        arclength reportado se recorta a la ventana. La ventana se interpreta
        en coordenadas sin envolver (puede superar el perimetro: una vuelta
        completa empieza en `start_s` y termina en `start_s + lap_mm`).
        Devuelve `None` si ningun segmento cruza la ventana.
        """
        if high_mm <= low_mm:
            return None
        self._ensure_s_index()
        bucket = self.s_bucket_mm
        perimeter = self.track.perimeter_mm
        center = 0.5 * (low_mm + high_mm)
        best: Optional[Projection] = None
        seen: set[int] = set()
        for key in range(
            int(math.floor(low_mm / bucket)), int(math.floor(high_mm / bucket)) + 1
        ):
            for index in self._s_buckets.get(key % self._s_bucket_count, ()):  # type: ignore[union-attr]
                if index in seen:
                    continue
                seen.add(index)
                first = self.track.points[index]
                second = self.track.points[(index + 1) % self.count]
                length = distance(first, second)
                start = self.track.cumulative[index]
                start += round((center - start) / perimeter) * perimeter
                end = start + length
                # Se acepta el segmento si su intervalo cruza la ventana; el
                # pie perpendicular puede caer fuera y se recorta al borde.
                if end < low_mm - 1e-6 or start > high_mm + 1e-6:
                    continue
                candidate = self._project_segment(index, point)
                if candidate is None:
                    continue
                arclength = candidate.arclength_mm
                arclength += round((center - arclength) / perimeter) * perimeter
                if best is None or candidate.distance_mm < best.distance_mm:
                    best = Projection(
                        distance_mm=candidate.distance_mm,
                        arclength_mm=min(max(arclength, low_mm), high_mm),
                        point=candidate.point,
                        tangent=candidate.tangent,
                        segment=index,
                    )
        return best

    def project_consistent(
        self,
        points: Sequence[tuple[float, float]],
        reference_s: Sequence[float],
        tolerance_mm: float,
    ) -> tuple[list[Projection], dict]:
        """Proyeccion consistente de rama, monotona en longitud de arco.

        `reference_s[i]` es la longitud de arco esperada de la muestra i
        (odometria de la vuelta). En cada muestra se busca el punto mas cercano
        dentro de `reference_s[i] +- tolerance_mm`, con la cota inferior elevada
        al arclength anterior para que la secuencia no retroceda. Esto evita el
        salto a otra rama cuando dos tramos del circuito son fisicamente
        proximos (cruce), pero conserva el sesgo de pose real: al restringir el
        conjunto de candidatos, el residuo es `>=` al de la proyeccion global.
        """
        if len(points) != len(reference_s):
            raise InstrumentError("project_consistent: puntos y referencia difieren")
        results: list[Projection] = []
        fallbacks = 0
        previous: Optional[float] = None
        for point, reference in zip(points, reference_s):
            low = reference - tolerance_mm
            high = reference + tolerance_mm
            if previous is not None:
                low = max(low, previous)
            projection = self.project_in_window(point, low, high)
            if projection is None:
                projection = self.project(point)
                fallbacks += 1
            results.append(projection)
            previous = projection.arclength_mm
        return results, {"fallbacks": fallbacks, "tolerance_mm": tolerance_mm}



def line_arc_length(
    line_down: Sequence[tuple[float, float]],
    rows: dict,
    track: Track,
    projector: "Projector",
) -> tuple[Optional[float], dict]:
    """Longitud de arco de la linea reconstruida sobre la referencia (D10.2).

    La polilinea cruda de `pose + array` no es la linea: el `line_offset` esta
    cuantizado (40 u = 2,34 mm) y el ruido de rumbo se multiplica por el lever
    de 111,6 mm, de modo que cada muestra anade una cuerda lateral que no
    pertenece a la linea. D10.2 mide la linea, no el ruido del sensor. Se
    reutiliza la proyeccion consistente de rama de F0 y se toma el avance de
    longitud de arco entre la primera y la ultima muestra.

    Devuelve `None` si la ventana no es una vuelta completa (tramo parcial):
    en ese caso el llamante conserva la polilinea cruda como diagnostico.
    """
    try:
        reference = reference_arclength(rows, track)
    except InstrumentError as error:
        return None, {"mode": "unavailable", "reason": str(error)}
    tolerance = max(BRANCH_WINDOW_MIN_MM, BRANCH_WINDOW_FRACTION * track.lap_mm)
    projections, stats = projector.project_consistent(
        line_down, reference, tolerance
    )
    if len(projections) < 2:
        return None, {"mode": "unavailable", "reason": "menos de 2 muestras"}
    first = projections[0].arclength_mm
    last = projections[-1].arclength_mm
    return last - first, {
        "mode": "consistent",
        "tolerance_mm": tolerance,
        "fallbacks": stats["fallbacks"],
        "first_s_mm": first,
        "last_s_mm": last,
        "span_mm": last - first,
    }


# ── Metricas ────────────────────────────────────────────────────────────────
def _offset_in_lap(projection, track: Track) -> Optional[float]:
    offset = (projection.arclength_mm - track.start_s_mm) % track.perimeter_mm
    if offset > track.lap_mm:
        return offset if offset - track.lap_mm <= 2.0 * ARRAY_CENTER_MM else -offset
    return offset


def analyze(
    rows: dict,
    track: Track,
    projector: Projector,
    geometry: ArrayGeometry,
    first_curve_mm: float,
    line_frame: bool = False,
    include_points: bool = False,
    start_anchor_offset_mm: float = START_ANCHOR_OFFSET_MM,
    start_anchor_source: str = "default",
    start_frame: str = "legacy",
) -> dict:
    line_robot, clipped, used = reconstruct_line(rows, geometry)
    pose_robot = robot_points(rows)
    if len(line_robot) < 2:
        raise InstrumentError("la linea reconstruida tiene menos de 2 muestras")

    similarity = frame_similarity(track, start_anchor_offset_mm)
    line_down = to_svg_down(line_robot, similarity)
    pose_down = to_svg_down(pose_robot, similarity)

    # D10.2 tiene dos medidas: (a) la longitud **independiente** (pose+lever con
    # theta suavizado, sin SVG), que detecta una reconstruccion larga/corta; y
    # (b) el arco/cobertura sobre el SVG, que valida vuelta completa, monotonia
    # y superposicion. El arco por si solo es tautologico para una vuelta (ver
    # `line_independent_length`); la polilinea cruda queda como diagnostico.
    line_arc_mm, line_arc_stats = line_arc_length(
        line_down, rows, track, projector
    )
    independent = line_independent_length(rows, geometry)
    line_length = polyline_mm(line_robot)
    pose_length = polyline_mm(pose_robot)
    line_effective_mm = line_arc_mm if line_arc_mm is not None else line_length
    scale = track.lap_mm / line_length if line_length > 1.0 else None
    pose_scale = track.lap_mm / pose_length if pose_length > 1.0 else None

    start_down = track.start_point
    end_down = track.end_point
    end_up = (track.end_point[0], -track.end_point[1])
    line_end_pose_frame = distance(line_down[-1], end_down)
    pose_end_error = distance(pose_down[-1], end_down)
    line_start_pose_frame = distance(line_down[0], start_down)

    # F4.3d2/M-2: el array esta ~111,6 mm por delante del eje. Se quita el
    # lever de la muestra real (rumbo del robot en ese punto) para evaluar el
    # END en marco de linea sin el sesgo del arm. El lever es deterministico:
    # quitarlo devuelve el punto del eje, asi que `error_end` de la linea mide
    # el error de pose (que es el input de F4.3e), no la geometria del array.
    lever_start = (
        line_down[0][0] - pose_down[used[0]][0],
        line_down[0][1] - pose_down[used[0]][1],
    )
    lever_end = (
        line_down[-1][0] - pose_down[used[-1]][0],
        line_down[-1][1] - pose_down[used[-1]][1],
    )
    arm_start = math.hypot(*lever_start)
    arm_end = math.hypot(*lever_end)
    line_frame_end = (line_down[-1][0] - lever_end[0], line_down[-1][1] - lever_end[1])
    line_frame_start = (
        line_down[0][0] - lever_start[0],
        line_down[0][1] - lever_start[1],
    )
    error_end_line_frame = distance(line_frame_end, end_down)
    line_frame_start_error = distance(line_frame_start, start_down)

    error_end = error_end_line_frame if line_frame else line_end_pose_frame
    end_frame = "line" if line_frame else "pose"
    heading_tol = _heading_tolerance_deg(track)
    pose_end_error_scaled = (
        distance(
            Similarity(
                scale=pose_scale,
                rotation_rad=similarity.rotation_rad,
                tx=similarity.tx,
                ty=similarity.ty,
            ).apply_up(pose_robot[-1]),
            end_up,
        )
        if pose_scale
        else None
    )

    start_heading = math.degrees(
        math.atan2(-track.start_tangent[1], track.start_tangent[0])
    )
    end_heading = math.degrees(math.atan2(-track.end_tangent[1], track.end_tangent[0]))
    expected_end_theta = _wrap_deg(end_heading - start_heading)
    actual_end_theta = rows["theta_deg"][-1]
    d_theta = _wrap_deg(actual_end_theta - expected_end_theta)
    end_classification = _classify_end(pose_end_error, d_theta, heading_tol)

    line_projections = [projector.project(point) for point in line_down]
    pose_projections = [projector.project(point) for point in pose_down]
    line_residuals = [item.distance_mm for item in line_projections]
    pose_residuals = [item.distance_mm for item in pose_projections]
    line_offsets = [_offset_in_lap(item, track) for item in line_projections]

    if len(track.left_marks) < 3:
        raise InstrumentError("el SVG tiene menos de 3 marcas izquierdas")

    marks = []
    for mark in track.left_marks:
        index = min(
            range(len(line_projections)),
            key=lambda i: abs(
                (line_offsets[i] if line_offsets[i] is not None else -1e9)
                - mark.offset_mm
            ),
        )
        marks.append(
            {
                "id": mark.id,
                "offset_mm": mark.offset_mm,
                "line_point_mm": [line_down[index][0], line_down[index][1]],
                "line_error_mm": distance(line_down[index], mark.midpoint),
                "residual_mm": line_residuals[index],
            }
        )
    first_marks = marks[:3]
    first_marks_ok = all(
        mark["line_error_mm"] <= MAX_FIRST_MARK_MM for mark in first_marks
    )

    sectors = sector_table(track, line_offsets, line_residuals, pose_residuals)

    curve_line = [
        residual
        for offset, residual in zip(line_offsets, line_residuals)
        if offset is not None and 0.0 <= offset <= first_curve_mm
    ]
    curve_pose = [
        residual
        for offset, residual in zip(line_offsets, pose_residuals)
        if offset is not None and 0.0 <= offset <= first_curve_mm
    ]
    first_curve = {
        "limit_mm": first_curve_mm,
        "line_samples": len(curve_line),
        "line_mean_mm": _mean(curve_line),
        "line_max_mm": max(curve_line) if curve_line else None,
        "pose_mean_mm": _mean(curve_pose),
        "pose_max_mm": max(curve_pose) if curve_pose else None,
    }

    line_mean = _mean(line_residuals)
    pose_mean = _mean(pose_residuals)
    checks = {
        "scale": scale is not None and scale <= MAX_SCALE,
        "end_error": error_end <= MAX_END_ERROR_MM,
        "first_marks": first_marks_ok,
    }
    geometry_pass = checks["scale"] and checks["first_marks"]
    payload = {
        "geometry": geometry.as_dict(),
        "start_anchor_offset_mm": float(start_anchor_offset_mm),
        "start_anchor_offset_source": start_anchor_source,
        "start_frame": start_frame,
        "line_samples": len(line_robot),
        "clipped_samples": clipped,
        "line_length_mm": line_length,
        "line_length_ratio": line_length / track.lap_mm if track.lap_mm else None,
        "line_excess_mm": line_length - track.lap_mm,
        "line_arc_length_mm": line_arc_mm,
        "line_arc_length_ratio": (
            line_arc_mm / track.lap_mm if line_arc_mm is not None and track.lap_mm else None
        ),
        "line_arc_excess_mm": (
            line_arc_mm - track.lap_mm if line_arc_mm is not None else None
        ),
        "line_arc_scale": (
            track.lap_mm / line_arc_mm if line_arc_mm is not None and line_arc_mm > 1.0 else None
        ),
        "line_effective_length_mm": line_effective_mm,
        "line_arc": line_arc_stats,
        "line_independent_length_mm": independent["length_mm"],
        "line_independent_ratio": (
            independent["length_mm"] / track.lap_mm if track.lap_mm else None
        ),
        "line_independent_excess_mm": independent["length_mm"] - track.lap_mm,
        "line_independent_window_mm": independent["window_mm"],
        "line_independent_samples": independent["samples"],
        "line_independent_min_mm": independent["min_mm"],
        "line_independent_max_mm": independent["max_mm"],
        "line_independent": independent,
        "scale": scale,
        "scale_max": MAX_SCALE,
        "pose_length_mm": pose_length,
        "pose_scale": pose_scale,
        "end_frame": end_frame,
        "error_end_mm": error_end,
        "error_end_line_mm": error_end_line_frame,
        "error_end_pose_frame_mm": line_end_pose_frame,
        "pose_error_end_mm": pose_end_error,
        "pose_error_end_scaled_mm": pose_end_error_scaled,
        "max_end_error_mm": MAX_END_ERROR_MM,
        "arm_start_mm": arm_start,
        "arm_end_mm": arm_end,
        "line_start_pose_frame_mm": line_start_pose_frame,
        "line_frame_start_mm": line_frame_start_error,
        "end_classification": end_classification,
        "end_pose_down": [line_down[-1][0], line_down[-1][1]],
        "pose_end_down": [pose_down[-1][0], pose_down[-1][1]],
        "end_theta_deg": actual_end_theta,
        "expected_end_theta_deg": expected_end_theta,
        "d_theta_deg": d_theta,
        "marks": marks,
        "first_marks": first_marks,
        "first_mark_max_mm": MAX_FIRST_MARK_MM,
        "first_marks_ok": first_marks_ok,
        "line_residual_mean_mm": line_mean,
        "line_residual_max_mm": max(line_residuals),
        "pose_residual_mean_mm": pose_mean,
        "pose_residual_max_mm": max(pose_residuals),
        "first_curve": first_curve,
        "sectors": sectors,
        "checks": checks,
        "geometry_pass": geometry_pass,
        "d33_pass": all(checks.values()),
    }
    if include_points:
        # F3/E14: polilinea reconstruida en el marco SVG Y-abajo (el mismo que
        # usa el overlay). La consume `track_consistency.py` para el `R_ab`.
        payload["line_points_svg"] = [[x, y] for x, y in line_down]
    return payload


def _mean(values: Sequence[float]) -> Optional[float]:
    if not values:
        return None
    return sum(values) / len(values)


def sector_table(
    track: Track,
    offsets: Sequence[Optional[float]],
    line_residuals: Sequence[float],
    pose_residuals: Sequence[float],
) -> list[dict]:
    boundaries = [0.0] + [mark.offset_mm for mark in track.left_marks] + [track.lap_mm]
    names = ["START"] + [mark.id for mark in track.left_marks] + ["END"]
    sectors = []
    for index in range(len(boundaries) - 1):
        low, high = boundaries[index], boundaries[index + 1]
        line_values: list[float] = []
        pose_values: list[float] = []
        for sample, offset in enumerate(offsets):
            if offset is None or not (low <= offset < high):
                continue
            line_values.append(line_residuals[sample])
            pose_values.append(pose_residuals[sample])
        sectors.append(
            {
                "index": index,
                "from": names[index],
                "to": names[index + 1],
                "start_mm": low,
                "end_mm": high,
                "samples": len(line_values),
                "line_mean_mm": _mean(line_values),
                "line_max_mm": max(line_values) if line_values else None,
                "pose_mean_mm": _mean(pose_values),
                "pose_max_mm": max(pose_values) if pose_values else None,
            }
        )
    return sectors


def fit_array(
    rows: dict,
    track: Track,
    projector: Projector,
    base: dict,
    line_frame: bool = False,
    start_anchor_offset_mm: float = START_ANCHOR_OFFSET_MM,
    start_anchor_source: str = "default",
    start_frame: str = "legacy",
) -> dict:
    """Cross-check de las 4 combinaciones discretas (sin fit continuo).

    Score = |longitud - vuelta| + residuo medio de la linea: dos errores en mm
    con el mismo peso. La longitud es la metrica que separa la signo (el offset
    lateral modifica la curva de la linea); el residuo es el ajuste local.
    """
    results = []
    for concavity in ("center-back", "center-front"):
        for sign in (1, -1):
            geometry = ArrayGeometry(
                concavity=concavity,
                sign=sign,
                center_mm=base["array_center_mm"],
                radius_mm=base["array_radius_mm"],
                half_angle_deg=base["array_half_angle_deg"],
            )
            metrics = analyze(
                rows,
                track,
                projector,
                geometry,
                base["first_curve_mm"],
                line_frame=line_frame,
                start_anchor_offset_mm=start_anchor_offset_mm,
                start_anchor_source=start_anchor_source,
                start_frame=start_frame,
            )
            score = abs(metrics["line_length_mm"] - track.lap_mm) + (
                metrics["line_residual_mean_mm"] or 0.0
            )
            results.append(
                {
                    "concavity": concavity,
                    "sign": sign,
                    "label": geometry.label(),
                    "line_length_mm": metrics["line_length_mm"],
                    "scale": metrics["scale"],
                    "error_end_mm": metrics["error_end_mm"],
                    "error_end_line_mm": metrics["error_end_line_mm"],
                    "error_end_pose_frame_mm": metrics["error_end_pose_frame_mm"],
                    "line_residual_mean_mm": metrics["line_residual_mean_mm"],
                    "pose_residual_mean_mm": metrics["pose_residual_mean_mm"],
                    "first_marks_mm": [
                        mark["line_error_mm"] for mark in metrics["first_marks"]
                    ],
                    "geometry_pass": metrics["geometry_pass"],
                    "d33_pass": metrics["d33_pass"],
                    "score": score,
                }
            )
    results.sort(key=lambda item: item["score"])
    return {"results": results, "winner": results[0]}


# ── Informe ─────────────────────────────────────────────────────────────────
def _fmt(value: Optional[float], digits: int = 1) -> str:
    return "—" if value is None else f"{value:.{digits}f}"


def _fmt_opt(value: Optional[float], digits: int = 4) -> str:
    return "—" if value is None else f"{value:.{digits}f}"


def build_report(
    capture: Capture,
    track: Track,
    metrics: dict,
    fit: Optional[dict],
    path: Path,
    svg_path: Path,
    check_end: bool,
) -> str:
    map_begin = capture.meta["map_begin"]
    dump_begin = capture.meta["dump_begin"]
    capture_meta = capture.meta["capture"]
    geometry = metrics["geometry"]
    checks = metrics["checks"]
    failed = [name for name, ok in checks.items() if not ok]

    lines = [
        "# f43d,line,format=1,tool=reconstruct_track_line,version=1",
        f"# f43d,capture={path},svg={svg_path}",
        "# f43d,source="
        f"commit={capture_meta.get('commit', 'unknown')},"
        f"firmware_md5={capture_meta.get('firmware_md5', 'unknown')},"
        f"log_debug={dump_begin.get('log_debug', 'unknown')},"
        f"dump_dropped={dump_begin.get('dropped', 'unknown')},"
        f"map_valid={map_begin.get('valid', 'unknown')},"
        f"start_distance_mm={map_begin.get('start_distance_mm', 'unknown')},"
        f"end_distance_mm={map_begin.get('end_distance_mm', 'unknown')}",
        "# f43d,geometry="
        f"concavity={geometry['concavity']},sign={geometry['sign']},"
        f"center_mm={geometry['center_mm']:.3f},radius_mm={geometry['radius_mm']:.1f},"
        f"half_angle_deg={geometry['half_angle_deg']:.3f},"
        f"sensors={geometry['sensor_count']},center_index={geometry['center_index']},"
        f"index0={'izquierda' if geometry['sign'] > 0 else 'derecha'}",
        "# f43d,window="
        f"samples={capture.samples},from={capture.first},to={capture.last},"
        f"used={capture.window},"
        f"start_reset={int(capture.reset['detected'])},"
        f"reset_source={capture.reset.get('source', 'none')},"
        f"pre_start_samples={capture.reset['pre_start_samples']},"
        f"pre_start_length_mm={capture.reset['pre_start_length_mm']:.1f},"
        f"end_source={capture.end_source},"
        f"end_match_mm={_fmt(capture.end_match_mm)}",
        "# f43d,svg="
        f"perimeter_mm={track.perimeter_mm:.1f},start_s_mm={track.start_s_mm:.1f},"
        f"end_s_mm={track.end_s_mm:.1f},lap_mm={track.lap_mm:.1f},"
        f"start_heading_deg={math.degrees(math.atan2(-track.start_tangent[1], track.start_tangent[0])):.3f}",
        "# f43d,frame="
        f"frame={metrics['end_frame']},"
        f"start_anchor_offset_mm={metrics.get('start_anchor_offset_mm', START_ANCHOR_OFFSET_MM):.1f},"
        f"start_anchor_offset_source={metrics.get('start_anchor_offset_source', 'default')},"
        f"start_frame={metrics.get('start_frame', 'legacy')},"
        f"arm_start_mm={metrics['arm_start_mm']:.1f},"
        f"arm_end_mm={metrics['arm_end_mm']:.1f},"
        f"line_start_pose_mm={metrics['line_start_pose_frame_mm']:.1f},"
        f"line_frame_start_mm={metrics['line_frame_start_mm']:.1f},"
        f"error_end_line_mm={metrics['error_end_line_mm']:.1f},"
        f"error_end_pose_frame_mm={metrics['error_end_pose_frame_mm']:.1f},"
        f"pose_error_end_mm={metrics['pose_error_end_mm']:.1f},"
        f"line_excess_mm={metrics['line_excess_mm']:.1f},"
        f"end_class={metrics['end_classification'].split(' ')[0]}",
        "# f43d,metrics="
        f"line_length_mm={metrics['line_length_mm']:.1f},"
        f"line_length_pct={_fmt(metrics['line_length_ratio'] * 100.0 if metrics['line_length_ratio'] else None, 2)},"
        f"line_arc_length_mm={_fmt(metrics['line_arc_length_mm'])},"
        f"scale={_fmt_opt(metrics['scale'])},scale_max={MAX_SCALE},"
        f"error_end_mm={metrics['error_end_mm']:.1f},"
        f"end_error_max_mm={MAX_END_ERROR_MM:.1f},"
        f"mark1_mm={metrics['first_marks'][0]['line_error_mm']:.1f},"
        f"mark2_mm={metrics['first_marks'][1]['line_error_mm']:.1f},"
        f"mark3_mm={metrics['first_marks'][2]['line_error_mm']:.1f},"
        f"mark_max_mm={MAX_FIRST_MARK_MM:.1f},"
        f"line_resid_mean_mm={metrics['line_residual_mean_mm']:.1f},"
        f"pose_resid_mean_mm={metrics['pose_residual_mean_mm']:.1f},"
        f"geometry_pass={int(metrics['geometry_pass'])},"
        f"d33_pass={int(metrics['d33_pass'])}",
        "# f43d,arc="
        f"line_arc_length_mm={_fmt(metrics['line_arc_length_mm'])},"
        f"line_arc_length_pct={_fmt(metrics['line_arc_length_ratio'] * 100.0 if metrics['line_arc_length_ratio'] else None, 2)},"
        f"line_arc_scale={_fmt_opt(metrics['line_arc_scale'])},"
        f"tolerance_mm={_fmt(metrics['line_arc'].get('tolerance_mm'))},"
        f"fallbacks={metrics['line_arc'].get('fallbacks', '—')},"
        f"first_s_mm={_fmt(metrics['line_arc'].get('first_s_mm'))},"
        f"last_s_mm={_fmt(metrics['line_arc'].get('last_s_mm'))}",
        "# f43d,independent="
        f"line_independent_length_mm={_fmt(metrics['line_independent_length_mm'])},"
        f"line_independent_pct={_fmt(metrics['line_independent_ratio'] * 100.0 if metrics['line_independent_ratio'] else None, 2)},"
        f"window_mm={_fmt(metrics['line_independent_window_mm'])},"
        f"samples={metrics['line_independent_samples']},"
        f"sensitivity_mm={_fmt(metrics['line_independent_min_mm'])}-{_fmt(metrics['line_independent_max_mm'])},"
        f"spacing_mm={_fmt(metrics['line_independent']['spacing_mm'], 2)}",
        "# f43d,end="
        f"line_pose_mm=({metrics['end_pose_down'][0]:.1f},{metrics['end_pose_down'][1]:.1f}),"
        f"pose_pose_mm=({metrics['pose_end_down'][0]:.1f},{metrics['pose_end_down'][1]:.1f}),"
        f"theta_deg={metrics['end_theta_deg']:.2f},"
        f"theta_expected_deg={metrics['expected_end_theta_deg']:.2f},"
        f"d_theta_deg={metrics['d_theta_deg']:.2f}",
        "=== F4.3d linea reconstruida (D14) ===",
        f"  captura          : {path}",
        f"  geometria        : {geometry['concavity']}, indice 0 "
        f"{'izquierda' if geometry['sign'] > 0 else 'derecha'}, "
        f"L_c {geometry['center_mm']:.1f} mm, R {geometry['radius_mm']:.1f} mm, "
        f"semiangulo {geometry['half_angle_deg']:.2f} deg",
        f"  ventana          : muestras {capture.samples} -> usadas {capture.window} "
        f"[{capture.first}..{capture.last}], reset START "
        f"{'si' if capture.reset['detected'] else 'no'} "
        f"({capture.reset.get('source', 'none')}; "
        f"{capture.reset['pre_start_samples']} pre-START, "
        f"{capture.reset['pre_start_length_mm']:.1f} mm), END por {capture.end_source}",
        f"  muestras fuera   : {metrics['clipped_samples']} (|line_offset| > "
        f"{ARRAY_CLIP_UNITS:.0f})",
        f"  longitud indep.  : {_fmt(metrics['line_independent_length_mm'])} mm "
        f"({_fmt(metrics['line_independent_ratio'] * 100.0 if metrics['line_independent_ratio'] else None, 2)} % "
        f"de la vuelta; exceso {_fmt(metrics['line_independent_excess_mm'], 1)} mm) "
        f"[sin SVG, theta {_fmt(metrics['line_independent_window_mm'], 1)} mm; "
        f"sensibilidad {_fmt(metrics['line_independent_min_mm'], 1)}-"
        f"{_fmt(metrics['line_independent_max_mm'], 1)} mm]",
        f"  cobertura SVG    : {_fmt(metrics['line_arc_length_mm'])} mm "
        f"({_fmt(metrics['line_arc_length_ratio'] * 100.0 if metrics['line_arc_length_ratio'] else None, 2)} % "
        f"de la vuelta {track.lap_mm:.1f} mm; exceso "
        f"{_fmt(metrics['line_arc_excess_mm'], 1)} mm) [arco D10.2; no independiente]",
        f"  longitud polilinea: {metrics['line_length_mm']:.1f} mm "
        f"({_fmt(metrics['line_length_ratio'] * 100.0, 2)} % de la vuelta; exceso "
        f"{metrics['line_excess_mm']:+.1f} mm) [cruda, diagnostico]",
        f"  longitud pose    : {metrics['pose_length_mm']:.1f} mm "
        f"(escala D33 pose {_fmt_opt(metrics['pose_scale'])})",
        f"  escala linea     : {_fmt_opt(metrics['scale'])} "
        f"(limite {MAX_SCALE:.2f}) [cruda]",
        f"  escala arco      : {_fmt_opt(metrics['line_arc_scale'])} [D10.2]",
        f"  marco END        : {metrics['end_frame']} (lever del array fuera; "
        f"arm inicio {metrics['arm_start_mm']:.1f} mm, "
        f"arm fin {metrics['arm_end_mm']:.1f} mm)",
        f"  inicio linea     : {metrics['line_start_pose_frame_mm']:.1f} mm del "
        f"START en marco pose; {metrics['line_frame_start_mm']:.1f} mm en marco linea",
        f"  error END linea  : {metrics['error_end_mm']:.1f} mm "
        f"(limite {MAX_END_ERROR_MM:.0f} mm, marco {metrics['end_frame']})",
        f"  error END bruto  : {metrics['error_end_pose_frame_mm']:.1f} mm "
        f"(marco pose, con arm)",
        f"  error END pose   : {metrics['pose_error_end_mm']:.1f} mm sin escala, "
        f"{_fmt(metrics['pose_error_end_scaled_mm'])} mm con escala D33",
        f"  clasificacion END: {metrics['end_classification']}",
        f"  posicion marcas  : "
        + ", ".join(
            f"{mark['id']} {mark['line_error_mm']:.1f} mm"
            for mark in metrics["first_marks"]
        )
        + f" (limite {MAX_FIRST_MARK_MM:.0f} mm)",
        f"  residuo linea    : media {_fmt(metrics['line_residual_mean_mm'])} mm, "
        f"max {_fmt(metrics['line_residual_max_mm'])} mm",
        f"  residuo pose     : media {_fmt(metrics['pose_residual_mean_mm'])} mm, "
        f"max {_fmt(metrics['pose_residual_max_mm'])} mm",
        f"  primera curva    : <= {metrics['first_curve']['limit_mm']:.0f} mm: "
        f"linea media {_fmt(metrics['first_curve']['line_mean_mm'])} mm "
        f"(max {_fmt(metrics['first_curve']['line_max_mm'])}), "
        f"pose media {_fmt(metrics['first_curve']['pose_mean_mm'])} mm "
        f"(max {_fmt(metrics['first_curve']['pose_max_mm'])})",
    ]
    if check_end:
        heading_tol = _heading_tolerance_deg(track)
        classification = _classify_end(
            metrics["pose_error_end_mm"], metrics["d_theta_deg"], heading_tol
        )
        lines += [
            "=== F4.3d H2 final de vuelta (pose) ===",
            f"  END esperado     : ({track.end_point[0]:.1f},"
            f"{track.end_point[1]:.1f}) mm SVG, theta rel. {expected_label(track)}",
            f"  pose final       : ({metrics['pose_end_down'][0]:.1f},"
            f"{metrics['pose_end_down'][1]:.1f}) mm SVG; theta "
            f"{metrics['end_theta_deg']:+.2f} deg "
            f"(esperado {metrics['expected_end_theta_deg']:+.2f})",
            f"  d_pos            : {metrics['pose_error_end_mm']:.1f} mm "
            f"(limite {MAX_END_ERROR_MM:.0f} mm)",
            f"  d_theta          : {metrics['d_theta_deg']:+.2f} deg "
            f"(limite {heading_tol:.2f} deg)",
            f"  clasificacion    : {classification}",
        ]
    lines.append("")
    lines.append("## Marcas (posicion de la linea en cada marca izquierda)")
    lines.append(
        "id        offset_mm  error_linea_mm  residuo_linea_mm  limite_mm"
    )
    for mark in metrics["marks"]:
        flags = "  <= primeras 3" if mark in metrics["first_marks"] else ""
        limit = f"{MAX_FIRST_MARK_MM:.0f}" if mark in metrics["first_marks"] else "—"
        lines.append(
            f"{mark['id']:9s} {mark['offset_mm']:10.1f} "
            f"{mark['line_error_mm']:14.1f} {mark['residual_mm']:16.1f} "
            f"{limit:>9s}{flags}"
        )
    lines.append("")
    lines.append("## Tabla por sector (residuo a la linea central del SVG)")
    lines.append(
        "sector  desde     hasta     arc_mm        muestras  linea_media  "
        "linea_max  pose_media  pose_max"
    )
    for sector in metrics["sectors"]:
        lines.append(
            f"{sector['index']:6d}  {sector['from']:8s}  {sector['to']:8s}  "
            f"{sector['start_mm']:7.1f}-{sector['end_mm']:7.1f}  "
            f"{sector['samples']:8d}  {_fmt(sector['line_mean_mm']):>11s}  "
            f"{_fmt(sector['line_max_mm']):>9s}  {_fmt(sector['pose_mean_mm']):>10s}  "
            f"{_fmt(sector['pose_max_mm']):>8s}"
        )

    if fit is not None:
        lines.append("")
        lines.append("## Cross-check --fit-array (4 combinaciones discretas)")
        lines.append(
            "combinacion                  longitud_mm  escala  error_end_mm  "
            "residuo_medio_mm  score_mm  geom  D33"
        )
        for item in fit["results"]:
            marker = "  <- fisica" if item["label"] == _physical_label(fit) else ""
            lines.append(
                f"{item['label']:26s}  {item['line_length_mm']:11.1f}  "
                f"{_fmt_opt(item['scale']):>6s}  {item['error_end_mm']:12.1f}  "
                f"{_fmt(item['line_residual_mean_mm']):>16s}  "
                f"{item['score']:8.1f}  "
                f"{'PASS' if item['geometry_pass'] else 'FAIL':4s}  "
                f"{'PASS' if item['d33_pass'] else 'FAIL'}"
                f"{marker}"
            )
        winner = fit["winner"]
        expected = _physical_label(fit)
        lines.append(
            f"ganadora        : {winner['label']} (score {winner['score']:.1f})"
        )
        lines.append(
            f"esperada        : {expected} -> "
            f"{'OK' if winner['label'] == expected else 'NO COINCIDE'}"
        )

    geometry_verdict = "PASS" if metrics["geometry_pass"] else "FAIL"
    verdict = "PASS" if metrics["d33_pass"] else "FAIL"
    lines.append("")
    lines.append(
        f"D33 geometria: {geometry_verdict} (scale + primeras 3 marcas)"
    )
    lines.append(
        f"D33 linea: {verdict} (scale + error_end {metrics['end_frame']} + marcas)"
    )
    if failed:
        lines.append(f"  falla            : {', '.join(failed)}")
        if "end_error" in failed:
            lines.append(
                f"  end_error        : clasificado como "
                f"'{metrics['end_classification']}' "
                "(input de pose/F4.3e, no de la geometria del array)"
            )
    return "\n".join(lines)


def _physical_label(fit: dict) -> str:
    for item in fit["results"]:
        if item["concavity"] == "center-back" and item["sign"] == 1:
            return item["label"]
    return ""


def _heading_tolerance_deg(track: Track) -> float:
    """Error de rumbo que agota el residuo END de D33 sobre la vuelta."""
    if track.lap_mm <= MAX_END_ERROR_MM:
        return 2.65
    return math.degrees(math.asin(MAX_END_ERROR_MM / track.lap_mm))


def _classify_end(d_pos_mm: float, d_theta_deg: float, heading_tol_deg: float) -> str:
    position_ok = d_pos_mm <= MAX_END_ERROR_MM
    heading_ok = abs(d_theta_deg) <= heading_tol_deg
    if position_ok and heading_ok:
        return "cierre OK"
    if heading_ok:
        return "traslacion (tangente OK, posicion mal)"
    if position_ok:
        return "rumbo (posicion OK, tangente mal)"
    return "pose (posicion y tangente mal)"


def expected_label(track: Track) -> str:
    start = math.atan2(-track.start_tangent[1], track.start_tangent[0])
    end = math.atan2(-track.end_tangent[1], track.end_tangent[0])
    return f"{_wrap_deg(math.degrees(end - start)):+.2f} deg"


# ── Self-test ───────────────────────────────────────────────────────────────
STADIUM_STRAIGHT_MM = 800.0
STADIUM_RADIUS_MM = 100.0
STADIUM_START_S_MM = 200.0
STADIUM_END_S_MM = 1800.0
STADIUM_MARKS_S_MM = (300.0, 600.0, 900.0, 1200.0, 1500.0)


def _stadium_point(s_value: float) -> tuple[tuple[float, float], tuple[float, float]]:
    """Punto y tangente (SVG, y-abajo) de un estadio 800x200 con R=100."""
    half = math.pi * STADIUM_RADIUS_MM
    straight = STADIUM_STRAIGHT_MM
    total = 2.0 * straight + 2.0 * half
    s_value %= total
    if s_value < straight:
        return (100.0 + s_value, 0.0), (1.0, 0.0)
    s_value -= straight
    if s_value < half:
        theta = -math.pi / 2.0 + s_value / STADIUM_RADIUS_MM
        return (
            (
                900.0 + STADIUM_RADIUS_MM * math.cos(theta),
                100.0 + STADIUM_RADIUS_MM * math.sin(theta),
            ),
            (-math.sin(theta), math.cos(theta)),
        )
    s_value -= half
    if s_value < straight:
        return (900.0 - s_value, 200.0), (-1.0, 0.0)
    s_value -= straight
    theta = math.pi / 2.0 + s_value / STADIUM_RADIUS_MM
    return (
        (
            100.0 + STADIUM_RADIUS_MM * math.cos(theta),
            100.0 + STADIUM_RADIUS_MM * math.sin(theta),
        ),
        (-math.sin(theta), math.cos(theta)),
    )


def _stadium_mark(s_value: float, distance_mm: float) -> str:
    (px, py), (tx, ty) = _stadium_point(s_value)
    nx, ny = ty, -tx  # normal izquierda en SVG
    return (
        f"M {px:.6f},{py:.6f} "
        f"L {px + distance_mm * nx:.6f},{py + distance_mm * ny:.6f}"
    )


def _selftest_stadium_svg() -> str:
    """Pista ovalada sin esquinas: la linea reconstruida debe seguirla.

    Marcas a 60 mm (segmento de 60 mm desde la linea central; su punto medio
    queda a 30 mm, como en el SVG real). START/END a la derecha.
    """
    parts = [
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1200 600">',
        '<g id="g4902" transform="translate(100,100)">',
        '<path id="Sketch_w0001" d="M 100,0 L 900,0 '
        'A 100,100 0 0 1 900,200 L 100,200 A 100,100 0 0 1 100,0 Z"/>',
        f'<path id="Sketch_w0024" d="{_stadium_mark(STADIUM_START_S_MM, -60.0)}"/>',
        f'<path id="Sketch_w0023" d="{_stadium_mark(STADIUM_END_S_MM, -60.0)}"/>',
    ]
    for index, s_value in enumerate(STADIUM_MARKS_S_MM):
        parts.append(
            f'<path id="Sketch_w{index + 2:04d}" d="{_stadium_mark(s_value, 60.0)}"/>'
        )
    parts.append("</g></svg>")
    return "\n".join(parts)


def _selftest(tmp: Path) -> int:

    failures: list[str] = []
    cases = 0

    def check(name: str, condition: bool, detail: str = "") -> None:
        nonlocal cases
        cases += 1
        if not condition:
            failures.append(f"{name}{(': ' + detail) if detail else ''}")

    # Geometria: indice 0 a la izquierda, centro detras, extremos mas cerca.
    geometry = ArrayGeometry()
    x0, y0 = geometry.sensor_point(-920.0)
    xc, yc = geometry.sensor_point(0.0)
    x23, y23 = geometry.sensor_point(920.0)
    check("geom.left_positive", y0 > 40.0, f"y0={y0:.1f}")
    check("geom.right_negative", y23 < -40.0, f"y23={y23:.1f}")
    check("geom.center_forward", abs(xc - ARRAY_CENTER_MM) < 1e-9, f"xc={xc:.3f}")
    check(
        "geom.edges_closer",
        x0 < xc - 20.0 and x23 < xc - 20.0,
        f"x0={x0:.1f} x23={x23:.1f}",
    )
    check("geom.symmetric", abs(x0 - x23) < 1e-9 and abs(y0 + y23) < 1e-9)
    flipped = ArrayGeometry(sign=-1)
    check("geom.sign_flips", abs(flipped.sensor_point(-920.0)[1] + y0) < 1e-9)
    front = ArrayGeometry(concavity="center-front")
    check("geom.front_edges_farther", front.sensor_point(-920.0)[0] > x0 + 20.0)

    # Fixture A: pose = eje sobre la curva interior; la linea reconstruida
    # debe caer exactamente sobre la linea central del SVG.
    svg_text = _selftest_stadium_svg()
    svg_path = tmp / "track.svg"
    svg_path.write_text(svg_text, encoding="utf-8")
    synthetic_ids = [f"Sketch_w{index:04d}" for index in range(2, 7)]
    track = load_track(svg_path, expected_marks=5, left_mark_ids=synthetic_ids)
    check("svg.lap", abs(track.lap_mm - 1600.0) < 1.0, f"lap={track.lap_mm:.1f}")

    up_points = [(x, -y) for x, y in track.points]
    cumulative = [0.0]
    for index in range(len(up_points)):
        cumulative.append(
            cumulative[-1]
            + distance(up_points[index], up_points[(index + 1) % len(up_points)])
        )
    perimeter = cumulative[-1]

    def point_at(s_value: float) -> tuple[float, float]:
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

    start_heading = math.atan2(-track.start_tangent[1], track.start_tangent[0])
    cos_r, sin_r = math.cos(-start_heading), math.sin(-start_heading)

    def to_robot(body_up: tuple[float, float]) -> tuple[float, float]:
        x = body_up[0] - track.start_point[0]
        y = body_up[1] + track.start_point[1]
        return (cos_r * x - sin_r * y, sin_r * x + cos_r * y)

    rows = {"x": [], "y": [], "theta_deg": [], "line_offset": []}
    sample_count = int(round(track.lap_mm / 10.0))
    previous_theta = None
    for step in range(sample_count + 1):
        s_value = track.start_s_mm + step * 10.0
        line_point = point_at(s_value)
        next_point = point_at(s_value + 1.0)
        heading = math.atan2(
            next_point[1] - line_point[1], next_point[0] - line_point[0]
        )
        axle = (
            line_point[0] - ARRAY_CENTER_MM * math.cos(heading),
            line_point[1] - ARRAY_CENTER_MM * math.sin(heading),
        )
        robot = to_robot(axle)
        rows["x"].append(robot[0])
        rows["y"].append(robot[1])
        # El log real trae `angle` desenvuelto (`smooth_theta_deg` lo exige);
        # envolverlo aqui metia un salto artificial de 360 grados que una
        # ventana de 48 mm disimulaba pero la ventana fija de 3 x lever (334,8)
        # convertia en una rampa de 33 muestras.
        theta = math.degrees(heading - start_heading)
        if previous_theta is not None:
            while theta - previous_theta > 180.0:
                theta -= 360.0
            while theta - previous_theta < -180.0:
                theta += 360.0
        previous_theta = theta
        rows["theta_deg"].append(theta)
        rows["line_offset"].append(0.0)

    csv_path = tmp / "synthetic.csv"
    end_index = len(rows["x"]) - 1
    header = "# map,begin,format=1,version=1,valid=1,finalize=1,samples=1,"
    header += "start_distance_mm=0,end_distance_mm=1600,"
    header += (
        f"end_x_mm={rows['x'][end_index]:.6f},end_y_mm={rows['y'][end_index]:.6f},"
        f"end_theta_rad={math.radians(rows['theta_deg'][end_index]):.9f},"
        "wheel_scale_centi=7000,wheel_separation_centi=12579"
    )
    body = ["# capture,commit=synthetic,firmware_md5=fixture"]
    body.append(header)
    body.append("t,pos_x,pos_y,angle,linear_speed,angular_speed,line_offset,slip")
    for index in range(len(rows["x"])):
        body.append(
            f"{index},{rows['x'][index]:.6f},{rows['y'][index]:.6f},"
            f"{rows['theta_deg'][index]:.6f},500,0,{rows['line_offset'][index]},0"
        )
    csv_path.write_text("\n".join(body) + "\n", encoding="utf-8")

    # F1 line_loop_2000: el bloque de control (1 kHz en ventanas) puede tener
    # mas filas que el de odometria a 5 mm. `load_capture` debe quedarse con el
    # bloque de odometria (pose), no con el mas largo del volcado. Si `parse`
    # vuelve a crear un dataset para control y se selecciona por longitud, este
    # caso falla (InstrumentError por falta de pos_x/pos_y/angle o filas de mas).
    control_longer = tmp / "control-longer.csv"
    control_header = (
        "t,target_linear_speed,ideal_linear_speed,measured_linear_speed,"
        "ideal_angular_speed,measured_angular_speed,line_offset,battery_voltage"
    )
    control_rows = [
        f"{index},2000,1000,0.0,0.0,0.0,0,12.5" for index in range(50)
    ]
    odometry_rows = [
        f"{index},{index * 5.0},0.0,0.0,500,0,0,0" for index in range(5)
    ]
    control_longer.write_text(
        "\n".join(
            [
                "# capture,commit=fixture,firmware_md5=fixture",
                control_header,
                *control_rows,
                "t,pos_x,pos_y,angle,linear_speed,angular_speed,line_offset,slip",
                *odometry_rows,
                "# dump,end,format=1",
            ]
        )
        + "\n",
        encoding="utf-8",
    )
    try:
        control_data, _ = load_capture(control_longer)
        check(
            "capture.control_not_selected",
            len(control_data["t"]) == len(odometry_rows)
            and all(field in control_data for field in ("pos_x", "pos_y", "angle")),
            f"filas={len(control_data['t'])} esperadas={len(odometry_rows)}",
        )
    except InstrumentError as error:
        check("capture.control_not_selected", False, str(error))

    try:
        data, meta = load_capture(csv_path)
        capture_a = prepare_capture(data, meta)
    except InstrumentError as error:
        failures.append(f"fixture.a: {error}")
        return _selftest_finish(cases, failures)

    check("reset.none_without_prestart", not capture_a.reset["detected"])
    check("end.source", capture_a.end_source == "map_end_pose", capture_a.end_source)
    check(
        "end.match",
        capture_a.end_match_mm is not None and capture_a.end_match_mm < 1.0,
        f"{capture_a.end_match_mm}",
    )

    rows_window = window(capture_a)
    projector = Projector(track)
    metrics = analyze(
        rows_window,
        track,
        projector,
        ArrayGeometry(),
        2000.0,
        start_anchor_offset_mm=0.0,
    )

    # Independencia real del SVG: el unico dato del SVG que entraba en L_indep
    # era `lap_mm` (ventana = 3 % de la vuelta). Se perturba 1.600 -> 1.797 mm
    # (equivalente a 9.600 -> 10.781 mm en la pista nueva): L_indep debe ser
    # **identica**, no solo quedar dentro de tolerancia.
    perturbed_track = Track(**{**track.__dict__, "lap_mm": track.lap_mm * 1.123})
    perturbed_metrics = analyze(
        rows_window,
        perturbed_track,
        Projector(perturbed_track),
        ArrayGeometry(),
        2000.0,
        start_anchor_offset_mm=0.0,
    )
    check(
        "line.independent_ignores_svg",
        perturbed_metrics["line_independent_length_mm"]
        == metrics["line_independent_length_mm"],
        f"{perturbed_metrics['line_independent_length_mm']:.9f} vs "
        f"{metrics['line_independent_length_mm']:.9f}",
    )
    check(
        "line.length",
        abs(metrics["line_length_mm"] - track.lap_mm) < 5.0,
        f"{metrics['line_length_mm']:.1f} vs {track.lap_mm:.1f}",
    )
    check(
        "line.arc_length",
        metrics["line_arc_length_mm"] is not None
        and abs(metrics["line_arc_length_mm"] - track.lap_mm) < 5.0,
        f"{metrics['line_arc_length_mm']} vs {track.lap_mm:.1f}",
    )
    check(
        "line.scale",
        metrics["scale"] is not None and 0.995 <= metrics["scale"] <= 1.005,
        f"{metrics['scale']}",
    )
    check(
        "line.end",
        metrics["error_end_mm"] <= 5.0,
        f"{metrics['error_end_mm']:.1f}",
    )
    line_first = to_svg_down(
        reconstruct_line(rows_window, ArrayGeometry())[0][:1],
        frame_similarity(track, 0.0),
    )[0]
    pose_first = to_svg_down(
        robot_points(rows_window)[:1], frame_similarity(track, 0.0)
    )[0]
    check(
        "line.starts_at_start",
        distance(line_first, track.start_point) < 1.0,
        f"{distance(line_first, track.start_point):.1f}",
    )
    check(
        "line.arm",
        abs(distance(pose_first, line_first) - ARRAY_CENTER_MM) < 1.0,
        f"{distance(pose_first, line_first):.1f}",
    )
    offset_frame = frame_similarity(track, START_ANCHOR_OFFSET_MM)
    origin_default = to_svg_down([(0.0, 0.0)], offset_frame)[0]
    tangent = track.start_tangent
    expected_origin = (
        track.start_point[0] - START_ANCHOR_OFFSET_MM * tangent[0],
        track.start_point[1] - START_ANCHOR_OFFSET_MM * tangent[1],
    )
    check(
        "frame.offset_default",
        distance(origin_default, expected_origin) < 1e-6,
        f"{origin_default} vs {expected_origin}",
    )
    zero_origin = to_svg_down([(0.0, 0.0)], frame_similarity(track, 0.0))[0]
    check(
        "frame.offset_zero",
        distance(zero_origin, track.start_point) < 1e-6,
        f"{zero_origin}",
    )
    default_metrics = analyze(
        rows_window, track, projector, ArrayGeometry(), 2000.0
    )
    check(
        "frame.offset_analyze_default",
        abs(default_metrics["start_anchor_offset_mm"] - START_ANCHOR_OFFSET_MM) < 1e-9,
        str(default_metrics.get("start_anchor_offset_mm")),
    )
    default_line_first = to_svg_down(
        reconstruct_line(rows_window, ArrayGeometry())[0][:1],
        frame_similarity(track, START_ANCHOR_OFFSET_MM),
    )[0]
    expected_line_first = (
        line_first[0] - START_ANCHOR_OFFSET_MM * tangent[0],
        line_first[1] - START_ANCHOR_OFFSET_MM * tangent[1],
    )
    check(
        "frame.offset_shifts_both",
        distance(default_line_first, expected_line_first) < 1e-6
        and abs(default_metrics["scale"] - metrics["scale"]) < 1e-9
        and abs(default_metrics["d_theta_deg"] - metrics["d_theta_deg"]) < 1e-9
        and default_metrics["pose_error_end_mm"]
        != metrics["pose_error_end_mm"],
        f"line={default_line_first} pose_end={default_metrics['pose_error_end_mm']:.1f}",
    )
    # D21: resolucion de offset por metadatos sin doble correccion.
    legacy_meta = {
        "map_begin": {
            "format": "1",
            "start_x_mm": "0",
            "start_y_mm": "0",
            "start_distance_mm": "0",
        }
    }
    new_meta = {
        "map_begin": {
            "format": "1",
            "frame": "start_mark",
            "start_x_mm": "-47.00",
            "start_y_mm": "0.00",
            "start_theta_deg": "0.00",
        }
    }
    check(
        "d21.legacy_offset_47",
        resolve_start_anchor_offset(legacy_meta) == (START_ANCHOR_OFFSET_MM, "legacy_default")
        and resolve_start_anchor_offset({})[0] == START_ANCHOR_OFFSET_MM,
        str(resolve_start_anchor_offset(legacy_meta)),
    )
    new_offset, new_source = resolve_start_anchor_offset(new_meta)
    check(
        "d21.new_frame_offset_0",
        new_offset == 0.0 and new_source == "metadata:frame=start_mark",
        f"{new_offset} {new_source}",
    )
    pose_meta = {"map_begin": {"format": "1", "start_x_mm": "-47.00", "start_y_mm": "0.00"}}
    check(
        "d21.new_start_pose_offset_0",
        resolve_start_anchor_offset(pose_meta) == (0.0, "metadata:start_pose=-47"),
        str(resolve_start_anchor_offset(pose_meta)),
    )
    check(
        "d21.explicit_override",
        resolve_start_anchor_offset(new_meta, explicit_mm=12.5) == (12.5, "flag:start_anchor_offset_mm")
        and resolve_start_anchor_offset(legacy_meta, disabled=True)
        == (0.0, "flag:no_start_anchor_offset"),
        "override explicito no respeta metadatos",
    )
    check(
        "d21.metadata_start_frame",
        metadata_start_frame(new_meta) == "start_mark"
        and metadata_start_frame(legacy_meta) == "legacy",
        f"{metadata_start_frame(new_meta)} {metadata_start_frame(legacy_meta)}",
    )
    new_metrics = analyze(
        rows_window,
        track,
        projector,
        ArrayGeometry(),
        2000.0,
        start_anchor_offset_mm=new_offset,
        start_anchor_source=new_source,
        start_frame=metadata_start_frame(new_meta),
    )
    check(
        "d21.metrics_propagate_frame",
        new_metrics["start_anchor_offset_mm"] == 0.0
        and new_metrics["start_anchor_offset_source"] == "metadata:frame=start_mark"
        and new_metrics["start_frame"] == "start_mark",
        str(
            new_metrics.get("start_anchor_offset_mm"),
            ) + " " + str(new_metrics.get("start_anchor_offset_source")),
    )
    check(
        "line.marks",
        all(
            abs(mark["line_error_mm"] - MARK_NOMINAL_MM / 2.0) <= 5.0
            for mark in metrics["first_marks"]
        ),
        str([round(mark["line_error_mm"], 1) for mark in metrics["first_marks"]]),
    )
    check(
        "line.residual",
        metrics["line_residual_max_mm"] <= 3.0,
        f"{metrics['line_residual_max_mm']:.1f}",
    )
    check(
        "line.not_restored",
        abs(metrics["end_theta_deg"] - metrics["expected_end_theta_deg"]) <= 2.0,
        f"{metrics['d_theta_deg']:.2f}",
    )
    check(
        "line.first_curve_samples",
        metrics["first_curve"]["line_samples"] > 10,
        str(metrics["first_curve"]["line_samples"]),
    )
    check(
        "line.first_curve",
        metrics["first_curve"]["line_max_mm"] <= 3.0,
        f"{metrics['first_curve']['line_max_mm']}",
    )

    # D10.2: la polilinea cruda se infla con la cuantizacion/ruido lateral; el
    # arco sobre la referencia no. Se inyecta un offset alternante de +-40 u
    # (2,34 mm), del orden del ruido real, y se comprueba que el arco sigue en
    # la vuelta mientras la polilinea cruda se separa.
    rows_jitter = dict(rows_window)
    rows_jitter["line_offset"] = [
        40.0 if index % 2 == 0 else -40.0
        for index in range(len(rows_window["line_offset"]))
    ]
    jitter_metrics = analyze(
        rows_jitter,
        track,
        projector,
        ArrayGeometry(),
        2000.0,
        start_anchor_offset_mm=0.0,
    )
    check(
        "line.jitter_polyline_inflated",
        jitter_metrics["line_length_mm"] > track.lap_mm + 100.0,
        f"{jitter_metrics['line_length_mm']:.1f} vs {track.lap_mm:.1f}",
    )
    check(
        "line.jitter_arc_stable",
        jitter_metrics["line_arc_length_mm"] is not None
        and abs(jitter_metrics["line_arc_length_mm"] - track.lap_mm) < 5.0,
        f"{jitter_metrics['line_arc_length_mm']} vs {track.lap_mm:.1f}",
    )

    # D10.2 no circular: una reconstruccion con cobertura ~100 % pero longitud
    # mala debe FALLAR. Se anade a la pose una ondulacion lateral de 800 mm de
    # longitud de onda; `reference_arclength` reparte la odometria sobre la
    # vuelta, asi que el arco sigue ~lap (cobertura tautologica), mientras la
    # longitud independiente (pose+lever) crece >2 %.
    s_bad = pose_path_lengths(rows_window)
    rows_wrong = dict(rows_window)
    rows_wrong["y"] = [
        rows_window["y"][index]
        + 120.0 * math.sin(2.0 * math.pi * s_bad[index] / 800.0)
        for index in range(len(rows_window["y"]))
    ]
    wrong_metrics = analyze(
        rows_wrong,
        track,
        projector,
        ArrayGeometry(),
        2000.0,
        start_anchor_offset_mm=0.0,
    )
    wrong_checks, _, _ = d10_2_checks(wrong_metrics, track.lap_mm, 0.02)
    wrong_ok = all(wrong_checks.values())
    check(
        "line.d10_coverage_tautological",
        wrong_metrics["line_arc_length_ratio"] is not None
        and abs(wrong_metrics["line_arc_length_ratio"] - 1.0) < 0.02,
        f"{wrong_metrics['line_arc_length_ratio']}",
    )
    check(
        "line.d10_circular_fails",
        not wrong_ok and not wrong_checks["independent_length"],
        f"indep={wrong_metrics['line_independent_length_mm']:.1f}",
    )
    # El fixture sintetico mide 1.600 mm (1/6 de la pista real), asi que una
    # ventana fija de 3 x lever (334,8 mm) cubre el 21 % de la vuelta y sesga
    # la medida; no es el caso de uso del contrato (pista de 10.281 mm). El
    # caso "bueno" geometrico se valida en `tools/f0b_host_test.sh` con el
    # volcado real. Aqui se valida el assert puro con metricas ya en rango.
    good_fixture = {
        "line_independent_length_mm": track.lap_mm,
        "line_arc_length_mm": track.lap_mm,
        "line_arc_length_ratio": 1.0,
        "line_residual_mean_mm": 10.0,
        "line_arc": {"fallbacks": 0},
    }
    good_checks, _, _ = d10_2_checks(good_fixture, track.lap_mm, 0.02)
    check("line.d10_good_passes", all(good_checks.values()), str(good_checks))

    # F4.3d2/M-2/M-3: marco de linea. En la fixture A la linea esta sobre el
    # SVG y el eje detras; quitar el lever devuelve el eje, asi que el
    # error_end de linea coincide con el de pose y el arm no entra.
    frame_metrics = analyze(
        rows_window,
        track,
        projector,
        ArrayGeometry(),
        2000.0,
        line_frame=True,
        start_anchor_offset_mm=0.0,
    )
    check("frame.mode", frame_metrics["end_frame"] == "line", frame_metrics["end_frame"])
    check(
        "frame.arm",
        abs(frame_metrics["arm_end_mm"] - ARRAY_CENTER_MM) < 1.0,
        f"{frame_metrics['arm_end_mm']:.1f}",
    )
    check(
        "frame.error_end_equals_pose",
        abs(frame_metrics["error_end_mm"] - frame_metrics["pose_error_end_mm"]) < 1e-6,
        f"{frame_metrics['error_end_mm']:.3f} vs "
        f"{frame_metrics['pose_error_end_mm']:.3f}",
    )
    check(
        "frame.line_start_offset",
        abs(frame_metrics["line_start_pose_frame_mm"]) < 1.0,
        f"{frame_metrics['line_start_pose_frame_mm']:.1f}",
    )
    check(
        "checks.no_line_better_than_pose",
        "line_better_than_pose" not in metrics["checks"],
        str(sorted(metrics["checks"])),
    )
    check(
        "checks.geometry_pass",
        metrics["geometry_pass"],
        str(metrics["checks"]),
    )

    # Fixture B: reset de START (pre-START de 240 mm y salto a ~0).
    csv_reset = tmp / "reset.csv"
    body = [
        "# capture,commit=synthetic,firmware_md5=fixture",
        "t,pos_x,pos_y,angle,linear_speed,angular_speed,line_offset,slip",
    ]
    index = 0
    for step in range(25):
        body.append(f"{index},{step * 10.0:.6f},0.0,0.0,400,0,0,0")
        index += 1
    for step in range(3):
        body.append(f"{index},{step * 10.0:.6f},0.0,0.0,400,0,0,0")
        index += 1
    csv_reset.write_text("\n".join(body) + "\n", encoding="utf-8")
    try:
        data_b, meta_b = load_capture(csv_reset)
        capture_b = prepare_capture(data_b, meta_b)
    except InstrumentError as error:
        failures.append(f"fixture.b: {error}")
        return _selftest_finish(cases, failures)
    check("reset.detected", capture_b.reset["detected"])
    check("reset.index", capture_b.first == 25, f"first={capture_b.first}")
    check(
        "reset.pre_start",
        abs(capture_b.reset["pre_start_length_mm"] - 240.0) < 1.0,
        f"{capture_b.reset['pre_start_length_mm']:.1f}",
    )
    check("reset.end_log", capture_b.end_source == "log_end", capture_b.end_source)
    check(
        "reset.source_pose_jump",
        capture_b.reset["source"] == "pose_jump",
        capture_b.reset["source"],
    )

    # Fixture C (M-4): sin salto de pose, pero con `start_distance_mm` y
    # `left_mm/right_mm`. El fallback por distancia debe recortar donde el
    # encoder alcanza la distancia de START.
    csv_distance = tmp / "distance.csv"
    body = [
        "# capture,commit=synthetic,firmware_md5=fixture",
        "# map,begin,format=1,version=1,valid=0,start_distance_mm=100,end_distance_mm=999",
        "t,left_mm,right_mm,pos_x,pos_y,angle,linear_speed,angular_speed,line_offset,slip",
    ]
    for index in range(30):
        distance_mm = index * 5.0
        body.append(
            f"{index},{distance_mm:.1f},{distance_mm:.1f},0.0,0.0,0.0,400,0,0,0"
        )
    csv_distance.write_text("\n".join(body) + "\n", encoding="utf-8")
    try:
        data_c, meta_c = load_capture(csv_distance)
        capture_c = prepare_capture(data_c, meta_c)
    except InstrumentError as error:
        failures.append(f"fixture.c: {error}")
        return _selftest_finish(cases, failures)
    check("reset.distance_detected", capture_c.reset["detected"])
    check("reset.distance_index", capture_c.first == 20, f"first={capture_c.first}")
    check(
        "reset.distance_source",
        capture_c.reset["source"] == "start_distance",
        capture_c.reset["source"],
    )

    # Fixture D (L-2): una vuelta cerrada vuelve cerca del origen al final; el
    # salto tardio no puede recortar la vuelta (busqueda limitada al principio).
    csv_late = tmp / "late.csv"
    body = [
        "# capture,commit=synthetic,firmware_md5=fixture",
        "t,pos_x,pos_y,angle,linear_speed,angular_speed,line_offset,slip",
    ]
    for index in range(120):
        x = min(index * 10.0, 200.0) if index < 100 else 0.0
        body.append(f"{index},{x:.1f},0.0,0.0,400,0,0,0")
    csv_late.write_text("\n".join(body) + "\n", encoding="utf-8")
    try:
        data_d, meta_d = load_capture(csv_late)
        capture_d = prepare_capture(data_d, meta_d)
    except InstrumentError as error:
        failures.append(f"fixture.d: {error}")
        return _selftest_finish(cases, failures)
    check(
        "reset.no_late_false_positive",
        not capture_d.reset["detected"],
        str(capture_d.reset),
    )
    check("reset.late_first_zero", capture_d.first == 0, f"first={capture_d.first}")

    # F0: proyeccion consistente de rama en un cruce fisico (lemniscata). La
    # rama de ida y la de vuelta pasan por el origen; una consulta desplazada
    # normal a la rama de ida cae sobre la rama de vuelta. La proyeccion global
    # salta de rama; la consistente, anclada a la longitud de arco, no.
    crossing_count = 2000
    crossing_points: list[tuple[float, float]] = []
    for step in range(crossing_count):
        angle = 2.0 * math.pi * step / crossing_count
        crossing_points.append(
            (1000.0 * math.cos(angle), 600.0 * math.sin(angle) * math.cos(angle))
        )
    crossing_cumulative = [0.0]
    for step in range(len(crossing_points)):
        crossing_cumulative.append(
            crossing_cumulative[-1]
            + distance(
                crossing_points[step],
                crossing_points[(step + 1) % len(crossing_points)],
            )
        )
    crossing_track = Track(
        points=crossing_points,
        cumulative=crossing_cumulative,
        perimeter_mm=crossing_cumulative[-1],
        start_s_mm=0.0,
        end_s_mm=crossing_cumulative[-1],
        lap_mm=crossing_cumulative[-1],
        start_point=crossing_points[0],
        start_tangent=(0.0, 1.0),
        end_point=crossing_points[0],
        end_tangent=(0.0, 1.0),
        marks=[],
        left_marks=[],
        right_marks=[],
        out_of_lap=[],
        expected_marks=0,
    )
    crossing_projector = Projector(crossing_track)
    query_points: list[tuple[float, float]] = []
    query_reference: list[float] = []
    for step in range(181):
        angle = 0.35 * math.pi + step * (0.30 * math.pi) / 180.0
        index = int(round(angle / (2.0 * math.pi) * crossing_count)) % crossing_count
        x, y = crossing_points[index]
        nxt = crossing_points[(index + 2) % crossing_count]
        dx, dy = nxt[0] - x, nxt[1] - y
        length = math.hypot(dx, dy)
        query_points.append((x - 20.0 * dy / length, y + 20.0 * dx / length))
        query_reference.append(crossing_cumulative[index])
    legacy = [crossing_projector.project(point) for point in query_points]
    consistent, consistent_stats = crossing_projector.project_consistent(
        query_points, query_reference, 80.0
    )
    legacy_jumps = sum(
        1
        for i in range(1, len(legacy))
        if abs(legacy[i].arclength_mm - legacy[i - 1].arclength_mm)
        > 0.25 * crossing_track.perimeter_mm
    )
    consistent_jumps = sum(
        1
        for i in range(1, len(consistent))
        if abs(consistent[i].arclength_mm - consistent[i - 1].arclength_mm)
        > 0.25 * crossing_track.perimeter_mm
    )
    check(
        "branch.legacy_jumps",
        legacy_jumps >= 1,
        f"legacy_jumps={legacy_jumps}",
    )
    check(
        "branch.consistent_no_jump",
        consistent_jumps == 0,
        f"consistent_jumps={consistent_jumps}",
    )
    check(
        "branch.consistent_monotonic",
        all(
            consistent[i].arclength_mm >= consistent[i - 1].arclength_mm - 1e-9
            for i in range(1, len(consistent))
        ),
    )
    check(
        "branch.consistent_no_fallback",
        consistent_stats["fallbacks"] == 0,
        str(consistent_stats),
    )
    check(
        "branch.consistent_within_window",
        all(
            abs(item.arclength_mm - reference) <= 80.0 + 1e-6
            for item, reference in zip(consistent, query_reference)
        ),
    )
    check(
        "branch.consistent_not_closer",
        all(
            item.distance_mm >= legacy_item.distance_mm - 1e-9
            for item, legacy_item in zip(consistent, legacy)
        ),
    )

    # F0: L1 en mm, clip y mascara de exclusion (ventana de cruce).
    l1 = l1_summary(
        [0.0, 80.0, -80.0, 920.0, 1000.0, 40.0],
        valid=[True, True, True, True, True, False],
    )
    check("l1.clipped", l1["clipped"] == 1, str(l1))
    check("l1.excluded", l1["excluded"] == 1, str(l1))
    check("l1.samples", l1["samples"] == 4, str(l1))
    expected_rms = math.sqrt((0.0 + 80.0**2 + 80.0**2 + 920.0**2) / 4.0) * OFFSET_MM_PER_UNIT
    check(
        "l1.e_rms_mm",
        l1["e_rms_mm"] is not None and abs(l1["e_rms_mm"] - expected_rms) < 1e-9,
        f"{l1['e_rms_mm']} vs {expected_rms}",
    )

    fit = fit_array(
        rows_window,
        track,
        projector,
        {
            "array_center_mm": ARRAY_CENTER_MM,
            "array_radius_mm": ARRAY_RADIUS_MM,
            "array_half_angle_deg": ARRAY_HALF_ANGLE_DEG,
            "first_curve_mm": 2000.0,
        },
        line_frame=True,
        start_anchor_offset_mm=0.0,
    )
    check(
        "fit.a_winners",
        fit["winner"]["label"] in (
            "center-back/indice0-izquierda",
            "center-front/indice0-izquierda",
        ),
        fit["winner"]["label"],
    )
    return _selftest_finish(cases, failures)


def _selftest_finish(cases: int, failures: list[str]) -> int:
    if failures:
        print(f"F4.3d line self-test: FAIL ({cases - len(failures)}/{cases})")
        for failure in failures:
            print(f"  FAIL {failure}")
        return 1
    print(f"F4.3d line self-test: PASS ({cases}/{cases})")
    return 0


# ── CLI ─────────────────────────────────────────────────────────────────────
def _parse_args(argv: Optional[Sequence[str]]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Reconstruye la linea de la pista desde pose+line_offset (D14)."
    )
    parser.add_argument("capture", nargs="?", help="CSV/volcado de la captura")
    parser.add_argument(
        "--svg", type=Path, default=DEFAULT_SVG, help="SVG de la pista"
    )
    parser.add_argument("--out", type=Path, help="prefijo de salida (.txt/.json)")
    parser.add_argument(
        "--fit-array",
        action="store_true",
        help="cross-check de las 4 combinaciones concavidad/signo",
    )
    parser.add_argument(
        "--check-end",
        action="store_true",
        help="diagnostico H2: posicion y tangente al final de la vuelta",
    )
    parser.add_argument(
        "--line-frame",
        action="store_true",
        help=(
            "F4.3d2/M-2: evalua error_end tras quitar el lever del array "
            "(arm fuera); reporta el marco de pose aparte"
        ),
    )
    anchor_group = parser.add_mutually_exclusive_group()
    anchor_group.add_argument(
        "--start-anchor-offset-mm",
        type=float,
        default=None,
        help=(
            "offset de anclaje robot->SVG (mm): distancia longitudinal sensor "
            "de marcas-eje (47 mm; el eje queda detras de la marca detectada), "
            "anclado hacia atras desde START a lo largo de su tangente; afecta "
            "a pose y linea por igual sin cambiar odometria/RTMAP crudos "
            f"(defecto auto: 0 si # map,begin frame=start_mark/start_x=-47; "
            f"{START_ANCHOR_OFFSET_MM:.1f} en capturas antiguas)"
        ),
    )
    anchor_group.add_argument(
        "--no-start-anchor-offset",
        action="store_true",
        help="desactiva el offset de anclaje START (equivalente a offset 0)",
    )
    parser.add_argument(
        "--array-concavity",
        choices=("center-back", "center-front"),
        default="center-back",
    )
    parser.add_argument("--array-sign", type=int, choices=(1, -1), default=1)
    parser.add_argument(
        "--array-center-mm", type=float, default=ARRAY_CENTER_MM
    )
    parser.add_argument("--array-radius-mm", type=float, default=ARRAY_RADIUS_MM)
    parser.add_argument(
        "--array-half-angle-deg", type=float, default=ARRAY_HALF_ANGLE_DEG
    )
    parser.add_argument(
        "--first-curve-mm", type=float, default=FIRST_CURVE_MM
    )
    parser.add_argument(
        "--json", action="store_true", help="escribe tambien <out>.json"
    )
    parser.add_argument(
        "--line-points",
        action="store_true",
        help=(
            "F3: incluye la polilinea reconstruida en el marco SVG "
            "(JSON y, con --out, <out>-line.csv) para el R_ab"
        ),
    )
    parser.add_argument(
        "--assert-d33",
        action="store_true",
        help="sale distinto de 0 si no se cumple D33 sobre la linea",
    )
    parser.add_argument(
        "--assert-geometry",
        action="store_true",
        help="sale distinto de 0 si falla la geometria D33 (scale + 3 marcas)",
    )
    parser.add_argument(
        "--assert-line-mm",
        type=float,
        help="D10.2: longitud de arco de la linea reconstruida esperada (mm)",
    )
    parser.add_argument(
        "--assert-line-tol",
        type=float,
        default=0.02,
        help="D10.2: tolerancia relativa de --assert-line-mm (defecto 0,02)",
    )
    parser.add_argument(
        "--self-test", action="store_true", help="self-test con fixtures sinteticas"
    )
    return parser.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = _parse_args(argv)

    if args.self_test:
        import tempfile

        with tempfile.TemporaryDirectory(prefix="f43d-line-") as folder:
            return _selftest(Path(folder))

    if not args.capture:
        print("falta la captura (o --self-test)", file=sys.stderr)
        return 2

    try:
        track = load_track(args.svg)
    except CompareError as error:
        print(f"F4.3d linea: FAIL ({error})", file=sys.stderr)
        return 2

    try:
        data, meta = load_capture(Path(args.capture))
        capture = prepare_capture(data, meta)
        rows = window(capture)
        anchor_offset, anchor_source = resolve_start_anchor_offset(
            meta,
            explicit_mm=args.start_anchor_offset_mm,
            disabled=args.no_start_anchor_offset,
        )
        start_frame = metadata_start_frame(meta)
        geometry = ArrayGeometry(
            concavity=args.array_concavity,
            sign=args.array_sign,
            center_mm=args.array_center_mm,
            radius_mm=args.array_radius_mm,
            half_angle_deg=args.array_half_angle_deg,
        )
        projector = Projector(track)
        metrics = analyze(
            rows,
            track,
            projector,
            geometry,
            args.first_curve_mm,
            line_frame=args.line_frame,
            include_points=args.line_points,
            start_anchor_offset_mm=anchor_offset,
            start_anchor_source=anchor_source,
            start_frame=start_frame,
        )
        fit = None
        if args.fit_array:
            fit = fit_array(
                rows,
                track,
                projector,
                {
                    "array_center_mm": args.array_center_mm,
                    "array_radius_mm": args.array_radius_mm,
                    "array_half_angle_deg": args.array_half_angle_deg,
                    "first_curve_mm": args.first_curve_mm,
                },
                line_frame=args.line_frame,
                start_anchor_offset_mm=anchor_offset,
                start_anchor_source=anchor_source,
                start_frame=start_frame,
            )
    except (InstrumentError, CompareError) as error:
        print(f"F4.3d linea: FAIL ({error})", file=sys.stderr)
        return 2

    report = build_report(
        capture, track, metrics, fit, Path(args.capture), args.svg, args.check_end
    )
    print(report)
    payload = {
        "format": 1,
        "tool": "reconstruct_track_line",
        "capture": str(args.capture),
        "svg": str(args.svg),
        "window": {
            "samples": capture.samples,
            "from": capture.first,
            "to": capture.last,
            "used": capture.window,
            "reset": capture.reset,
            "end_source": capture.end_source,
            "end_match_mm": capture.end_match_mm,
        },
        "svg_track": {
            "lap_mm": track.lap_mm,
            "start_s_mm": track.start_s_mm,
            "end_s_mm": track.end_s_mm,
            "perimeter_mm": track.perimeter_mm,
        },
        "metrics": metrics,
        "fit_array": fit,
        "end_frame": metrics["end_frame"],
        "start_anchor_offset_mm": metrics["start_anchor_offset_mm"],
        "start_anchor_offset_source": metrics["start_anchor_offset_source"],
        "start_frame": metrics["start_frame"],
        "geometry_pass": metrics["geometry_pass"],
        "d33_pass": metrics["d33_pass"],
    }
    if args.out is not None:
        prefix = str(args.out)
        stem = prefix[:-4] if prefix.endswith(".txt") else prefix
        Path(stem + ".txt").parent.mkdir(parents=True, exist_ok=True)
        Path(stem + ".txt").write_text(report + "\n", encoding="utf-8")
        if args.json:
            Path(stem + ".json").write_text(
                json.dumps(payload, indent=2, sort_keys=True) + "\n",
                encoding="utf-8",
            )
        if args.line_points:
            points = metrics.get("line_points_svg") or []
            lines = ["x,y"] + [f"{x:.6f},{y:.6f}" for x, y in points]
            Path(stem + "-line.csv").write_text(
                "\n".join(lines) + "\n", encoding="utf-8"
            )
    elif args.json:
        print(
            json.dumps(payload, indent=2, sort_keys=True), file=sys.stderr
        )

    if args.assert_d33:
        failed = [name for name, ok in metrics["checks"].items() if not ok]
        if failed:
            print(f"F4.3d assert: FAIL (falla: {', '.join(failed)})", file=sys.stderr)
            return 1
        print("F4.3d assert: PASS", file=sys.stderr)
    if args.assert_geometry:
        if not metrics["geometry_pass"]:
            failed = [
                name
                for name in ("scale", "first_marks")
                if not metrics["checks"][name]
            ]
            print(
                f"F4.3d geometria: FAIL (falla: {', '.join(failed)})",
                file=sys.stderr,
            )
            return 1
        print("F4.3d geometria: PASS", file=sys.stderr)
    if args.assert_line_mm is not None:
        # D10.2 exige DOS medidas etiquetadas: (a) longitud independiente
        # (pose+lever con theta suavizado, sin SVG) y (b) cobertura/residuo
        # contra el SVG. El arco solo no basta: para una vuelta completa es
        # ~lap por construccion (ver `line_independent_length`).
        checks, low, high = d10_2_checks(
            metrics, args.assert_line_mm, args.assert_line_tol
        )
        failed = [name for name, ok in checks.items() if not ok]
        summary = (
            f"independiente={_fmt(metrics['line_independent_length_mm'])} mm "
            f"[sin SVG, theta {_fmt(metrics['line_independent_window_mm'], 1)} mm], "
            f"arco={_fmt(metrics['line_arc_length_mm'])} mm "
            f"[cobertura={_fmt(metrics['line_arc_length_ratio'] * 100.0 if metrics['line_arc_length_ratio'] else None, 2)} %], "
            f"residuo_medio={_fmt(metrics['line_residual_mean_mm'], 1)} mm, "
            f"fallbacks={metrics['line_arc'].get('fallbacks', '—')}, "
            f"rango={low:.1f}-{high:.1f}"
        )
        if failed:
            print(
                f"D10.2 linea: FAIL ({summary}; falla: {', '.join(failed)})",
                file=sys.stderr,
            )
            return 1
        print(f"D10.2 linea: PASS ({summary})", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())

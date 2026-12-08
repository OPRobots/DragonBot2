#!/usr/bin/env python3
"""Analiza el CSV del mapa de Robotracer (F2: EXPLORE volatil en SRAM).

El firmware imprime el mapa desde `DEBUG_SRAM` con este formato:

    # map,begin,format=1,version=1,spacing_mm=10,valid=1,finalize=1,...
    # intersection,0,10,22
    sample,index,x_mm,y_mm,theta_rad
    sector,index,start,end,type,direction,length_mm,delta_theta_mrad,r_min_mm,r_mean_mm,flags
    # map,end,format=1,result=ok

`--assert-f2` valida el contrato de la fase: espaciado de 10 mm +-2 mm, primera
muestra (0,0,0), ultima muestra en END (cuerdas + pose final de la cabecera),
sectores monotonos y clasificados (D23 revisada), R_min >= 70 mm en curvas
(D24), ausencia de sectores en cruces, capacidad de 60 m, modo HOME/COMPETITION,
CRC32 recalculado desde los bytes del dump, eventos INTERSECTION frente a
ventanas y presupuesto DWT de `encoders_line` y `flush_c`. Los umbrales salen
del ROADMAP, no de la captura.

D29/R8: los diagnosticos `# map,falling` y `# map,duplicates` se retiraron del
firmware. Los duplicados se derivan de los indices de la tabla y
`--require-clean-logs` comprueba que un volcado de produccion no trae
`mark-raw`, diagnosticos retirados ni `# boot`. Los volcados antiguos con esas
lineas se siguen parseando como historicos.

R10 (2026-11-26): D28 se elimino y el analizador ya no acepta
`--require-falling`. F2.1/D34 (2026-12-02): el campo `reserved` de `sector,` es
el flag de la frontera que abre el sector; `0x0001` = `DERIVED`. Las capturas
historicas con `0x0001` (MARK_FALLING/D28) se siguen parseando; el criterio F2.1
vive en `tools/f21_verify_capture.py`.

Uso:
    python3 tools/analyze_robotracer_map.py captura.csv
    python3 tools/analyze_robotracer_map.py captura.csv --assert-f2
    python3 tools/analyze_robotracer_map.py captura.csv --assert-f2 --expect-mode competition --forbid-generic-logs
    python3 tools/analyze_robotracer_map.py captura.csv --assert-f2 --expect-sectors 26 --require-intersection
    # D26: compara la estructura de la captura COMPETITION contra la de HOME
    python3 tools/analyze_robotracer_map.py captura-competition.csv --assert-f2 \
        --expect-mode competition --expect-sectors 26 --d26-with captura-home.csv
    python3 tools/analyze_robotracer_map.py --self-test

Salida distinta de 0 si falla un assert o el self-test.
"""

from __future__ import annotations

import argparse
import json
import math
import struct
import sys
import tempfile
import zlib
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterable, Optional, Sequence

# ── Contrato F2 (ROADMAP/DESIGN), no se deriva de la captura ───────────────
MAP_SPACING_MM = 10.0
MAP_SPACING_TOL_MM = 2.0
# ROADMAP 5.5: el ultimo tramo es parcial, 0,1-10 mm (review F2 R3b: antes 12).
MAP_LAST_SPACING_MIN_MM = 0.1
MAP_LAST_SPACING_MAX_MM = MAP_SPACING_MM
# CSV con x/y a 0,01 mm: el ultimo tramo exacto de 10 mm mide 10,0001.
MAP_LAST_SPACING_ROUNDING_MM = 0.02
MAP_CAPACITY_BYTES = 128 * 1024
MAP_HEADER_BYTES = 64
MAP_SECTOR_BYTES = 16
MAP_MAX_SECTORS = 640
MAP_SAMPLES_OFFSET = MAP_HEADER_BYTES + MAP_MAX_SECTORS * MAP_SECTOR_BYTES
MAP_CAPACITY_SAMPLES = (MAP_CAPACITY_BYTES - MAP_SAMPLES_OFFSET) // 12
# D24: radio de aceptación del recorrido real (70 % del nominal de 100 mm).
MAP_MIN_TURN_RADIUS_MM = 70.0
# D23 revisada (2026-11-23): theta suavizada 100 mm; STRAIGHT si |dtheta| < 0,1
# rad y R_mean > 1000 mm. Max kappa ya no decide el tipo.
MAP_STRAIGHT_DELTA_THETA_RAD = 0.1
MAP_STRAIGHT_MIN_R_MEAN_MM = 1000.0
MAP_KAPPA_SAMPLES = 6
MAP_KAPPA_MM = 50.0
# R_min se estima con ventanas de 50 mm; en sectores mas cortos que la ventana
# de suavizado (100 mm) la truncatura puede dar R_min > R_mean sin que el mapa
# sea invalido. La comprobacion R_mean < R_min solo aplica a sectores largos.
MAP_RADIUS_CHECK_MIN_LENGTH_MM = 100
# D23: suavizado de theta en ventana de 100 mm (+-5 muestras).
MAP_SMOOTH_HALF_SAMPLES = 5
MAP_SMOOTH_MAX_SPAN = 3 * MAP_SMOOTH_HALF_SAMPLES + 1
MAP_DWT_MAX_US = 125
MAP_60M_SAMPLES = 6000

MAP_FLAG_FINALIZED = 0x0001
MAP_FLAG_FIFO_OVERFLOW = 0x0002
MAP_FLAG_SAMPLE_OVERFLOW = 0x0004
MAP_FLAG_SECTOR_OVERFLOW = 0x0008
MAP_FLAG_RADIUS_SUSPECT = 0x0010
MAP_FLAG_COMPETITION = 0x0020
MAP_OVERFLOW_FLAGS = MAP_FLAG_FIFO_OVERFLOW | MAP_FLAG_SAMPLE_OVERFLOW | MAP_FLAG_SECTOR_OVERFLOW

# R11/R12: contrato del log `# fan`. El hold es D31/R10 (1 s); el tiempo fisico
# de parada del ventilador no es observable por firmware (runbook §8/§9).
# Formato 2 (R12/D32): el PWM se corta al entrar en STOP; `stop_ms` y los
# tiempos relativos a STOP permiten medir la inercia desde el corte.
FAN_LOG_FORMAT = 2
FAN_MENU_HOLD_MS = 1000
MARK_CAL_FORMAT = 1
MARK_CAL_FIELDS = tuple(
    [f"thr{index}" for index in range(4)]
    + [f"min{index}" for index in range(4)]
    + [f"max{index}" for index in range(4)]
)

ROBOTRACER_EVENT_START = 1
ROBOTRACER_EVENT_END = 2
ROBOTRACER_EVENT_INTERSECTION = 4
# D17: ventana nominal por cruce; dos flancos del mismo cruce se solapan.
ROBOTRACER_MARK_BLANK_MM = 120

# Layout binario exacto de la cabecera/tabla/muestras (ROADMAP 5.3/DESIGN 2).
# El dump imprime las poses y muestras con %.9g para que el float32 original
# se reconstruya sin perdida y el CRC32 se pueda recalcular en el host.
MAP_HEADER_STRUCT = struct.Struct("<IHHHHHHffffffhhII12s")
# `map_compute_crc()` alimenta la cabecera saltandose el campo `crc32`; el CRC
# de A+B no es el de A+0000+B, asi que el recalculo debe saltarlo igual.
MAP_HEADER_CRC_OFFSET = MAP_HEADER_STRUCT.size - 12 - 4
MAP_SECTOR_STRUCT = struct.Struct("<HHBbHhHHH")
MAP_SAMPLE_STRUCT = struct.Struct("<fff")
MAP_MAGIC = 0x524D4150


@dataclass(frozen=True)
class Sample:
    index: int
    x_mm: float
    y_mm: float
    theta_rad: float


@dataclass(frozen=True)
class Sector:
    index: int
    start: int
    end: int
    type: str
    direction: int
    length_mm: int
    delta_theta_mrad: int
    r_min_mm: int
    r_mean_mm: int
    flags: int = 0


@dataclass(frozen=True)
class MarkRaw:
    timestamp_ms: int
    distance_mm: int
    raw: tuple[int, ...]
    calibrated: tuple[int, ...]
    active_bits: int
    rising_bits: int
    left: int
    right: int
    blanked: int


@dataclass
class MapDump:
    begin: dict[str, str] = field(default_factory=dict)
    map_begin: dict[str, str] = field(default_factory=dict)
    map_end: dict[str, str] = field(default_factory=dict)
    has_dump_end: bool = False
    samples: list[Sample] = field(default_factory=list)
    sectors: list[Sector] = field(default_factory=list)
    intersections: list[tuple[int, int]] = field(default_factory=list)
    dwt_moving_max_us: dict[str, int] = field(default_factory=dict)
    events: list[tuple[int, int]] = field(default_factory=list)  # (event, distance_mm)
    map_info: list[dict[str, str]] = field(default_factory=list)
    mark_raw: list[MarkRaw] = field(default_factory=list)
    mark_cal: dict[str, str] = field(default_factory=dict)
    map_duplicates: dict[str, str] = field(default_factory=dict)
    map_falling: dict[str, str] = field(default_factory=dict)
    menu_values: list[int] = field(default_factory=list)
    menu_home_competition: Optional[int] = None
    menu_boot_loaded: Optional[int] = None
    menu_boot_values: list[int] = field(default_factory=list)
    fan: dict[str, str] = field(default_factory=dict)
    boot: dict[str, str] = field(default_factory=dict)
    generic_rows: int = 0
    in_map: bool = False


@dataclass(frozen=True)
class Check:
    name: str
    passed: bool
    detail: str


def parse_key_values(payload: str) -> dict[str, str]:
    values: dict[str, str] = {}
    for item in payload.split(","):
        key, separator, value = item.partition("=")
        if separator:
            values[key.strip()] = value.strip()
    return values


def parse_dump(path: Path) -> MapDump:
    dump = MapDump()
    with path.open("r", encoding="utf-8", errors="replace") as handle:
        for raw_line in handle:
            line = raw_line.strip()
            if not line:
                continue
            if line.startswith("# dump,begin,"):
                dump.begin = parse_key_values(line[len("# dump,begin,") :])
                continue
            if line.startswith("# dump,end"):
                dump.has_dump_end = True
                continue
            if line.startswith("# dwt,"):
                parts = line[len("# dwt,") :].split(",")
                if len(parts) >= 5 and parts[0] != "slot":
                    try:
                        dump.dwt_moving_max_us[parts[0]] = int(parts[4])
                    except ValueError:
                        pass
                continue
            if line.startswith("# fan,"):
                dump.fan = parse_key_values(line[len("# fan,") :])
                continue
            if line.startswith("# mark-cal,"):
                dump.mark_cal = parse_key_values(line[len("# mark-cal,") :])
                continue
            if line.startswith("# map,begin,"):
                dump.map_begin = parse_key_values(line[len("# map,begin,") :])
                dump.in_map = True
                continue
            if line.startswith("# map,end"):
                dump.map_end = parse_key_values(line[len("# map,end,") :])
                dump.in_map = False
                continue
            if line.startswith("# map,duplicates,"):
                dump.map_duplicates = parse_key_values(line[len("# map,duplicates,") :])
                continue
            if line.startswith("# map,falling,"):
                dump.map_falling = parse_key_values(line[len("# map,falling,") :])
                continue
            if line.startswith("# intersection,"):
                parts = line.split(",")
                if len(parts) >= 4:
                    try:
                        dump.intersections.append((int(parts[2]), int(parts[3])))
                    except ValueError:
                        pass
                continue
            if line.startswith("sample,") and dump.in_map:
                parts = line.split(",")
                if len(parts) >= 5:
                    try:
                        dump.samples.append(
                            Sample(int(parts[1]), float(parts[2]), float(parts[3]), float(parts[4]))
                        )
                    except ValueError:
                        pass
                continue
            if line.startswith("sector,") and dump.in_map:
                parts = line.split(",")
                if len(parts) >= 10:
                    try:
                        dump.sectors.append(
                            Sector(
                                index=int(parts[1]),
                                start=int(parts[2]),
                                end=int(parts[3]),
                                type=parts[4].strip().lower(),
                                direction=int(parts[5]),
                                length_mm=int(parts[6]),
                                delta_theta_mrad=int(parts[7]),
                                r_min_mm=int(parts[8]),
                                r_mean_mm=int(parts[9]),
                                flags=int(parts[10], 0) if len(parts) >= 11 and parts[10].strip() else 0,
                            )
                        )
                    except ValueError:
                        pass
                continue
            if line.startswith("map-info,"):
                parts = line.split(",")
                if len(parts) >= 10:
                    dump.map_info.append(
                        {
                            "time_ms": parts[1],
                            "samples": parts[2],
                            "sectors": parts[3],
                            "crc32": parts[4],
                            "capacity_samples": parts[5],
                            "flags": parts[6],
                            "result": parts[7],
                            "mode": parts[8],
                            "bytes_used": parts[9],
                        }
                    )
                continue
            if line.startswith("# boot,"):
                dump.boot = parse_key_values(line[len("# boot,") :])
                continue
            if line.startswith("# menu-run,"):
                payload = line[len("# menu-run,") :]
                parts = payload.split(",")
                for position, item in enumerate(parts):
                    key, separator, value = item.partition("=")
                    if not separator:
                        continue
                    if key in ("values", "boot_values"):
                        raw_values = [value]
                        for following in parts[position + 1 :]:
                            if "=" in following:
                                break
                            raw_values.append(following)
                        try:
                            parsed = [int(part) for part in raw_values if part.strip()]
                        except ValueError:
                            parsed = []
                        if key == "values":
                            dump.menu_values = parsed
                        else:
                            dump.menu_boot_values = parsed
                    elif key == "home_competition":
                        try:
                            dump.menu_home_competition = int(value, 0)
                        except ValueError:
                            pass
                    elif key == "boot_loaded":
                        try:
                            dump.menu_boot_loaded = int(value, 0)
                        except ValueError:
                            pass
                continue
            if line.startswith("mark-raw,"):
                parts = line.split(",")
                if len(parts) >= 16:
                    try:
                        dump.mark_raw.append(
                            MarkRaw(
                                timestamp_ms=int(parts[1]),
                                distance_mm=int(parts[2]),
                                raw=tuple(int(value) for value in parts[3:7]),
                                calibrated=tuple(int(value) for value in parts[7:11]),
                                active_bits=int(parts[11], 0),
                                rising_bits=int(parts[12], 0),
                                left=int(parts[13]),
                                right=int(parts[14]),
                                blanked=int(parts[15]),
                            )
                        )
                    except ValueError:
                        pass
                continue
            if line.startswith("robotracer,"):
                parts = line.split(",")
                if len(parts) >= 5:
                    try:
                        dump.events.append((int(parts[2]), int(parts[4])))
                    except ValueError:
                        pass
                continue
            if line.startswith("#"):
                continue
            # Filas numericas = logs genericos de control/odometria.
            if line[0].isdigit():
                dump.generic_rows += 1
    return dump


# ── Clasificacion de referencia (misma matematica que el firmware) ──────────

def distance(a: Sample, b: Sample) -> float:
    return math.hypot(b.x_mm - a.x_mm, b.y_mm - a.y_mm)


def derive_duplicate_sectors(dump: MapDump) -> list[int]:
    """D29/R8: fronteras repetidas derivadas de los indices de la tabla.

    El firmware ya no imprime `# map,duplicates`. Una frontera no representable
    aparece en el CSV como un sector de longitud nula (`start >= end`) o con un
    inicio/fin repetido fuera de la cadena contigua. El resultado es diagnostico:
    D25 admite hasta 4 duplicados en la comparacion logica.
    """
    duplicates: list[int] = []
    starts: set[int] = set()
    ends: set[int] = set()
    for sector in dump.sectors:
        repeated = sector.start >= sector.end or sector.start in starts or sector.end in ends
        if repeated and sector.index not in duplicates:
            duplicates.append(sector.index)
        starts.add(sector.start)
        ends.add(sector.end)
    return duplicates


def window_intersects(start: int, end: int, intervals: Sequence[tuple[int, int]]) -> bool:
    return any(start < interval_end and end > interval_start for interval_start, interval_end in intervals)


def wrap_pi(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def smoothed_theta(values: Sequence[float], start: int, end: int, center: int) -> float:
    """D23: media de theta desenvuelta en [center-5, center+5] (clamp al sector)."""
    lo = max(start, center - MAP_SMOOTH_HALF_SAMPLES)
    hi = min(end - 1, center + MAP_SMOOTH_HALF_SAMPLES)
    return sum(values[lo : hi + 1]) / (hi - lo + 1)


def reference_sector(
    start: int, end: int, samples: Sequence[Sample], intervals: Sequence[tuple[int, int]]
) -> Optional[Sector]:
    if end <= start or end > len(samples):
        return None
    length = sum(distance(samples[i - 1], samples[i]) for i in range(start + 1, end))

    # D23: desenvolver theta y suavizar en ventana de 100 mm. `values` usa
    # indices locales del sector (0..count-1).
    values = [samples[start].theta_rad]
    for i in range(start + 1, end):
        values.append(values[-1] + wrap_pi(samples[i].theta_rad - samples[i - 1].theta_rad))
    count = end - start
    raw_delta = values[-1] - values[0]
    # En sectores mas cortos que la ventana de 100 mm, las ventanas de inicio y
    # fin se solapan y borrarian un giro real: usar Delta theta crudo.
    if count >= 2 * MAP_SMOOTH_HALF_SAMPLES + 1:
        delta = smoothed_theta(values, 0, count, count - 1) - smoothed_theta(values, 0, count, 0)
    else:
        delta = raw_delta

    max_kappa = 0.0
    kappa_windows = 0
    index = start
    while index + MAP_KAPPA_SAMPLES <= end:
        window_end = index + MAP_KAPPA_SAMPLES - 1
        if not window_intersects(index, window_end + 1, intervals):
            local_center = index - start
            dtheta = abs(
                smoothed_theta(values, 0, count, local_center + MAP_SMOOTH_HALF_SAMPLES)
                - smoothed_theta(values, 0, count, local_center)
            )
            max_kappa = max(max_kappa, dtheta / MAP_KAPPA_MM)
            kappa_windows += 1
        index += 1
    # Sector corto o enteramente en cruce: curvatura media del arco.
    if kappa_windows == 0 and length > 0:
        max_kappa = abs(delta) / length

    # D23 revisada: el tipo lo deciden |delta| y R_mean, no max kappa. Un
    # delta practicamente nulo implica R_mean infinito (recta).
    abs_delta = abs(delta)
    r_mean_raw = length / abs_delta if abs_delta > 1e-4 else 0.0
    straight = abs_delta < MAP_STRAIGHT_DELTA_THETA_RAD and (
        abs_delta <= 1e-4 or r_mean_raw > MAP_STRAIGHT_MIN_R_MEAN_MM
    )
    rounded_delta = int(round(delta * 1000.0))
    # D23/format: direction=0 si la recta o si el delta redondeado es 0; no
    # heredar el signo del flotante cuando mrad se redondea a cero.
    direction = 0 if straight or rounded_delta == 0 else (1 if rounded_delta > 0 else -1)
    r_min = 0
    if not straight and max_kappa > 1e-9:
        value = int(round(1.0 / max_kappa))
        r_min = value if value <= 65535 else 0
    r_mean = 0
    if not straight and abs_delta > 1e-4:
        value = int(round(r_mean_raw))
        r_mean = value if value <= 65535 else 0
    return Sector(
        index=0,
        start=start,
        end=end,
        type="straight" if straight else "turn",
        direction=direction,
        length_mm=int(round(length)),
        delta_theta_mrad=rounded_delta,
        r_min_mm=r_min,
        r_mean_mm=r_mean,
    )


# ── Asserts F2 ───────────────────────────────────────────────────────────────

def get_int(values: dict[str, str], key: str, default: int = -1) -> int:
    raw = values.get(key)
    if raw is None:
        return default
    try:
        return int(raw, 0)
    except (TypeError, ValueError):
        return default


def get_float(values: dict[str, str], key: str, default: Optional[float] = None) -> Optional[float]:
    raw = values.get(key)
    if raw is None:
        return default
    try:
        return float(raw)
    except (TypeError, ValueError):
        return default


def firmware_crc32(chunks: Iterable[bytes]) -> int:
    """Replica bit a bit de `map_crc32_feed()` (poly 0xEDB88320, init/final).

    Se usa en el generador sintetico para que el self-test cruce una
    implementacion independiente con el CRC de `zlib` del analizador.
    """
    crc = 0xFFFFFFFF
    for chunk in chunks:
        for byte in chunk:
            crc ^= byte
            for _ in range(8):
                crc = (crc >> 1) ^ (0xEDB88320 if crc & 1 else 0)
    return (~crc) & 0xFFFFFFFF


def round_half_up(value: float) -> int:
    """Equivalente a `lroundf()` para los valores positivos del mapa."""
    return int(math.floor(value + 0.5))


def expected_intersection_windows(dump: MapDump) -> list[tuple[int, int]]:
    """Replica la resolucion mm->indice de `map_resolve_intersections()`.

    Permite comprobar no solo el numero de ventanas, sino su posicion: si el
    firmware registra el evento pero lo resuelve mal, el assert lo delata.
    """
    sample_count = len(dump.samples)
    base = get_int(dump.map_begin, "start_distance_mm")
    end = get_int(dump.map_begin, "end_distance_mm")
    if sample_count < 2 or base < 0 or end <= base:
        return []
    samples_per_mm = f32(f32(sample_count - 1) / f32(end - base))
    windows: list[tuple[int, int]] = []
    for event, event_distance in dump.events:
        if event != ROBOTRACER_EVENT_INTERSECTION:
            continue
        start_mm = max(0, event_distance - base)
        end_mm = start_mm + ROBOTRACER_MARK_BLANK_MM
        start_index = round_half_up(f32(f32(start_mm) * samples_per_mm))
        end_index = round_half_up(f32(f32(end_mm) * samples_per_mm))
        start_index = min(start_index, sample_count - 1)
        end_index = min(end_index, sample_count)
        if end_index <= start_index:
            end_index = start_index + 1
        if windows and start_index <= windows[-1][1]:
            windows[-1] = (windows[-1][0], max(windows[-1][1], end_index))
        else:
            windows.append((start_index, end_index))
    return windows


def reconstruct_map_crc(dump: MapDump) -> tuple[Optional[int], str]:
    """Recalcula el CRC32 de cabecera+tabla+muestras con los bytes del dump.

    El firmware imprime poses y muestras con `%.9g`, suficiente para recuperar
    el float32 original; la cabecera lleva todos los campos del struct. El CRC
    se calcula saltando el campo `crc32` y encadenando la tabla real y las
    muestras, igual que `map_compute_crc()`.
    """
    required = (
        "magic",
        "version",
        "header_size",
        "spacing_mm",
        "flags",
        "start_x_mm",
        "start_y_mm",
        "start_theta_rad",
        "end_x_mm",
        "end_y_mm",
        "end_theta_rad",
        "wheel_scale_centi",
        "wheel_separation_centi",
    )
    missing = [key for key in required if key not in dump.map_begin]
    if missing:
        return None, f"faltan campos de cabecera: {','.join(missing)}"
    if not dump.samples or not dump.sectors:
        return None, "sin muestras/sectores para recalcular"
    if len(dump.samples) != get_int(dump.map_begin, "samples"):
        return None, "filas de muestras != samples de la cabecera"
    if len(dump.sectors) != get_int(dump.map_begin, "sectors"):
        return None, "filas de sectores != sectors de la cabecera"

    magic = get_int(dump.map_begin, "magic")
    version = get_int(dump.map_begin, "version")
    header_size = get_int(dump.map_begin, "header_size")
    spacing = get_int(dump.map_begin, "spacing_mm")
    sample_count = len(dump.samples)
    sector_count = len(dump.sectors)
    flags = get_int(dump.map_begin, "flags")
    payload_bytes = sector_count * MAP_SECTOR_BYTES + sample_count * MAP_SAMPLE_STRUCT.size
    try:
        header = MAP_HEADER_STRUCT.pack(
            magic,
            version,
            header_size,
            spacing,
            sample_count,
            sector_count,
            flags & 0xFFFF,
            float(dump.map_begin["start_x_mm"]),
            float(dump.map_begin["start_y_mm"]),
            float(dump.map_begin["start_theta_rad"]),
            float(dump.map_begin["end_x_mm"]),
            float(dump.map_begin["end_y_mm"]),
            float(dump.map_begin["end_theta_rad"]),
            get_int(dump.map_begin, "wheel_scale_centi"),
            get_int(dump.map_begin, "wheel_separation_centi"),
            payload_bytes,
            0,
            b"\x00" * 12,
        )
    except (KeyError, ValueError, struct.error) as error:
        return None, f"cabecera no reconstruible: {error}"

    crc = zlib.crc32(header[:MAP_HEADER_CRC_OFFSET])
    crc = zlib.crc32(header[MAP_HEADER_CRC_OFFSET + 4 :], crc)
    for sector in dump.sectors:
        crc = zlib.crc32(
            MAP_SECTOR_STRUCT.pack(
                sector.start,
                sector.end,
                1 if sector.type == "turn" else 0,
                sector.direction,
                sector.length_mm,
                sector.delta_theta_mrad,
                sector.r_min_mm,
                sector.r_mean_mm,
                sector.flags & 0xFFFF,
            ),
            crc,
        )
    for sample in dump.samples:
        crc = zlib.crc32(
            MAP_SAMPLE_STRUCT.pack(sample.x_mm, sample.y_mm, sample.theta_rad), crc
        )
    return crc & 0xFFFFFFFF, "CRC32 recalculado sobre cabecera+tabla+muestras"


# ── Instrumentos de diagnostico (D25/D26) ───────────────────────────────────

def cumulative_distances(dump: MapDump) -> list[float]:
    """Distancia de trayectoria (cuerdas) de cada muestra respecto a la primera."""
    cumulative = [0.0]
    for index in range(1, len(dump.samples)):
        cumulative.append(cumulative[-1] + distance(dump.samples[index - 1], dump.samples[index]))
    return cumulative


def sector_table(dump: MapDump) -> list[str]:
    """Tabla por sector para D25: distancia y cruce mas cercano."""
    if not dump.sectors or len(dump.samples) < 2:
        return []
    cumulative = cumulative_distances(dump)
    base = get_int(dump.map_begin, "start_distance_mm", 0)
    if base < 0:
        base = 0

    def distance_at(index: int) -> float:
        clamped = max(0, min(index, len(dump.samples) - 1))
        return base + cumulative[clamped]

    intersections = [(distance_at(start), distance_at(end - 1)) for start, end in dump.intersections]
    lines: list[str] = []
    for sector in dump.sectors:
        start_mm = distance_at(sector.start)
        end_mm = distance_at(max(sector.start, sector.end - 1))
        nearest: Optional[tuple[int, float]] = None
        for number, (intersection_start, intersection_end) in enumerate(intersections):
            if intersection_start > end_mm:
                gap = intersection_start - end_mm
            elif intersection_end < start_mm:
                gap = start_mm - intersection_end
            else:
                gap = 0.0
            if nearest is None or gap < nearest[1]:
                nearest = (number, gap)
        nearest_text = "sin cruces" if nearest is None else f"cruce#{nearest[0]} a {nearest[1]:.0f} mm"
        lines.append(
            f"sector {sector.index}: [{sector.start},{sector.end}) {sector.type} "
            f"dir={sector.direction} L={sector.length_mm} dtheta={sector.delta_theta_mrad} "
            f"Rmin={sector.r_min_mm} Rmean={sector.r_mean_mm} "
            f"dist={start_mm:.0f}..{end_mm:.0f} mm {nearest_text}"
        )
    return lines


def compare_structure(reference: MapDump, current: MapDump) -> Check:
    """D26: misma estructura HOME/COMPETITION (sectores y muestras +-2 %)."""
    reference_samples = len(reference.samples)
    current_samples = len(current.samples)
    tolerance = max(1, math.ceil(0.02 * max(reference_samples, current_samples)))
    samples_ok = abs(reference_samples - current_samples) <= tolerance

    reference_sectors = [(sector.type, sector.direction) for sector in reference.sectors]
    current_sectors = [(sector.type, sector.direction) for sector in current.sectors]
    sectors_ok = len(reference_sectors) == len(current_sectors)
    differences: list[str] = []
    if sectors_ok:
        for index, (reference_item, current_item) in enumerate(zip(reference_sectors, current_sectors)):
            if reference_item != current_item:
                sectors_ok = False
                differences.append(f"{index}:{reference_item[0]}/{reference_item[1]}!={current_item[0]}/{current_item[1]}")
    detail = (
        f"samples={reference_samples} vs {current_samples} (tol {tolerance}), "
        f"sectores={len(reference_sectors)} vs {len(current_sectors)}"
    )
    if differences:
        detail += f"; diferencias={','.join(differences[:4])}"
    return Check("map.d26_structure", samples_ok and sectors_ok, detail)



def analyze_map(
    path: Path,
    *,
    expect_mode: str = "any",
    require_generic_logs: bool = False,
    forbid_generic_logs: bool = False,
    expect_sectors: Optional[int] = None,
    min_straights: int = 2,
    min_turns: int = 2,
    require_track: bool = True,
    require_intersection: bool = False,
    expect_no_intersection: bool = False,
    require_power_cycle: bool = False,
    require_clean_logs: bool = False,
    require_fan: bool = False,
    require_mark_raw: bool = False,
) -> tuple[list[Check], MapDump]:
    dump = parse_dump(path)
    checks: list[Check] = []

    def add(name: str, passed: bool, detail: str) -> None:
        checks.append(Check(name, passed, detail))

    add("dump.complete", dump.has_dump_end, "marcador # dump,end presente" if dump.has_dump_end else "falta # dump,end")
    begin_ok = bool(dump.begin)
    add("dump.begin", begin_ok, "# dump,begin presente" if begin_ok else "falta # dump,begin")
    if begin_ok:
        add("dump.flush_ok", dump.begin.get("flush_ok") == "1", f"flush_ok={dump.begin.get('flush_ok')}")
        add("dump.no_dropped", dump.begin.get("dropped") == "0", f"dropped={dump.begin.get('dropped')}")
        add(
            "dump.production_config",
            dump.begin.get("log_debug") == "0" and dump.begin.get("signal_build") == "0",
            f"log_debug={dump.begin.get('log_debug')},signal_build={dump.begin.get('signal_build')}",
        )

    map_present = bool(dump.map_begin)
    add("map.present", map_present, "# map,begin presente" if map_present else "sin mapa en el volcado")
    map_ok = map_present and bool(dump.map_end)
    add("map.end", bool(dump.map_end), "# map,end presente" if dump.map_end else "falta # map,end")
    if map_present:
        add("map.result", dump.map_end.get("result") == "ok", f"result={dump.map_end.get('result')}")
        add("map.format", dump.map_begin.get("format") == "1", f"format={dump.map_begin.get('format')}")
        add("map.version", dump.map_begin.get("version") == "1", f"version={dump.map_begin.get('version')}")
        add(
            "map.spacing_header",
            dump.map_begin.get("spacing_mm") == "10",
            f"spacing_mm={dump.map_begin.get('spacing_mm')}",
        )
        add("map.valid", dump.map_begin.get("valid") == "1", f"valid={dump.map_begin.get('valid')}")
        add("map.finalize", dump.map_begin.get("finalize") == "1", f"finalize={dump.map_begin.get('finalize')}")
        add("map.crc", get_int(dump.map_begin, "crc32") != 0, f"crc32={dump.map_begin.get('crc32')}")
        if dump.map_begin.get("valid") == "1":
            computed_crc, crc_detail = reconstruct_map_crc(dump)
            header_crc = get_int(dump.map_begin, "crc32")
            add(
                "map.crc32_recomputed",
                computed_crc is not None and computed_crc == header_crc,
                crc_detail if computed_crc is None else f"header={header_crc},recalculado={computed_crc}",
            )
        else:
            add("map.crc32_recomputed", False, "map.valid!=1; no hay payload que verificar")
        flags = get_int(dump.map_begin, "flags")
        add("map.no_overflow", (flags & MAP_OVERFLOW_FLAGS) == 0, f"flags=0x{flags & 0xFFFF:04X}")
        add(
            "map.radius_not_suspect",
            (flags & MAP_FLAG_RADIUS_SUSPECT) == 0,
            "sin radios <70 mm" if (flags & MAP_FLAG_RADIUS_SUSPECT) == 0 else "flag de radio sospechoso",
        )

    header_samples = get_int(dump.map_begin, "samples")
    header_sectors = get_int(dump.map_begin, "sectors")
    add(
        "map.sample_count",
        header_samples == len(dump.samples) and header_samples >= 2,
        f"header={header_samples},filas={len(dump.samples)}",
    )
    add(
        "map.sector_count",
        header_sectors == len(dump.sectors),
        f"header={header_sectors},filas={len(dump.sectors)}",
    )

    if dump.samples:
        indices_ok = all(sample.index == index for index, sample in enumerate(dump.samples))
        add("map.sample_index", indices_ok, "indices 0..n-1" if indices_ok else "indices no consecutivos")
        first = dump.samples[0]
        add(
            "map.first_sample",
            abs(first.x_mm) <= 1.0 and abs(first.y_mm) <= 1.0 and abs(first.theta_rad) <= 0.01,
            f"x={first.x_mm:.2f},y={first.y_mm:.2f},theta={first.theta_rad:.4f}",
        )

        gaps = [distance(dump.samples[i - 1], dump.samples[i]) for i in range(1, len(dump.samples))]
        interior = gaps[:-1] if len(gaps) > 1 else []
        interior_ok = all(abs(gap - MAP_SPACING_MM) <= MAP_SPACING_TOL_MM for gap in interior)
        last_ok = (
            bool(gaps)
            and MAP_LAST_SPACING_MIN_MM <= gaps[-1]
            and gaps[-1] <= MAP_LAST_SPACING_MAX_MM + MAP_LAST_SPACING_ROUNDING_MM
        )
        detail = (
            f"min={min(interior):.2f},max={max(interior):.2f}" if interior else "sin tramos interiores"
        )
        add("map.spacing", interior_ok and last_ok, f"{detail}; ultimo={gaps[-1]:.2f}" if gaps else "sin muestras")

        start_event = next((dist for event, dist in dump.events if event == ROBOTRACER_EVENT_START), None)
        end_event = next((dist for event, dist in dump.events if event == ROBOTRACER_EVENT_END), None)
        start_distance = get_int(dump.map_begin, "start_distance_mm")
        end_distance = get_int(dump.map_begin, "end_distance_mm")
        events_ok = (
            start_event is not None
            and end_event is not None
            and abs(start_distance - start_event) <= 1
            and abs(end_distance - end_event) <= 1
        )
        span = end_distance - start_distance
        # Las muestras estan espaciadas por cuerdas de la trayectoria
        # odometrica; `end-start` es el arco del encoder. No comparar el arco
        # con (n-1)*10 (falso FAIL de R3). La cota 0,2 % + 4 mm absorbe cuerda
        # vs arco y escala de ruedas; la pose final de la cabecera es el assert
        # exacto de "ultima muestra en END".
        chords = sum(gaps)
        chord_tol = max(2.0 * MAP_SPACING_TOL_MM, abs(span) * 0.002)
        chord_ok = len(dump.samples) >= 2 and abs(chords - span) <= chord_tol
        end_x = get_float(dump.map_begin, "end_x_mm")
        end_y = get_float(dump.map_begin, "end_y_mm")
        end_theta = get_float(dump.map_begin, "end_theta_rad")
        if end_x is not None and end_y is not None and end_theta is not None:
            last = dump.samples[-1]
            end_pose_ok = (
                abs(last.x_mm - end_x) <= 0.5
                and abs(last.y_mm - end_y) <= 0.5
                and abs(wrap_pi(last.theta_rad - end_theta)) <= 0.01
            )
            end_pose_detail = f"end_pose=({end_x:.2f},{end_y:.2f},{end_theta:.4f})"
        else:
            # Capturas anteriores al volcado de la pose final.
            end_pose_ok = True
            end_pose_detail = "sin pose final en la cabecera"
        add(
            "map.last_at_end",
            events_ok and chord_ok and end_pose_ok,
            f"START={start_event}/{start_distance},END={end_event}/{end_distance},"
            f"chords={chords:.2f},span={span},tol={chord_tol:.1f},{end_pose_detail}",
        )

    capacity_bytes = get_int(dump.map_begin, "capacity_bytes")
    capacity_samples = get_int(dump.map_begin, "capacity_samples")
    bytes_used = get_int(dump.map_begin, "bytes_used")
    expected_used = header_sectors * MAP_SECTOR_BYTES + header_samples * 12
    capacity_ok = (
        capacity_bytes == MAP_CAPACITY_BYTES
        and capacity_samples == MAP_CAPACITY_SAMPLES
        and 0 < header_samples <= capacity_samples
        and bytes_used == expected_used
        and bytes_used <= capacity_bytes
        and capacity_samples >= MAP_60M_SAMPLES
        and MAP_60M_SAMPLES * 12 + MAP_MAX_SECTORS * MAP_SECTOR_BYTES + MAP_HEADER_BYTES <= capacity_bytes
    )
    add(
        "map.capacity",
        capacity_ok,
        f"capacity_samples={capacity_samples},samples={header_samples},bytes={bytes_used}/{capacity_bytes}",
    )

    if dump.sectors:
        order_ok = (
            dump.sectors[0].start == 0
            and dump.sectors[-1].end == len(dump.samples)
            and all(sector.end > sector.start for sector in dump.sectors)
            and all(a.end == b.start for a, b in zip(dump.sectors, dump.sectors[1:]))
            and all(sector.index == index for index, sector in enumerate(dump.sectors))
        )
        add("map.sector_order", order_ok, "sectores 0..n-1, contiguos y ordenados" if order_ok else "orden/indices rotos")

        types_ok = True
        type_detail = []
        for sector in dump.sectors:
            if sector.type not in ("straight", "turn"):
                types_ok = False
                type_detail.append(f"{sector.index}:type={sector.type}")
                continue
            if sector.type == "straight":
                if sector.direction != 0 or sector.r_min_mm != 0 or sector.r_mean_mm != 0:
                    types_ok = False
                    type_detail.append(f"{sector.index}:recta con direction/r")
            elif sector.type == "turn":
                if sector.delta_theta_mrad == 0:
                    if sector.direction != 0:
                        types_ok = False
                        type_detail.append(f"{sector.index}:direccion {sector.direction} con delta=0")
                elif sector.direction == 0:
                    types_ok = False
                    type_detail.append(f"{sector.index}:curva sin direccion")
                elif (sector.delta_theta_mrad > 0) != (sector.direction > 0):
                    types_ok = False
                    type_detail.append(f"{sector.index}:direccion no coincide con delta")
            # Review F2 R6 (low): esta comprobacion estaba en un `elif`
            # inalcanzable despues de cubrir straight/turn. R_mean no puede ser
            # menor que R_min en una curva (tolerancia 5 mm por redondeo); en
            # sectores cortos el R_min suavizado no es fiable y se omite.
            if (
                sector.length_mm >= MAP_RADIUS_CHECK_MIN_LENGTH_MM
                and sector.r_min_mm != 0
                and sector.r_mean_mm != 0
                and sector.r_mean_mm + 5 < sector.r_min_mm
            ):
                types_ok = False
                type_detail.append(f"{sector.index}:R_mean<R_min")
        add("map.sector_types", types_ok, "; ".join(type_detail) if type_detail else "tipos/direccion coherentes")

        radius_ok = True
        radius_detail = []
        for sector in dump.sectors:
            # 0 = no representable/desconocido (p. ej. R_min > 65535): no es
            # un radio sospechoso; el flag 0x10 cubre los <70 mm medidos.
            if sector.type == "turn" and sector.r_min_mm != 0 and sector.r_min_mm < MAP_MIN_TURN_RADIUS_MM:
                radius_ok = False
                radius_detail.append(f"{sector.index}:R_min={sector.r_min_mm}mm")
        add("map.sector_radius", radius_ok, "; ".join(radius_detail) if radius_detail else "R_min >= 70 mm en curvas")

        geometry_ok = True
        geometry_detail = []
        for sector in dump.sectors:
            reference = reference_sector(sector.start, sector.end, dump.samples, dump.intersections)
            if reference is None:
                geometry_ok = False
                geometry_detail.append(f"{sector.index}:indices fuera de rango")
                continue
            if abs(sector.length_mm - reference.length_mm) > 2:
                geometry_ok = False
                geometry_detail.append(f"{sector.index}:L {sector.length_mm}!={reference.length_mm}")
            if abs(sector.delta_theta_mrad - reference.delta_theta_mrad) > 5:
                geometry_ok = False
                geometry_detail.append(f"{sector.index}:dtheta {sector.delta_theta_mrad}!={reference.delta_theta_mrad}")
            if sector.type != reference.type or sector.direction != reference.direction:
                geometry_ok = False
                geometry_detail.append(f"{sector.index}:tipo/direccion")
            if reference.r_min_mm:
                tolerance = max(5, abs(reference.r_min_mm) // 10)
                if abs(sector.r_min_mm - reference.r_min_mm) > tolerance:
                    geometry_ok = False
                    geometry_detail.append(f"{sector.index}:R_min {sector.r_min_mm}!={reference.r_min_mm}")
            if reference.r_mean_mm:
                tolerance = max(5, abs(reference.r_mean_mm) // 20)
                if abs(sector.r_mean_mm - reference.r_mean_mm) > tolerance:
                    geometry_ok = False
                    geometry_detail.append(f"{sector.index}:R_mean {sector.r_mean_mm}!={reference.r_mean_mm}")
        add("map.sector_geometry", geometry_ok, "; ".join(geometry_detail) if geometry_detail else "geometria coincide")

    # D29/R8: un volcado de produccion no debe llevar `mark-raw` (build de
    # diagnostico), las lineas retiradas (`# map,falling`/`# map,duplicates`) ni
    # `# boot` (solo debug/F3). Las cabeceras representativas siguen presentes.
    if require_clean_logs:
        legacy_lines = []
        if dump.map_falling:
            legacy_lines.append("# map,falling")
        if dump.map_duplicates:
            legacy_lines.append("# map,duplicates")
        if dump.boot:
            legacy_lines.append("# boot")
        if dump.mark_cal:
            legacy_lines.append("# mark-cal")
        missing_headers = []
        if not dump.map_info:
            missing_headers.append("# map-info")
        if not dump.menu_values:
            missing_headers.append("# menu-run")
        if not dump.intersections and not expect_no_intersection:
            missing_headers.append("# intersection")
        clean_ok = not dump.mark_raw and not legacy_lines and not missing_headers
        detail = (
            f"mark_raw={len(dump.mark_raw)},legacy={','.join(legacy_lines) or 'ninguno'},"
            f"faltan={','.join(missing_headers) or 'ninguno'}"
        )
        add("map.logs_clean", clean_ok, detail)

    if dump.intersections:
        sorted_ok = all(a[0] < a[1] for a in dump.intersections) and all(
            a[1] <= b[0] for a, b in zip(dump.intersections, dump.intersections[1:])
        ) and all(0 <= a[0] < a[1] <= len(dump.samples) for a in dump.intersections)
        add("map.intersections", sorted_ok, f"{len(dump.intersections)} ventanas ordenadas" if sorted_ok else "ventanas rotas")
        boundary_ok = True
        boundary_detail = []
        for sector in dump.sectors:
            for boundary in (sector.start, sector.end):
                if boundary in (0, len(dump.samples)):
                    continue
                # R9 (low): la ventana de cruce es semiabierta [start,end), como
                # `map_window_intersects()` en el firmware. Una frontera en el
                # inicio cuenta como dentro; en el fin (exclusivo), no.
                if any(interval_start <= boundary < interval_end for interval_start, interval_end in dump.intersections):
                    boundary_ok = False
                    boundary_detail.append(f"frontera {boundary} dentro de cruce")
            if any(sector.start >= interval_start and sector.end <= interval_end for interval_start, interval_end in dump.intersections):
                boundary_ok = False
                boundary_detail.append(f"sector {sector.index} dentro de cruce")
        add("map.sector_no_intersection", boundary_ok, "; ".join(boundary_detail) if boundary_detail else "sectores fuera de cruces")
    else:
        # Review F2 R6 (low): un volcado sin ventanas no distingue "pista sin
        # cruces" de "se perdieron los eventos". Solo se acepta con una
        # expectativa explicita; --require-intersection ya lo exige aparte.
        no_intersection_ok = expect_no_intersection and not require_intersection
        no_intersection_detail = (
            "sin cruces declarados (--expect-no-intersection)"
            if no_intersection_ok
            else "sin ventanas: usa --require-intersection o --expect-no-intersection"
        )
        add("map.intersections", no_intersection_ok, no_intersection_detail)
        add("map.sector_no_intersection", no_intersection_ok, no_intersection_detail)
    # Review F2 R4 (high): el dump perdia las ventanas aunque los eventos
    # INTERSECTION existieran. Se replican las ventanas que debe producir el
    # firmware (mm -> indice en finalize) y se comparan posicion a posicion.
    event_windows = expected_intersection_windows(dump)
    intersection_events = sum(1 for event, _ in dump.events if event == ROBOTRACER_EVENT_INTERSECTION)
    actual_windows = sorted(dump.intersections)
    windows_ok = event_windows == actual_windows
    add(
        "map.intersection_events",
        windows_ok,
        f"eventos={intersection_events},esperadas={event_windows},ventanas={actual_windows}",
    )
    if require_intersection:
        add(
            "map.intersection_present",
            len(dump.intersections) > 0,
            f"cruces={len(dump.intersections)}",
        )

    if require_track:
        straights = sum(1 for sector in dump.sectors if sector.type == "straight")
        turns = sum(1 for sector in dump.sectors if sector.type == "turn")
        add(
            "map.track_shape",
            straights >= min_straights and turns >= min_turns,
            f"rectas={straights}(min {min_straights}),curvas={turns}(min {min_turns})",
        )
        if expect_sectors is not None:
            add(
                "map.expect_sectors",
                len(dump.sectors) == expect_sectors,
                f"sectores={len(dump.sectors)},esperados={expect_sectors}",
            )

    mode = dump.map_begin.get("mode", "")
    if expect_mode != "any":
        add("map.mode", mode == expect_mode, f"mode={mode},esperado={expect_mode}")
    if dump.menu_values:
        # Orden contractual (ROADMAP 5.2 / D10): 0 SPEED (0..5), 1 RACE (0/1),
        # 2 ADAPTATIVE (0/1), 3 FILTER (0/1), 4 HOME/COMPETITION (0/1),
        # 5 DIGITAL_SENSORS (0/1) y 6 RUN_ALGORITHM (0..2).
        values_ok = (
            len(dump.menu_values) == 7
            and 0 <= dump.menu_values[0] <= 5
            and all(value in (0, 1) for value in (dump.menu_values[1], dump.menu_values[2],
                                                   dump.menu_values[3], dump.menu_values[5]))
            and dump.menu_values[4] in (0, 1)
            and 0 <= dump.menu_values[6] <= 2
            and dump.menu_home_competition == dump.menu_values[4]
        )
        expected_home = 1 if mode == "competition" else 0
        if mode:
            values_ok = values_ok and dump.menu_home_competition == expected_home
        add(
            "map.menu_block",
            values_ok,
            f"values={dump.menu_values},home_competition={dump.menu_home_competition},mode={mode}",
        )
    else:
        add("map.menu_block", False, "sin # menu-run (bloque de 7 palabras)")
    # Review F2 R4 (§4): el # menu-run actual se lee despues de armar RACE y no
    # demuestra la lectura de EEPROM al arrancar. `boot_values` es la copia que
    # menu_run_load_values() leyo de la EEPROM en el boot.
    boot_values = dump.menu_boot_values
    boot_ok = (
        dump.menu_boot_loaded == 1
        and len(boot_values) == 7
        and 0 <= boot_values[0] <= 5
        and all(value in (0, 1) for value in (boot_values[1], boot_values[2],
                                              boot_values[3], boot_values[4], boot_values[5]))
        and 0 <= boot_values[6] <= 2
    )
    add(
        "map.menu_boot",
        boot_ok,
        f"boot_loaded={dump.menu_boot_loaded},boot_values={boot_values}",
    )
    # R11/R12: timeline del ventilador/menu (`# fan`). Las capturas R10 y
    # anteriores no lo traen; sin `--require-fan` se omite para conservar el
    # historico. Con el flag, la ausencia es un fallo explicito.
    if dump.fan or require_fan:
        if not dump.fan:
            add("fan.present", False, "sin # fan (build anterior a R11)")
        else:
            fan = dump.fan
            add("fan.present", True, "cabecera # fan presente")
            fan_format = get_int(fan, "format", -1)
            add(
                "fan.format",
                fan_format == FAN_LOG_FORMAT,
                f"format={fan_format},esperado={FAN_LOG_FORMAT}",
            )
            hold = get_int(fan, "hold_ms", -1)
            add("fan.hold", hold == FAN_MENU_HOLD_MS, f"hold_ms={hold},esperado={FAN_MENU_HOLD_MS}")
            fan_target_off = get_int(fan, "fan_target_off", -1)
            fan_ideal_off = get_int(fan, "fan_ideal_off", -1)
            add(
                "fan.pwm_off",
                fan_target_off == 0 and fan_ideal_off == 0,
                f"target_off={fan_target_off},ideal_off={fan_ideal_off}",
            )
            stop = get_int(fan, "stop_ms", 0)
            done = get_int(fan, "done_ms", 0)
            error = get_int(fan, "error_ms", 0)
            fan_off = get_int(fan, "fan_off_ms", 0)
            race_finish = get_int(fan, "race_finish_ms", 0)
            menu_unlock = get_int(fan, "menu_unlock_ms", 0)
            if stop > 0:
                add("fan.stop", True, f"stop_ms={stop}")
                fan_target_stop = get_int(fan, "fan_target_stop", -1)
                fan_ideal_stop = get_int(fan, "fan_ideal_stop", -1)
                add(
                    "fan.pwm_at_stop",
                    fan_target_stop > 0 and fan_ideal_stop > 0,
                    f"target_stop={fan_target_stop},ideal_stop={fan_ideal_stop}",
                )
                # D32: el corte debe ocurrir exactamente al entrar en STOP,
                # antes de DONE/finalize.
                add(
                    "fan.off_at_stop",
                    fan_off == stop,
                    f"fan_off_ms={fan_off},stop_ms={stop}",
                )
                if done > 0:
                    add(
                        "fan.off_before_done",
                        fan_off <= done,
                        f"fan_off_ms={fan_off},done_ms={done}",
                    )
            else:
                add("fan.stop", False, "sin stop_ms (build anterior a R12)")
                # Compatibilidad R11: el corte era en DONE/ERROR.
                if done > 0:
                    add("fan.off_after_done", fan_off >= done, f"done_ms={done},fan_off_ms={fan_off}")
                elif error > 0:
                    add("fan.off_after_error", fan_off >= error, f"error_ms={error},fan_off_ms={fan_off}")
                else:
                    add("fan.off_after_done", False, "sin DONE/ERROR en # fan")
            if race_finish > 0:
                add(
                    "fan.menu_unlock",
                    menu_unlock == race_finish + hold,
                    f"race_finish_ms={race_finish},menu_unlock_ms={menu_unlock},hold_ms={hold}",
                )
                if done > 0:
                    add(
                        "fan.finish_after_done",
                        race_finish >= done,
                        f"race_finish_ms={race_finish},done_ms={done}",
                    )
                elif error > 0:
                    add(
                        "fan.finish_after_error",
                        race_finish >= error,
                        f"race_finish_ms={race_finish},error_ms={error}",
                    )
            elif done > 0:
                add(
                    "fan.menu_unlock",
                    menu_unlock == done + hold,
                    f"done_ms={done},menu_unlock_ms={menu_unlock},hold_ms={hold}",
                )
            elif error > 0:
                add(
                    "fan.menu_unlock",
                    menu_unlock == error + hold,
                    f"error_ms={error},menu_unlock_ms={menu_unlock},hold_ms={hold}",
                )
            else:
                add(
                    "fan.menu_unlock",
                    menu_unlock == fan_off + hold,
                    f"fan_off_ms={fan_off},menu_unlock_ms={menu_unlock},hold_ms={hold}",
                )
            add(
                "fan.menu_after_off",
                fan_off > 0 and menu_unlock >= fan_off,
                f"fan_off_ms={fan_off},menu_unlock_ms={menu_unlock}",
            )
            add(
                "fan.stop_before_menu",
                fan_off > 0 and menu_unlock >= fan_off and (stop == 0 or stop <= menu_unlock),
                f"stop_ms={stop},fan_off_ms={fan_off},menu_unlock_ms={menu_unlock}",
            )
            # El orden cubre los eventos de la maquina de estados. `fan_off`
            # se valida aparte porque en R12 cae en STOP, no al final.
            event_times = [
                get_int(fan, key, 0)
                for key in ("start_ms", "end_ms", "creep_ms", "stop_ms", "done_ms", "error_ms")
            ]
            event_times = [value for value in event_times if value > 0]
            order_ok = bool(event_times) and all(a <= b for a, b in zip(event_times, event_times[1:]))
            add(
                "fan.order",
                order_ok,
                f"t={event_times}" if order_ok else f"tiempos no monotonos: {event_times}",
            )

    # R12: instrumento de los cuatro sensores de marca. `# mark-cal` publica la
    # calibracion y `mark-raw` los flancos; el OR por lado debe ser coherente
    # con `active_bits` (LEFT=0|1, RIGHT=2|3). Solo se exige con
    # `--require-mark-raw`; la captura de produccion no debe llevarlo.
    if require_mark_raw:
        add(
            "mark_raw.present",
            bool(dump.mark_raw),
            f"registros={len(dump.mark_raw)}",
        )
    if dump.mark_raw:
        masks_ok = all(
            record.left == (1 if record.active_bits & 0x03 else 0)
            and record.right == (1 if record.active_bits & 0x0C else 0)
            and (record.rising_bits & ~record.active_bits) == 0
            for record in dump.mark_raw
        )
        add(
            "mark_raw.masks",
            masks_ok,
            f"registros={len(dump.mark_raw)},LEFT=0|1,RIGHT=2|3",
        )
    if require_mark_raw:
        add(
            "mark_cal.present",
            bool(dump.mark_cal),
            "# mark-cal presente" if dump.mark_cal else "sin # mark-cal (build de diagnostico)",
        )
        if dump.mark_cal:
            cal_format = get_int(dump.mark_cal, "format", -1)
            missing = [key for key in MARK_CAL_FIELDS if key not in dump.mark_cal]
            add(
                "mark_cal.format",
                cal_format == MARK_CAL_FORMAT and not missing,
                f"format={cal_format},faltan={','.join(missing) or 'ninguno'}",
            )
    # Review F2 R6 (high, §4): solo un power-on reset (RCC_CSR.PORRSTF) y el
    # modo guardado leido de EEPROM acreditan que el bloque sobrevivio a un
    # apagado. Se exige explicitamente: §2/§7 seleccionan el modo despues del
    # boot y no deben fallar por `boot_values`.
    if require_power_cycle:
        por = get_int(dump.boot, "por", -1)
        add(
            "map.power_cycle",
            por == 1,
            f"por={por},reset_flags={dump.boot.get('reset_flags', 'sin # boot')}",
        )
        if expect_mode != "any" and len(boot_values) == 7:
            expected_boot_mode = 1 if expect_mode == "competition" else 0
            add(
                "map.menu_boot_mode",
                boot_values[4] == expected_boot_mode,
                f"boot_mode={boot_values[4]},esperado={expected_boot_mode}",
            )
    if require_generic_logs:
        add("map.generic_logs", dump.generic_rows > 0, f"filas genericas={dump.generic_rows}")
    if forbid_generic_logs:
        add("map.no_generic_logs", dump.generic_rows == 0, f"filas genericas={dump.generic_rows}")

    if dump.map_info:
        info = dump.map_info[-1]
        info_ok = (
            info.get("result") == "1"
            and info.get("samples") == str(header_samples)
            and info.get("sectors") == str(header_sectors)
            and info.get("crc32") == str(get_int(dump.map_begin, "crc32"))
            and (get_int({"flags": info.get("flags", "0")}, "flags", 0) & MAP_OVERFLOW_FLAGS) == 0
        )
        add("map.info_log", info_ok, f"map-info result={info.get('result')},samples={info.get('samples')}")
        if require_fan:
            # Review R10 (low): `# map-info` debe llevar el mismo FINALIZED que
            # la cabecera. Solo se exige en capturas R11+ (`--require-fan`);
            # la R10 histórica lo imprimia a 0 y no se invalida.
            info_flags = get_int(info, "flags", 0)
            header_flags = get_int(dump.map_begin, "flags", 0)
            add(
                "map.info_flags",
                (info_flags & MAP_FLAG_FINALIZED) == (header_flags & MAP_FLAG_FINALIZED),
                f"info=0x{info_flags:04X},header=0x{header_flags:04X}",
            )
    else:
        add("map.info_log", False, "sin fila map-info")

    for slot in ("encoders_line", "control", "flush_c"):
        value = dump.dwt_moving_max_us.get(slot)
        add(
            f"dwt.{slot}",
            value is not None and value <= MAP_DWT_MAX_US,
            f"{value} us" if value is not None else "sin # dwt",
        )

    return checks, dump


def print_checks(checks: Sequence[Check], assert_mode: bool) -> int:
    failures = 0
    for check in checks:
        if check.passed:
            print(f"ASSERT {check.name}: PASS ({check.detail})")
        else:
            failures += 1
            print(f"ASSERT {check.name}: FAIL ({check.detail})")
    if assert_mode:
        total = len(checks)
        passed = total - failures
        print(f"F2 asserts: {'PASS' if failures == 0 else 'FAIL'} ({passed}/{total})")
    return failures


def f32(value: float) -> float:
    """Redondea al float32 que el firmware guarda en SRAM."""
    return struct.unpack("<f", struct.pack("<f", value))[0]


def build_synthetic_dump(
    path: Path,
    segments: Sequence[tuple[float, float]],
    *,
    intersection: Optional[tuple[int, int]] = (10, 22),
    mode: str = "home",
    generic_logs: bool = True,
    remove_sample: Optional[int] = None,
    swap_sectors: bool = False,
    capacity_samples: int = MAP_CAPACITY_SAMPLES,
    header_samples_override: Optional[int] = None,
    menu_values: Optional[Sequence[int]] = None,
    end_partial_mm: float = 0.0,
    drop_last_sample: bool = False,
    boot_loaded: bool = True,
    boot_values: Optional[Sequence[int]] = None,
    write_boot: bool = True,
    power_on: bool = True,
    fan: Optional[dict[str, object]] = None,
) -> None:
    samples: list[Sample] = [Sample(0, 0.0, 0.0, 0.0)]
    boundaries = [0]
    x = y = theta = 0.0
    for kappa, length_mm in segments:
        steps = int(round(length_mm / MAP_SPACING_MM))
        for _ in range(steps):
            x += MAP_SPACING_MM * math.cos(theta)
            y += MAP_SPACING_MM * math.sin(theta)
            theta += kappa * MAP_SPACING_MM
            samples.append(Sample(len(samples), x, y, theta))
        boundaries.append(len(samples))

    if end_partial_mm > 0.0:
        x += end_partial_mm * math.cos(theta)
        y += end_partial_mm * math.sin(theta)
        samples.append(Sample(len(samples), x, y, theta))
        boundaries[-1] = len(samples)

    # El firmware guarda float32; el dump con %.9g los reconstruye exactos.
    samples = [Sample(index, f32(s.x_mm), f32(s.y_mm), f32(s.theta_rad)) for index, s in enumerate(samples)]

    if remove_sample is not None:
        del samples[remove_sample]
        samples = [Sample(index, s.x_mm, s.y_mm, s.theta_rad) for index, s in enumerate(samples)]
        boundaries = sorted({min(boundary, len(samples)) for boundary in boundaries})
        if len(boundaries) < 2:
            boundaries = [0, len(samples)]

    # END del encoder: la trayectoria de las muestras es de cuerdas, no de
    # arco. El sintetico usa la suma de cuerdas como distancia de END para que
    # `map.last_at_end` no dependa de la formula del arco.
    full_chords = sum(distance(samples[i - 1], samples[i]) for i in range(1, len(samples)))
    end_pose = samples[-1]
    if drop_last_sample:
        # Simula que falta la muestra final: la cabecera conserva la pose de
        # END y la distancia del encoder, pero la ultima fila queda 10 mm antes.
        samples = samples[:-1]
        samples = [Sample(index, s.x_mm, s.y_mm, s.theta_rad) for index, s in enumerate(samples)]
        boundaries = sorted({min(boundary, len(samples)) for boundary in boundaries})
        if len(boundaries) < 2:
            boundaries = [0, len(samples)]

    intervals = [intersection] if intersection else []
    sectors = [reference_sector(boundaries[i], boundaries[i + 1], samples, intervals) for i in range(len(boundaries) - 1)]
    sectors = [sector for sector in sectors if sector is not None]
    if swap_sectors and len(sectors) >= 2:
        sectors[0], sectors[1] = sectors[1], sectors[0]

    start_distance = 50
    end_distance = start_distance + int(round(full_chords))
    samples_header = header_samples_override if header_samples_override is not None else len(samples)
    bytes_used = len(sectors) * MAP_SECTOR_BYTES + samples_header * 12
    if menu_values is None:
        # Orden contractual (ROADMAP 5.2 / D10): 4 = HOME/COMPETITION,
        # 5 = DIGITAL_SENSORS, 6 = RUN_ALGORITHM.
        menu_values = (0, 0, 0, 1, 1 if mode == "competition" else 0, 1, 1)
    if len(menu_values) != 7:
        raise ValueError("menu_values debe tener 7 valores")
    if boot_values is None:
        boot_values = menu_values
    if len(boot_values) != 7:
        raise ValueError("boot_values debe tener 7 valores")

    # Dump sintetico historico: el campo `reserved`/flags de sector es 0. El
    # detector derivado (F2.1/D34) usa 0x0001 y se valida en su propio test.
    sector_flags = [0 for _ in range(len(sectors))]
    flags = MAP_FLAG_FINALIZED | (MAP_FLAG_COMPETITION if mode == "competition" else 0)
    header = MAP_HEADER_STRUCT.pack(
        MAP_MAGIC,
        1,
        MAP_HEADER_BYTES,
        int(MAP_SPACING_MM),
        samples_header,
        len(sectors),
        flags,
        samples[0].x_mm,
        samples[0].y_mm,
        samples[0].theta_rad,
        end_pose.x_mm,
        end_pose.y_mm,
        end_pose.theta_rad,
        250,
        11200,
        bytes_used,
        0,
        b"\x00" * 12,
    )
    sector_bytes = b"".join(
        MAP_SECTOR_STRUCT.pack(
            sector.start,
            sector.end,
            1 if sector.type == "turn" else 0,
            sector.direction,
            sector.length_mm,
            sector.delta_theta_mrad,
            sector.r_min_mm,
            sector.r_mean_mm,
            sector_flags[index] & 0xFFFF,
        )
        for index, sector in enumerate(sectors)
    )
    sample_bytes = b"".join(
        MAP_SAMPLE_STRUCT.pack(sample.x_mm, sample.y_mm, sample.theta_rad) for sample in samples
    )
    # Referencia independiente del firmware: no usa zlib. El self-test valida
    # que `reconstruct_map_crc()` (zlib) obtiene el mismo valor.
    crc = firmware_crc32(
        (
            header[:MAP_HEADER_CRC_OFFSET],
            header[MAP_HEADER_CRC_OFFSET + 4 :],
            sector_bytes,
            sample_bytes,
        )
    )

    def number(value: float) -> str:
        return format(value, ".9g")

    with path.open("w", encoding="utf-8") as handle:
        handle.write("# capture,date=2026-01-01T00:00:00+00:00\n")
        handle.write("# dump,begin,format=1,source=debug_sram,log_debug=0,signal_build=0,records=30,events=2,dropped=0,flush_ok=1\n")
        home_value = menu_values[4]
        handle.write(
            f"# menu-run,values={','.join(str(value) for value in menu_values)},home_competition={home_value},"
            f"boot_loaded={1 if boot_loaded else 0},boot_values={','.join(str(value) for value in boot_values)}\n"
        )
        if fan:
            handle.write("# fan," + ",".join(f"{key}={value}" for key, value in fan.items()) + "\n")
        reset_flags = 0x08000000 if power_on else 0x04000000
        if write_boot:
            handle.write(
                f"# boot,reset_flags=0x{reset_flags:08X},por={1 if power_on else 0},pin=0,"
                f"soft={0 if power_on else 1},iwdg=0,wwdg=0,lpwr=0,bor=0\n"
            )
        handle.write("# robotracer,t,event,flags,distance_mm,line_active,mark_bits,line_error,x_mm,y_mm,theta_rad\n")
        handle.write(f"robotracer,100,{ROBOTRACER_EVENT_START},1,{start_distance},4,0,0,0.00,0.00,0.0000\n")
        if intersection:
            event_distance = start_distance + intersection[0] * int(MAP_SPACING_MM)
            handle.write(f"robotracer,300,{ROBOTRACER_EVENT_INTERSECTION},1,{event_distance},12,0,0,0.00,0.00,0.0000\n")
        handle.write(f"robotracer,6000,{ROBOTRACER_EVENT_END},1,{end_distance},5,0,0,0.00,0.00,0.0000\n")
        handle.write(
            f"# map,begin,format=1,version=1,magic=0x{MAP_MAGIC:08X},header_size={MAP_HEADER_BYTES},"
            f"spacing_mm={int(MAP_SPACING_MM)},valid=1,finalize=1,samples={samples_header},"
            f"sectors={len(sectors)},capacity_samples={capacity_samples},capacity_bytes={MAP_CAPACITY_BYTES},"
            f"bytes_used={bytes_used},start_distance_mm={start_distance},end_distance_mm={end_distance},"
            f"start_x_mm={number(samples[0].x_mm)},start_y_mm={number(samples[0].y_mm)},"
            f"start_theta_rad={number(samples[0].theta_rad)},"
            f"end_x_mm={number(end_pose.x_mm)},end_y_mm={number(end_pose.y_mm)},"
            f"end_theta_rad={number(end_pose.theta_rad)},wheel_scale_centi=250,"
            f"wheel_separation_centi=11200,flags=0x{flags:04X},mode={mode},crc32={crc}\n"
        )
        if intersection:
            handle.write(f"# intersection,0,{intersection[0]},{intersection[1]}\n")
        for sample in samples:
            handle.write(
                f"sample,{sample.index},{number(sample.x_mm)},{number(sample.y_mm)},{number(sample.theta_rad)}\n"
            )
        for index, sector in enumerate(sectors):
            handle.write(
                f"sector,{index},{sector.start},{sector.end},{sector.type},{sector.direction},"
                f"{sector.length_mm},{sector.delta_theta_mrad},{sector.r_min_mm},{sector.r_mean_mm},"
                f"{sector_flags[index]:d}\n"
            )
        handle.write("# map,end,format=1,result=ok\n")
        handle.write("map-info,6000,%d,%d,%d,%d,0x%04X,1,%d,%d\n" % (
            samples_header, len(sectors), crc, capacity_samples, flags, 0 if mode == "home" else 1, bytes_used
        ))
        if generic_logs:
            handle.write("t,target_linear_speed,ideal_linear_speed,measured_linear_speed,ideal_angular_speed,measured_angular_speed,line_offset,battery_voltage\n")
            handle.write("1200,2000,2000,1990.00,0.00,0.00,0,11.90\n")
        handle.write("# dwt,encoders_line,0,0,0,40,19\n")
        handle.write("# dwt,control,0,0,0,45,21\n")
        handle.write("# dwt,flush_c,0,0,0,35,17\n")
        handle.write("# dump,end,format=1,source=debug_sram\n")


def mark_raw_pulses(dump: MapDump) -> list[list[int]]:
    """Distancias de los pulsos por sensor según `rising_bits` (R0)."""
    pulses: list[list[int]] = [[] for _ in range(4)]
    for record in dump.mark_raw:
        for sensor in range(4):
            if record.rising_bits & (1 << sensor):
                pulses[sensor].append(record.distance_mm)
    return pulses


def run_self_test() -> int:
    good_segments = [
        (0.0, 300.0),
        (1.0 / 150.0, 240.0),
        (0.0, 300.0),
        (1.0 / 150.0, 240.0),
        (0.0, 300.0),
    ]
    cases: list[tuple[str, bool, dict]] = []

    with tempfile.TemporaryDirectory(prefix="rmap-selftest-") as tmp:
        tmp_path = Path(tmp)

        def check(name: str, expect_pass: bool, **kwargs) -> None:
            path = tmp_path / f"{name}.csv"
            build_synthetic_dump(path, **kwargs.pop("build"))
            checks, _ = analyze_map(path, **kwargs)
            passed = all(check.passed for check in checks)
            cases.append((name, passed == expect_pass, {}))
            if passed != expect_pass:
                for item in checks:
                    if not item.passed:
                        print(f"self-test {name}: FAIL inesperado en {item.name}: {item.detail}")

        check(
            "good-home",
            True,
            build=dict(segments=good_segments, mode="home", generic_logs=True),
            expect_mode="home",
            require_generic_logs=True,
            require_intersection=True,
            expect_sectors=5,
        )
        check(
            "good-competition",
            True,
            build=dict(segments=good_segments, mode="competition", generic_logs=False),
            expect_mode="competition",
            forbid_generic_logs=True,
            require_intersection=True,
            expect_sectors=5,
        )
        check(
            "good-home-curved-end",
            True,
            build=dict(segments=good_segments, mode="home", generic_logs=True, end_partial_mm=5.0),
            expect_mode="home",
            require_generic_logs=True,
            require_intersection=True,
            expect_sectors=5,
        )
        # Review F2 R3b: el contrato admite un ultimo tramo parcial de 0,1-10 mm;
        # 10,0 mm es el limite y 11,0 mm debe rechazarse (antes se aceptaba hasta 12).
        check(
            "good-last-spacing-10mm",
            True,
            build=dict(segments=good_segments, mode="home", generic_logs=True, end_partial_mm=10.0),
            expect_mode="home",
            require_generic_logs=True,
            require_intersection=True,
            expect_sectors=5,
        )
        check(
            "bad-last-spacing-11mm",
            False,
            build=dict(segments=good_segments, mode="home", generic_logs=True, end_partial_mm=11.0),
            require_track=False,
        )
        check(
            "good-rmean-sentinel",
            True,
            build=dict(
                segments=[(0.0, 300.0), (0.1 / 7000.0, 7000.0), (0.0, 300.0)],
                mode="home",
                generic_logs=True,
            ),
            expect_mode="home",
            require_generic_logs=True,
            require_track=False,
        )
        check(
            "good-menu-dragrace",
            True,
            build=dict(
                segments=good_segments,
                mode="home",
                generic_logs=True,
                menu_values=(0, 0, 0, 1, 0, 1, 2),
            ),
            expect_mode="home",
            require_generic_logs=True,
            require_intersection=True,
            expect_sectors=5,
        )
        check(
            "bad-gap",
            False,
            build=dict(segments=good_segments, remove_sample=50),
            require_track=False,
        )
        check(
            "bad-sector-order",
            False,
            build=dict(segments=good_segments, swap_sectors=True),
            require_track=False,
        )
        check(
            "bad-radius",
            False,
            build=dict(segments=[(0.0, 300.0), (1.0 / 50.0, 240.0), (0.0, 300.0), (1.0 / 150.0, 240.0), (0.0, 300.0)]),
            require_track=False,
        )
        check(
            "bad-radius-60",
            False,
            build=dict(segments=[(0.0, 300.0), (1.0 / 60.0, 240.0), (0.0, 300.0), (1.0 / 150.0, 240.0), (0.0, 300.0)]),
            require_track=False,
        )
        check(
            "bad-capacity",
            False,
            build=dict(segments=good_segments, capacity_samples=MAP_60M_SAMPLES - 1),
            require_track=False,
        )
        check(
            "bad-mode-logs",
            False,
            build=dict(segments=good_segments, mode="competition", generic_logs=True),
            expect_mode="competition",
            forbid_generic_logs=True,
            require_track=False,
        )
        # Vector invalido: digital=2 (el indice 5 es DIGITAL_SENSORS en el
        # contrato final; el indice 4 es HOME/COMPETITION y el 6 RUN_ALGORITHM).
        check(
            "bad-menu-digital",
            False,
            build=dict(
                segments=good_segments,
                mode="home",
                generic_logs=True,
                menu_values=(0, 0, 0, 1, 0, 2, 1),
            ),
            expect_mode="home",
            require_generic_logs=True,
            require_intersection=True,
            expect_sectors=5,
        )
        # Vector invalido: HOME/COMPETITION=2 en el indice 4 (el indice 5 es
        # DIGITAL_SENSORS y debe quedar valido): debe fallar.
        check(
            "bad-menu-home",
            False,
            build=dict(
                segments=good_segments,
                mode="home",
                generic_logs=True,
                menu_values=(0, 0, 0, 1, 2, 1, 0),
            ),
            expect_mode="home",
            require_generic_logs=True,
            require_intersection=True,
            expect_sectors=5,
        )
        # Eliminar el marcador de fin del CSV generado: debe fallar map.end.
        path = tmp_path / "missing-map-end.csv"
        build_synthetic_dump(path, segments=good_segments)
        content = path.read_text(encoding="utf-8").replace("# map,end,format=1,result=ok\n", "")
        path.write_text(content, encoding="utf-8")
        checks, _ = analyze_map(path, require_track=False)
        cases.append(("missing-map-end", not all(check.passed for check in checks), {}))
        if all(check.passed for check in checks):
            print("self-test missing-map-end: FAIL inesperado (map.end ausente pero los asserts pasan)")

        # Falta la muestra final: la cabecera conserva la pose de END y la
        # distancia del encoder; `map.last_at_end` debe detectarlo.
        path = tmp_path / "bad-last-at-end.csv"
        build_synthetic_dump(path, segments=good_segments, mode="home", generic_logs=True, drop_last_sample=True)
        checks, _ = analyze_map(
            path,
            expect_mode="home",
            require_generic_logs=True,
            require_intersection=True,
            expect_sectors=5,
        )
        last_check = next((check for check in checks if check.name == "map.last_at_end"), None)
        cases.append(("bad-last-at-end", last_check is not None and not last_check.passed, {}))
        if last_check is None or last_check.passed:
            print("self-test bad-last-at-end: FAIL inesperado (falta la muestra final pero pasa)")

        # Sector con delta redondeado a 0 y direction=1: el formato exige
        # direction=0; el analizador debe rechazarlo.
        path = tmp_path / "bad-direction-zero.csv"
        build_synthetic_dump(path, segments=good_segments)
        lines = path.read_text(encoding="utf-8").splitlines(keepends=True)
        for position, line in enumerate(lines):
            if line.startswith("sector,0,"):
                parts = line.strip().split(",")
                parts[4] = "turn"
                parts[5] = "1"
                parts[7] = "0"
                parts[8] = "0"
                parts[9] = "0"
                lines[position] = ",".join(parts) + "\n"
                break
        path.write_text("".join(lines), encoding="utf-8")
        checks, _ = analyze_map(path, require_track=False)
        types_check = next((check for check in checks if check.name == "map.sector_types"), None)
        cases.append(("bad-direction-zero", types_check is not None and not types_check.passed, {}))
        if types_check is None or types_check.passed:
            print("self-test bad-direction-zero: FAIL inesperado (delta=0 con direction=1 pasa)")

        # Review F2 R4 (high): si el firmware registro eventos INTERSECTION
        # pero el dump no trae ventanas, el instrumento debe fallar aunque no
        # se pase --require-intersection.
        path = tmp_path / "bad-intersection-event.csv"
        build_synthetic_dump(path, segments=good_segments)
        content = path.read_text(encoding="utf-8")
        content = "\n".join(
            line for line in content.splitlines() if not line.startswith("# intersection,")
        ) + "\n"
        path.write_text(content, encoding="utf-8")
        checks, _ = analyze_map(path, require_track=False)
        event_check = next((check for check in checks if check.name == "map.intersection_events"), None)
        cases.append(("bad-intersection-event", event_check is not None and not event_check.passed, {}))
        if event_check is None or event_check.passed:
            print("self-test bad-intersection-event: FAIL inesperado (evento sin ventana pasa)")

        # Review F2 R4 (low): el CRC debe recalcularse desde la cabecera, la
        # tabla y las muestras; un byte alterado en el CSV debe delatarlo.
        path = tmp_path / "bad-crc-recomputed.csv"
        build_synthetic_dump(path, segments=good_segments)
        lines = path.read_text(encoding="utf-8").splitlines(keepends=True)
        for position, line in enumerate(lines):
            if line.startswith("sample,12,"):
                parts = line.strip().split(",")
                parts[2] = f"{float(parts[2]) + 1.0:.9g}"
                lines[position] = ",".join(parts) + "\n"
                break
        path.write_text("".join(lines), encoding="utf-8")
        checks, _ = analyze_map(path, require_track=False)
        crc_check = next((check for check in checks if check.name == "map.crc32_recomputed"), None)
        cases.append(("bad-crc-recomputed", crc_check is not None and not crc_check.passed, {}))
        if crc_check is None or crc_check.passed:
            print("self-test bad-crc-recomputed: FAIL inesperado (CRC alterado pasa)")

        # §4: sin la copia leida de EEPROM al arrancar no se puede acreditar
        # que el bloque de 7 palabras sobrevive al power cycle.
        path = tmp_path / "bad-boot-menu.csv"
        build_synthetic_dump(path, segments=good_segments, boot_loaded=False)
        checks, _ = analyze_map(path, require_track=False)
        boot_check = next((check for check in checks if check.name == "map.menu_boot"), None)
        cases.append(("bad-boot-menu", boot_check is not None and not boot_check.passed, {}))
        if boot_check is None or boot_check.passed:
            print("self-test bad-boot-menu: FAIL inesperado (sin boot_loaded pasa)")

        # Review F2 R6 (high, §4): el modo leido de EEPROM al arrancar debe ser
        # el que se captura; un boot_values[4] distinto debe fallar aunque los
        # rangos sean validos.
        check(
            "good-boot-mode",
            True,
            build=dict(segments=good_segments, mode="competition", generic_logs=False),
            expect_mode="competition",
            forbid_generic_logs=True,
            require_power_cycle=True,
            require_track=False,
        )
        check(
            "bad-boot-mode",
            False,
            build=dict(
                segments=good_segments,
                mode="competition",
                generic_logs=False,
                boot_values=(0, 0, 0, 1, 0, 1, 1),
            ),
            expect_mode="competition",
            forbid_generic_logs=True,
            require_power_cycle=True,
            require_track=False,
        )

        # Review F2 R6 (high, §4): solo un power-on reset (PORRSTF) acredita
        # que el bloque sobrevivio a un apagado; un reset no basta.
        check(
            "good-power-cycle",
            True,
            build=dict(segments=good_segments),
            require_power_cycle=True,
            require_track=False,
        )
        check(
            "bad-power-cycle",
            False,
            build=dict(segments=good_segments, power_on=False),
            require_power_cycle=True,
            require_track=False,
        )

        # D29/R8: el volcado de produccion no lleva `mark-raw` ni los
        # diagnosticos retirados (`# map,falling`/`# map,duplicates`/`# boot`).
        check(
            "good-clean-logs",
            True,
            build=dict(segments=good_segments, write_boot=False),
            require_clean_logs=True,
            require_track=False,
        )
        path = tmp_path / "bad-clean-mark-raw.csv"
        build_synthetic_dump(path, segments=good_segments, write_boot=False)
        content = path.read_text(encoding="utf-8").replace(
            "# map,end,format=1,result=ok\n",
            "mark-raw,100,50,1,2,3,4,1,2,3,4,0x02,0x02,1,0,0\n"
            "# map,end,format=1,result=ok\n",
        )
        path.write_text(content, encoding="utf-8")
        checks, _ = analyze_map(path, require_clean_logs=True, require_track=False)
        clean_check = next((check for check in checks if check.name == "map.logs_clean"), None)
        cases.append(("bad-clean-mark-raw", clean_check is not None and not clean_check.passed, {}))
        if clean_check is None or clean_check.passed:
            print("self-test bad-clean-mark-raw: FAIL inesperado (mark-raw pasa)")

        path = tmp_path / "bad-clean-legacy.csv"
        build_synthetic_dump(path, segments=good_segments, write_boot=False)
        content = path.read_text(encoding="utf-8").replace(
            "# map,end,format=1,result=ok\n",
            "# map,duplicates,sector_marks=1,last_distance_mm=50\n"
            "# map,end,format=1,result=ok\n",
        )
        path.write_text(content, encoding="utf-8")
        checks, _ = analyze_map(path, require_clean_logs=True, require_track=False)
        clean_check = next((check for check in checks if check.name == "map.logs_clean"), None)
        cases.append(("bad-clean-legacy", clean_check is not None and not clean_check.passed, {}))
        if clean_check is None or clean_check.passed:
            print("self-test bad-clean-legacy: FAIL inesperado (diagnostico retirado pasa)")

        checks, _ = analyze_map(tmp_path / "good-home.csv", require_clean_logs=True, require_track=False)
        clean_check = next((check for check in checks if check.name == "map.logs_clean"), None)
        cases.append(("bad-clean-boot", clean_check is not None and not clean_check.passed, {}))
        if clean_check is None or clean_check.passed:
            print("self-test bad-clean-boot: FAIL inesperado (# boot de produccion pasa)")

        # D29/R8: los duplicados se derivan de indices repetidos de la tabla.
        duplicate_path = tmp_path / "duplicates.csv"
        build_synthetic_dump(duplicate_path, segments=good_segments, write_boot=False)
        lines = duplicate_path.read_text(encoding="utf-8").splitlines(keepends=True)
        for position, line in enumerate(lines):
            if line.startswith("sector,2,"):
                parts = line.strip().split(",")
                parts[3] = parts[2]  # start == end: frontera no representable
                lines[position] = ",".join(parts) + "\n"
                break
        duplicate_path.write_text("".join(lines), encoding="utf-8")
        duplicates = derive_duplicate_sectors(parse_dump(duplicate_path))
        cases.append(("derive-duplicates", 2 in duplicates, {}))
        if 2 not in duplicates:
            print(f"self-test derive-duplicates: FAIL inesperado (duplicados={duplicates})")

        # Review F2 R6 (low): sin ventanas hay que declarar explicitamente que
        # la pista no tiene cruces; el silencio no puede pasar como PASS.
        check(
            "bad-no-intersection",
            False,
            build=dict(segments=good_segments, intersection=None),
            require_track=False,
        )
        check(
            "good-no-intersection",
            True,
            build=dict(segments=good_segments, intersection=None),
            expect_no_intersection=True,
            require_track=False,
        )

        # Review F2 R6 (low): R_mean < R_min en una curva debe detectarse
        # (la comprobacion anterior estaba en un elif inalcanzable).
        path = tmp_path / "bad-rmean-lt-rmin.csv"
        build_synthetic_dump(path, segments=good_segments)
        lines = path.read_text(encoding="utf-8").splitlines(keepends=True)
        for position, line in enumerate(lines):
            if line.startswith("sector,1,"):
                parts = line.strip().split(",")
                parts[8] = "500"
                parts[9] = "100"
                lines[position] = ",".join(parts) + "\n"
                break
        path.write_text("".join(lines), encoding="utf-8")
        checks, _ = analyze_map(path, require_track=False)
        types_check = next((check for check in checks if check.name == "map.sector_types"), None)
        cases.append(("bad-rmean-lt-rmin", types_check is not None and not types_check.passed, {}))
        if types_check is None or types_check.passed:
            print("self-test bad-rmean-lt-rmin: FAIL inesperado (R_mean<R_min pasa)")

        # R9 (low): la ventana de cruce es semiabierta [start,end), igual que
        # `map_window_intersects()` del firmware. Una frontera en `start` esta
        # dentro del cruce; en `end` no.
        path = tmp_path / "bad-boundary-at-crossing-start.csv"
        build_synthetic_dump(path, segments=good_segments, intersection=(31, 43))
        checks, _ = analyze_map(path, require_track=False)
        boundary_check = next(
            (check for check in checks if check.name == "map.sector_no_intersection"), None
        )
        cases.append(
            (
                "bad-boundary-at-crossing-start",
                boundary_check is not None and not boundary_check.passed,
                {},
            )
        )
        if boundary_check is None or boundary_check.passed:
            print("self-test bad-boundary-at-crossing-start: FAIL inesperado (frontera en start pasa)")

        path = tmp_path / "good-boundary-at-crossing-end.csv"
        build_synthetic_dump(path, segments=good_segments, intersection=(19, 31))
        checks, _ = analyze_map(path, require_track=False)
        boundary_check = next(
            (check for check in checks if check.name == "map.sector_no_intersection"), None
        )
        cases.append(
            (
                "good-boundary-at-crossing-end",
                boundary_check is not None and boundary_check.passed,
                {},
            )
        )
        if boundary_check is None or not boundary_check.passed:
            print("self-test good-boundary-at-crossing-end: FAIL inesperado (frontera en end falla)")

        # D26: misma estructura en HOME/COMPETITION. Dos vueltas con la misma
        # pista y una muestra final distinta (1 de ~140) deben pasar; un mapa con
        # otro numero de sectores debe fallar.
        home_path = tmp_path / "d26-home.csv"
        competition_path = tmp_path / "d26-competition.csv"
        build_synthetic_dump(home_path, segments=good_segments, mode="home", generic_logs=True, end_partial_mm=5.0)
        build_synthetic_dump(
            competition_path, segments=good_segments, mode="competition", generic_logs=False, end_partial_mm=0.0
        )
        d26_good = compare_structure(parse_dump(home_path), parse_dump(competition_path))
        cases.append(("good-d26-structure", d26_good.passed, {}))
        if not d26_good.passed:
            print(f"self-test good-d26-structure: FAIL inesperado: {d26_good.detail}")

        other_path = tmp_path / "d26-other-route.csv"
        build_synthetic_dump(
            other_path,
            segments=[(0.0, 300.0), (1.0 / 150.0, 240.0), (0.0, 300.0)],
            mode="home",
            generic_logs=True,
        )
        d26_bad = compare_structure(parse_dump(home_path), parse_dump(other_path))
        cases.append(("bad-d26-structure", not d26_bad.passed, {}))
        if d26_bad.passed:
            print("self-test bad-d26-structure: FAIL inesperado (rutas distintas con la misma estructura)")

        # R11/R12: timeline del ventilador/menu. `# fan` es aditivo; las
        # capturas sin el siguen pasando si no se exige con --require-fan.
        # R12 (D32): el PWM se corta al entrar en STOP y el menu se desbloquea
        # hold_ms despues de DONE/ERROR.
        fan_good = {
            "format": 2,
            "start_ms": 100,
            "end_ms": 6000,
            "creep_ms": 6300,
            "stop_ms": 6400,
            "done_ms": 6600,
            "error_ms": 0,
            "fan_off_ms": 6400,
            "race_finish_ms": 6600,
            "menu_unlock_ms": 7600,
            "hold_ms": 1000,
            "fan_target_stop": 45,
            "fan_ideal_stop": 45,
            "fan_target_done": 0,
            "fan_ideal_done": 0,
            "fan_target_off": 0,
            "fan_ideal_off": 0,
            "stop_to_fan_off_ms": 0,
            "stop_to_done_ms": 200,
            "fan_off_to_done_ms": 200,
            "stop_to_menu_ms": 1200,
        }
        check(
            "good-fan-timeline",
            True,
            build=dict(segments=good_segments, fan=fan_good),
            require_fan=True,
            require_track=False,
        )
        check(
            "bad-fan-not-off-at-stop",
            False,
            build=dict(segments=good_segments, fan={**fan_good, "fan_off_ms": 6600}),
            require_fan=True,
            require_track=False,
        )
        check(
            "bad-fan-stop-pwm-on",
            False,
            build=dict(segments=good_segments, fan={**fan_good, "fan_ideal_stop": 0}),
            require_fan=True,
            require_track=False,
        )
        check(
            "bad-fan-menu-before-stop",
            False,
            build=dict(segments=good_segments, fan={**fan_good, "menu_unlock_ms": 6500}),
            require_fan=True,
            require_track=False,
        )
        check(
            "bad-fan-pwm-on",
            False,
            build=dict(segments=good_segments, fan={**fan_good, "fan_ideal_off": 50}),
            require_fan=True,
            require_track=False,
        )
        check(
            "bad-fan-missing",
            False,
            build=dict(segments=good_segments),
            require_fan=True,
            require_track=False,
        )
        check(
            "good-fan-legacy",
            True,
            build=dict(segments=good_segments),
            require_fan=False,
            require_track=False,
        )

        # R12: `# mark-cal` solo existe en el build de diagnostico de marcas;
        # no puede aparecer en un volcado de produccion (`--require-clean-logs`).
        path = tmp_path / "bad-clean-mark-cal.csv"
        build_synthetic_dump(path, segments=good_segments, write_boot=False)
        content = path.read_text(encoding="utf-8").replace(
            "# map,end,format=1,result=ok\n",
            "# mark-cal,format=1,thr0=3009,thr1=3473,thr2=2776,thr3=3251,"
            "min0=100,min1=100,min2=100,min3=100,max0=4000,max1=4000,max2=4000,max3=4000\n"
            "# map,end,format=1,result=ok\n",
        )
        path.write_text(content, encoding="utf-8")
        checks, _ = analyze_map(path, require_clean_logs=True, require_track=False)
        clean_check = next((check for check in checks if check.name == "map.logs_clean"), None)
        cases.append(("bad-clean-mark-cal", clean_check is not None and not clean_check.passed, {}))
        if clean_check is None or clean_check.passed:
            print("self-test bad-clean-mark-cal: FAIL inesperado (# mark-cal pasa)")

        # R12: instrumento de los cuatro sensores. `# mark-cal` publica los
        # umbrales y `mark-raw` los flancos; el OR por lado debe ser coherente
        # con `active_bits` (LEFT=0|1, RIGHT=2|3).
        mark_cal_line = (
            "# mark-cal,format=1,thr0=3009,thr1=3473,thr2=2776,thr3=3251,"
            "min0=100,min1=100,min2=100,min3=100,max0=4000,max1=4000,max2=4000,max3=4000\n"
        )
        mark_raw_lines = (
            "mark-raw,100,50,3000,3001,100,100,1,1,0,0,0x03,0x03,1,0,0\n"
            "mark-raw,200,100,100,100,3000,3001,0,0,1,1,0x0C,0x0C,0,1,0\n"
        )
        path = tmp_path / "good-mark-raw.csv"
        build_synthetic_dump(path, segments=good_segments, write_boot=False)
        content = path.read_text(encoding="utf-8").replace(
            "# map,end,format=1,result=ok\n",
            mark_cal_line + mark_raw_lines + "# map,end,format=1,result=ok\n",
        )
        path.write_text(content, encoding="utf-8")
        checks, _ = analyze_map(path, require_track=False, require_mark_raw=True)
        cases.append(("good-mark-raw", all(check.passed for check in checks), {}))
        if not all(check.passed for check in checks):
            for item in checks:
                if not item.passed:
                    print(f"self-test good-mark-raw: FAIL inesperado en {item.name}: {item.detail}")

        path = tmp_path / "bad-mark-raw-masks.csv"
        build_synthetic_dump(path, segments=good_segments, write_boot=False)
        content = path.read_text(encoding="utf-8").replace(
            "# map,end,format=1,result=ok\n",
            mark_cal_line
            + "mark-raw,100,50,3000,3001,100,100,1,1,0,0,0x03,0x03,0,0,0\n"
            + "# map,end,format=1,result=ok\n",
        )
        path.write_text(content, encoding="utf-8")
        checks, _ = analyze_map(path, require_track=False, require_mark_raw=True)
        masks_check = next((check for check in checks if check.name == "mark_raw.masks"), None)
        cases.append(("bad-mark-raw-masks", masks_check is not None and not masks_check.passed, {}))
        if masks_check is None or masks_check.passed:
            print("self-test bad-mark-raw-masks: FAIL inesperado (left incoherente pasa)")

        path = tmp_path / "bad-mark-raw-missing-cal.csv"
        build_synthetic_dump(path, segments=good_segments, write_boot=False)
        content = path.read_text(encoding="utf-8").replace(
            "# map,end,format=1,result=ok\n",
            mark_raw_lines + "# map,end,format=1,result=ok\n",
        )
        path.write_text(content, encoding="utf-8")
        checks, _ = analyze_map(path, require_track=False, require_mark_raw=True)
        cal_check = next((check for check in checks if check.name == "mark_cal.present"), None)
        cases.append(
            ("bad-mark-raw-missing-cal", cal_check is not None and not cal_check.passed, {})
        )
        if cal_check is None or cal_check.passed:
            print("self-test bad-mark-raw-missing-cal: FAIL inesperado (sin # mark-cal pasa)")

    failed = [name for name, ok, _ in cases if not ok]
    if failed:
        print(f"self-test: FAIL ({', '.join(failed)})")
        return 1
    print(
        f"self-test: PASS ({len(cases)} casos: mapa bueno HOME/COMPETITION, "
        "END parcial curvo, ultimo tramo 10/11 mm, R_mean no representable, "
        "muestra final ausente, menu RUN_DRAGRACE (indice 6), HOME invalido "
        "(indice 4), DIGITAL invalido (indice 5), delta=0 con direction, hueco, "
        "orden, radio 50/60 mm, capacidad, modo, D26, CRC recalculado, evento "
        "INTERSECTION sin ventana, boot de EEPROM (modo y power cycle), "
        "ausencia explicita de cruces, R_mean<R_min, frontera en cruce "
        "semiabierto (inicio/fin), logs limpios D29 (mark-raw/legacy/boot), "
        "duplicados derivados de indices, timeline ventilador/menu R11/R12 "
        "(corte en STOP) y mark-raw/mark-cal R12"
    )
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="Analiza el CSV del mapa de Robotracer (F2).")
    parser.add_argument("csv", nargs="?", type=Path, help="volcado CSV de DEBUG_SRAM")
    parser.add_argument("--assert-f2", action="store_true", help="ejecuta los asserts de la fase F2")
    parser.add_argument("--self-test", action="store_true", help="valida el analizador con mapas sinteticos")
    parser.add_argument("--expect-mode", choices=("any", "home", "competition"), default="any")
    parser.add_argument("--require-generic-logs", action="store_true", help="HOME: exige control/odometria")
    parser.add_argument("--forbid-generic-logs", action="store_true", help="COMPETITION: prohibe control/odometria")
    parser.add_argument("--expect-sectors", type=int, default=None)
    parser.add_argument("--min-straights", type=int, default=2)
    parser.add_argument("--min-turns", type=int, default=2)
    parser.add_argument("--no-track", action="store_true", help="no exige >=2 rectas/>=2 curvas")
    parser.add_argument("--require-intersection", action="store_true")
    parser.add_argument(
        "--expect-no-intersection",
        action="store_true",
        help="declara que la pista no tiene cruces (sin esto, 0 ventanas es FAIL)",
    )
    parser.add_argument(
        "--require-power-cycle",
        action="store_true",
        help="diagnostico F3: exige # boot con PORRSTF=1 (no se emite en produccion R8)",
    )
    parser.add_argument(
        "--require-clean-logs",
        action="store_true",
        help="D29/R8: exige volcado sin mark-raw, # map,falling/duplicates ni # boot",
    )
    parser.add_argument(
        "--require-fan",
        action="store_true",
        help="R11: exige la cabecera # fan con el timeline ventilador/menu",
    )
    parser.add_argument(
        "--require-mark-raw",
        action="store_true",
        help="R12: exige mark-raw y # mark-cal para evidenciar los cuatro sensores",
    )
    parser.add_argument("--d26-with", type=Path, default=None, help="CSV de referencia para el assert D26 (HOME vs COMPETITION)")
    parser.add_argument("--json", action="store_true", help="salida JSON")
    args = parser.parse_args()

    if args.self_test:
        return run_self_test()
    if args.csv is None:
        parser.error("falta el CSV (o usa --self-test)")

    checks, dump = analyze_map(
        args.csv,
        expect_mode=args.expect_mode,
        require_generic_logs=args.require_generic_logs,
        forbid_generic_logs=args.forbid_generic_logs,
        expect_sectors=args.expect_sectors,
        min_straights=args.min_straights,
        min_turns=args.min_turns,
        require_track=args.assert_f2 and not args.no_track,
        require_intersection=args.require_intersection,
        expect_no_intersection=args.expect_no_intersection,
        require_power_cycle=args.require_power_cycle,
        require_clean_logs=args.require_clean_logs,
        require_fan=args.require_fan,
        require_mark_raw=args.require_mark_raw,
    )

    if args.d26_with is not None:
        checks.append(compare_structure(parse_dump(args.d26_with), dump))

    if args.json:
        payload = {
            "checks": [{"name": c.name, "passed": c.passed, "detail": c.detail} for c in checks],
            "failures": [c.name for c in checks if not c.passed],
            "samples": len(dump.samples),
            "sectors": len(dump.sectors),
            "mode": dump.map_begin.get("mode"),
            "generic_rows": dump.generic_rows,
            "falling": dump.map_falling,
            "fan": dump.fan,
            "sector_flags": [sector.flags for sector in dump.sectors],
            "duplicates_derived": derive_duplicate_sectors(dump),
            "mark_raw_records": len(dump.mark_raw),
            "mark_raw_pulses": mark_raw_pulses(dump),
            "mark_cal": dump.mark_cal,
            "mark_raw": [
                {
                    "t": record.timestamp_ms,
                    "distance_mm": record.distance_mm,
                    "raw": list(record.raw),
                    "calibrated": list(record.calibrated),
                    "active_bits": record.active_bits,
                    "rising_bits": record.rising_bits,
                    "blanked": record.blanked,
                }
                for record in dump.mark_raw
            ],
        }
        print(json.dumps(payload, indent=2))
    else:
        print(f"Mapa: samples={len(dump.samples)}, sectors={len(dump.sectors)}, mode={dump.map_begin.get('mode')}")
        if dump.samples:
            gaps = [distance(dump.samples[i - 1], dump.samples[i]) for i in range(1, len(dump.samples))]
            print(f"Espaciado: min={min(gaps):.2f} mm, max={max(gaps):.2f} mm")
        table = sector_table(dump)
        if table:
            print("Tabla por sector (D25):")
            for line in table:
                print(line)
        if dump.map_duplicates:
            duplicates = get_int(dump.map_duplicates, "sector_marks", 0)
            if duplicates > 0:
                print(
                    f"Fronteras duplicadas (legacy {duplicates}, "
                    f"ultima={get_int(dump.map_duplicates, 'last_distance_mm', 0)} mm)"
                )
        derived_duplicates = derive_duplicate_sectors(dump)
        if derived_duplicates:
            print(f"Duplicados derivados de indices: sectores {derived_duplicates}")
        if dump.mark_raw:
            pulses = mark_raw_pulses(dump)
            print(f"Mark-raw: registros={len(dump.mark_raw)}; pulsos m0..m3={[len(p) for p in pulses]}")
            for sensor, distances in enumerate(pulses):
                if distances:
                    print(f"  mark{sensor}: {len(distances)} pulsos distancias={distances}")
        failures = print_checks(checks, args.assert_f2)
        return 1 if (args.assert_f2 and failures) else 0

    failures = sum(1 for c in checks if not c.passed)
    return 1 if (args.assert_f2 and failures) else 0


if __name__ == "__main__":
    sys.exit(main())

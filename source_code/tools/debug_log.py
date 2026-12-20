#!/usr/bin/env python3
"""Parser del volcado completo de debug (F1).

Lee el stream serie o un fichero (raw o filtrado) y modela **todos** los bloques
del volcado de ``main``: ``control``, ``control_debug``, ``odometry``,
``odometry_debug``, ``barometer``, ``barometer_debug``, ``macroarray``,
``yaw_step``, ``ekf_input`` y ``other``, además de los eventos ``robotracer`` y
los metadatos ``# capture``/``# dump``/``# map``.

No modifica ``tools/parse_odometry_log.py`` ni el overlay: es el parser del
dashboard. La clasificación es por **nombre de campo**, no por posición, para
tolerar cabeceras corruptas y macroarrays de 10 columnas.

Uso:
    python3 tools/debug_log.py <volcado>          # inventario
    python3 tools/debug_log.py --self-test

API:
    parse_stream(lines) -> DebugLog
    parse_file(path) -> DebugLog
    classify_header(cols) -> str | None
"""

from __future__ import annotations

import argparse
import math
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterable, Optional, Sequence

TOOLS_DIR = Path(__file__).resolve().parent
FIXTURE = TOOLS_DIR / "fixtures" / "debug_stream.txt"
RTMAP_FIXTURE = TOOLS_DIR / "fixtures" / "rtmap_stream.txt"

CONTROL_FAMILY = "control"
ODOMETRY_FAMILY = "odometry"
BAROMETER_FAMILY = "barometer"
FAMILIES = (CONTROL_FAMILY, ODOMETRY_FAMILY, BAROMETER_FAMILY)

# D5: se prefiere el bloque debug sobre el light.
RANK = {
    "control": 0,
    "control_debug": 1,
    "odometry": 0,
    "odometry_debug": 1,
    "barometer": 0,
    "barometer_debug": 1,
}

# D6: prioridad de la fuente única de `line_offset`.
LINE_OFFSET_PRIORITY = ("control_debug", "control", "odometry_debug", "odometry")

# Marcadores tolerantes a prefijos de basura (misma idea que
# `_marker_payload` de `parse_odometry_log.py:436-446`).
MARKERS = (
    ("# capture,", "capture"),
    ("# dump,begin,", "dump_begin"),
    ("# dump,end", "dump_end"),
    ("# map,begin,", "map_begin"),
    ("# map,end", "map_end"),
)

MAP_DATA_PREFIXES = ("sample,", "sector,", "map-info,")

PANEL_ORDER = (
    "pose",
    "linear-speed",
    "wheel-speed",
    "angular-speed",
    "line-offset",
    "battery",
    "pwm",
    "slip-gyro",
    "heading",
    "pressure",
    "suction",
    "fan",
    "temperature",
    "ambient",
    "rtmap-map",
    "rtmap-profile",
    "rtmap-sectors-table",
)

RT_SECTOR_FLAG_TURN = 0x0001
RT_SECTOR_FLAG_LEFT = 0x0002
RT_SECTOR_FLAG_RIGHT = 0x0004
RT_SECTOR_FLAG_FORCED_STRAIGHT = 0x0008
RTMAP_PANELS = (
    "rtmap-map",
    "rtmap-profile",
    "rtmap-sectors-table",
)


@dataclass
class Block:
    index: int
    kind: str
    family: Optional[str]
    header: tuple[str, ...]
    data: dict[str, list[float]] = field(default_factory=dict)
    header_line: int = 0
    terminated: bool = False
    truncated_rows: int = 0

    def samples(self) -> int:
        return len(self.data.get("t", ()))

    def span_ms(self) -> float:
        times = self.data.get("t")
        if not times or len(times) < 2:
            return 0.0
        return times[-1] - times[0]

    def has(self, *names: str) -> bool:
        return self.samples() >= 2 and all(name in self.data for name in names)


@dataclass
class Event:
    t_ms: float
    event: int
    distance_mm: Optional[float]
    source: str


@dataclass
class RtMap:
    valid: bool = False
    header_present: bool = False
    header: dict[str, int | float | str] = field(default_factory=dict)
    sectors: list[dict[str, int | str]] = field(default_factory=list)
    points: list[dict[str, int | float]] = field(default_factory=list)
    terminated: bool = False
    sector_header_present: bool = False
    point_header_present: bool = False
    orphan_rows: int = 0
    truncated_rows: int = 0
    warnings: list[str] = field(default_factory=list)

    def has_data(self) -> bool:
        return bool(self.sectors or self.points)


@dataclass
class DebugLog:
    blocks: list[Block] = field(default_factory=list)
    events: list[Event] = field(default_factory=list)
    rtmap: RtMap = field(default_factory=RtMap)
    meta: dict[str, dict[str, str]] = field(default_factory=dict)
    total_lines: int = 0
    comments: int = 0
    metadata_lines: int = 0
    ignored_lines: int = 0
    discarded_lines: int = 0
    has_dump_end: bool = False

    # ── Selección ──────────────────────────────────────────────────────────
    def _longest(self, kind: str, min_samples: int = 2) -> Optional[Block]:
        candidates = [
            block
            for block in self.blocks
            if block.kind == kind and block.samples() >= min_samples
        ]
        if not candidates:
            return None
        return max(
            candidates,
            key=lambda block: (block.samples(), block.span_ms(), -block.index),
        )

    def select(self, family: str) -> Optional[Block]:
        candidates = [
            block
            for block in self.blocks
            if block.family == family and block.samples() >= 2
        ]
        if not candidates:
            return None
        return max(
            candidates,
            key=lambda block: (
                RANK.get(block.kind, 0),
                block.samples(),
                block.span_ms(),
                -block.index,
            ),
        )

    def line_offset(self) -> Optional[tuple[Block, str]]:
        for kind in LINE_OFFSET_PRIORITY:
            block = self._longest(kind)
            if block is not None and "line_offset" in block.data:
                return block, kind
        return None

    def macroarray(self) -> Optional[Block]:
        candidates = [
            block
            for block in self.blocks
            if block.kind == "macroarray" and block.samples() >= 2
        ]
        if not candidates:
            return None
        return max(
            candidates, key=lambda block: (block.samples(), -block.index)
        )

    def selected_blocks(self) -> list[Block]:
        chosen = []
        for family in FAMILIES:
            block = self.select(family)
            if block is not None:
                chosen.append(block)
        return chosen

    # ── Paneles disponibles (única fuente de verdad) ───────────────────────
    def panels(self) -> list[str]:
        control = self.select(CONTROL_FAMILY)
        odometry = self.select(ODOMETRY_FAMILY)
        macro = self.macroarray()
        names: list[str] = []

        if odometry is not None and odometry.has("pos_x", "pos_y"):
            names.append("pose")

        linear = False
        if control is not None and any(
            name in control.data
            for name in (
                "target_linear_speed",
                "ideal_linear_speed",
                "measured_linear_speed",
            )
        ):
            linear = True
        if odometry is not None and odometry.has("linear_speed"):
            linear = True
        if (
            odometry is not None
            and odometry.kind == "odometry_debug"
            and odometry.has("encoder_v")
        ):
            linear = True
        if linear:
            names.append("linear-speed")

        wheel = False
        if (
            control is not None
            and control.kind == "control_debug"
            and control.has("left_measured_linear_speed", "right_measured_linear_speed")
        ):
            wheel = True
        elif (
            odometry is not None
            and odometry.kind == "odometry_debug"
            and odometry.has("left_speed", "right_speed")
        ):
            wheel = True
        if wheel:
            names.append("wheel-speed")

        angular = False
        if control is not None and any(
            name in control.data
            for name in ("ideal_angular_speed", "measured_angular_speed")
        ):
            angular = True
        if odometry is not None and (
            "angular_speed" in odometry.data
            or "encoder_omega" in odometry.data
            or "gyro_rate" in odometry.data
        ):
            angular = True
        if angular:
            names.append("angular-speed")

        if self.line_offset() is not None:
            names.append("line-offset")

        if (control is not None and control.has("battery_voltage")) or (
            macro is not None and macro.has("battery_mv")
        ):
            names.append("battery")

        if (
            control is not None
            and control.kind == "control_debug"
            and control.has("pwm_left", "pwm_right")
        ):
            names.append("pwm")

        if (
            odometry is not None
            and odometry.kind == "odometry_debug"
            and any(
                name in odometry.data
                for name in ("gyro_rate", "encoder_omega", "gyro_bias")
            )
        ):
            names.append("slip-gyro")

        if odometry is not None and odometry.has("angle"):
            names.append("heading")

        barometer = self.select(BAROMETER_FAMILY)
        if barometer is not None:
            if barometer.has("pressure_pa"):
                names.append("pressure")
            if barometer.has("suction_grams"):
                names.append("suction")
            if barometer.has("fan_speed"):
                names.append("fan")
            if barometer.has("temperature_c"):
                names.append("temperature")
            if barometer.kind == "barometer_debug" and barometer.has(
                "ambient_pa", "delta_pa"
            ):
                names.append("ambient")

        if self.rtmap.valid:
            if self.rtmap.points or self.rtmap.sectors:
                names.extend(("rtmap-map", "rtmap-profile"))
            if self.rtmap.sectors:
                names.append("rtmap-sectors-table")

        return [name for name in PANEL_ORDER if name in names]

    # ── Inventario ─────────────────────────────────────────────────────────
    def inventory_lines(self) -> list[str]:
        selected = {id(block) for block in self.selected_blocks()}
        lines = [
            "# inventory,blocks={},discarded_lines={},comments={},"
            "metadata_lines={},ignored_lines={},dump_complete={}".format(
                len(self.blocks),
                self.discarded_lines,
                self.comments,
                self.metadata_lines,
                self.ignored_lines,
                int(self.has_dump_end),
            )
        ]
        for block in self.blocks:
            times = block.data.get("t", [])
            t0 = times[0] if times else 0.0
            t1 = times[-1] if times else 0.0
            lines.append(
                "# block,index={},kind={},family={},header_line={},samples={},"
                "fields={},t0_ms={},t1_ms={},terminated={},truncated={},"
                "selected={}".format(
                    block.index,
                    block.kind,
                    block.family or "None",
                    block.header_line,
                    block.samples(),
                    len(block.header),
                    _fmt_ms(t0),
                    _fmt_ms(t1),
                    int(block.terminated),
                    block.truncated_rows,
                    int(id(block) in selected),
                )
            )
        robotracer = sum(1 for event in self.events if event.source == "robotracer")
        map_events = [event for event in self.events if event.source == "map"]
        map_start_end = int(
            any(event.event == 1 for event in map_events)
            and any(event.event == 2 for event in map_events)
        )
        start = next((event for event in self.events if event.event == 1), None)
        end = next((event for event in self.events if event.event == 2), None)
        lines.append(
            "# events,robotracer={},map_start_end={},start_ms={},end_ms={}".format(
                robotracer,
                map_start_end,
                _fmt_ms(start.t_ms) if start is not None else "-",
                _fmt_ms(end.t_ms) if end is not None else "-",
            )
        )
        if self.rtmap.header_present:
            lines.append(_rtmap_inventory_line(self.rtmap))
        return lines

    # ── Entrada filtrada (fallback si no hay `# capture`) ──────────────────
    def looks_filtered(self) -> bool:
        if self.meta.get("capture", {}).get("source") == "robotracer_overlay":
            return True
        has_odometry = any(
            block.family == ODOMETRY_FAMILY for block in self.blocks
        )
        has_control = any(
            block.family == CONTROL_FAMILY for block in self.blocks
        )
        has_macro = any(block.kind == "macroarray" for block in self.blocks)
        return has_odometry and not has_control and not has_macro


# ── Utilidades de parseo ────────────────────────────────────────────────────


def _is_number(token: str) -> bool:
    if token == "":
        return False
    try:
        float(token)
        return True
    except ValueError:
        return False


def _split(line: str) -> list[str]:
    return [column.strip() for column in line.split(",")]


def _fmt_ms(value: float) -> str:
    if float(value).is_integer():
        return str(int(value))
    return f"{value:g}"


def _marker_payload(line: str, marker: str) -> Optional[str]:
    index = line.find(marker)
    if index < 0:
        return None
    rest = line[index + len(marker) :]
    return rest.lstrip(",")


def _parse_kv(payload: str) -> dict[str, str]:
    values: dict[str, str] = {}
    for token in payload.split(","):
        key, separator, value = token.partition("=")
        if not separator:
            continue
        key = key.strip()
        if key:
            values[key] = value.strip()
    return values


def classify_header(cols: Iterable[str]) -> Optional[str]:
    """Clasifica una cabecera CSV por nombre de campo.

    Devuelve el kind o ``None`` si la línea no es una cabecera (por ejemplo, una
    fila de datos). Una cabecera corrupta que no case con ningún kind es
    ``other``.
    """
    columns = [column.strip() for column in cols]
    if not columns or columns[0] != "t":
        return None
    tokens = columns[1:]
    if not any(token and not _is_number(token) for token in tokens):
        return None
    fields = {token for token in tokens if token}
    if {"rep", "pwm", "gyro_rate"} <= fields:
        return "yaw_step"
    if {"dl_ticks", "dr_ticks"} <= fields:
        return "ekf_input"
    if {"adc_p", "ambient_pa"} <= fields:
        return "barometer_debug"
    if {"pressure_pa", "suction_grams"} <= fields:
        return "barometer"
    if {"pwm_left", "pwm_right"} <= fields:
        return "control_debug"
    if {"target_linear_speed", "ideal_linear_speed"} <= fields and not (
        {"pwm_left", "pwm_right"} & fields
    ):
        return "control"
    if {"left_mm", "right_mm", "encoder_omega"} <= fields:
        return "odometry_debug"
    if {"pos_x", "pos_y", "angle"} <= fields:
        return "odometry"
    if (
        {"phase", "battery_mv", "thr2", "thr3"} & fields
        or any(field.startswith("mark") for field in fields)
    ):
        return "macroarray"
    return "other"


def _family(kind: str) -> Optional[str]:
    if kind in ("control", "control_debug"):
        return CONTROL_FAMILY
    if kind in ("odometry", "odometry_debug"):
        return ODOMETRY_FAMILY
    if kind in ("barometer", "barometer_debug"):
        return BAROMETER_FAMILY
    return None


_JUNK_RE = re.compile(r"[\x00-\x08\x0b\x0c\x0e-\x1f\x7f\ufffd]")
_SANITIZE_PREFIXES = (
    "# capture,",
    "# dump,begin,",
    "# dump,end",
    "# map,begin,",
    "# map,end",
    "# RTMAP ",
    "RTMAP ",
    "# RT_SECTOR,",
    "RT_SECTOR,",
    "# RT_POINT,",
    "RT_POINT,",
    "robotracer,",
    "signal,",
    "mark-raw,",
    "sample,",
    "sector,",
    "map-info,",
)
_NUMERIC_TOKEN_RE = re.compile(
    r"(?<![A-Za-z0-9_.])[-+]?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?(?:,|$)"
)


def _sanitize_line(raw: str) -> str:
    """Limpia basura binaria y recorta desde una cabecera/evento conocido.

    El volcado real puede arrancar con bytes binarios pegados a la primera
    cabecera. Se eliminan controles y ``U+FFFD`` y, si aparece ``t,...`` o un
    marcador conocido, se conserva desde ahí. Las filas de datos se recortan
    después con ``_numeric_suffixes``.
    """
    line = _JUNK_RE.sub("", raw.rstrip("\r\n")).strip()
    if not line:
        return ""
    for prefix in _SANITIZE_PREFIXES:
        index = line.find(prefix)
        if index == 0:
            return line
        if index > 0:
            return line[index:]
    best_other: Optional[str] = None
    for match in re.finditer(r"t,", line):
        candidate = line[match.start() :]
        kind = classify_header(_split(candidate))
        if kind is None:
            continue
        if kind != "other":
            return candidate
        if best_other is None:
            best_other = candidate
    return best_other or line


def _numeric_suffixes(line: str, arity: int) -> Iterable[str]:
    """Sufijos que empiezan en un token numérico y tienen ``arity`` columnas."""
    for match in _NUMERIC_TOKEN_RE.finditer(line):
        candidate = line[match.start() :]
        columns = _split(candidate)
        if len(columns) == arity and all(_is_number(column) for column in columns):
            yield candidate


def _parse_robotracer(line: str) -> Optional[Event]:
    parts = _split(line)
    if len(parts) < 3:
        return None
    try:
        t_ms = float(parts[1])
        event = int(float(parts[2]))
    except ValueError:
        return None
    distance: Optional[float] = None
    if len(parts) > 4 and parts[4]:
        try:
            distance = float(parts[4])
        except ValueError:
            distance = None
    return Event(t_ms=t_ms, event=event, distance_mm=distance, source="robotracer")


# ── Parseo RTMAP ────────────────────────────────────────────────────────────

_RTMAP_RE = re.compile(r"^#?\s*RTMAP(?:\s|$)")


def is_rtmap_line(line: str) -> bool:
    stripped = _sanitize_line(line)
    return bool(
        _RTMAP_RE.match(stripped)
        or stripped.startswith("# RT_SECTOR,")
        or stripped.startswith("RT_SECTOR,")
        or stripped.startswith("# RT_POINT,")
        or stripped.startswith("RT_POINT,")
    )


def _parse_flags_token(token: str, sector: bool = False) -> int:
    tok = token.strip()
    if tok.lower().startswith(("0x", "+0x", "-0x")):
        return int(tok, 0)
    if sector:
        return int(tok, 16)
    return int(tok, 10)


def _parse_rtmap_header(line: str) -> dict[str, int | float | str]:
    text = line.strip()
    if text.startswith("#"):
        text = text[1:].strip()
    if text.startswith("RTMAP"):
        text = text[len("RTMAP") :].strip()
    header: dict[str, int | float | str] = {}
    for token in text.split():
        key, separator, value = token.partition("=")
        if not separator:
            continue
        key = key.strip()
        value = value.strip()
        if not key:
            continue
        if key == "valid":
            try:
                header["valid"] = int(value)
            except ValueError:
                header["valid"] = 0
        elif key == "flags":
            try:
                flags = _parse_flags_token(value, sector=False)
                header["flags"] = flags
                header["flags_hex"] = f"0x{flags:04X}"
            except ValueError:
                header["flags"] = value
        elif re.fullmatch(r"[+-]?\d+", value):
            header[key] = int(value)
        elif re.fullmatch(r"[+-]?(?:\d+\.\d*|\.\d+)", value):
            header[key] = float(value)
        else:
            header[key] = value
    return header


def _parse_rt_sector_row(payload: str, columns: Sequence[str], rtmap: RtMap) -> bool:
    fields = _split(payload)
    if len(fields) != len(columns):
        rtmap.truncated_rows += 1
        return False
    record: dict[str, int | str] = {}
    try:
        for name, token in zip(columns, fields):
            if name == "flags":
                flags = _parse_flags_token(token, sector=True)
                record["flags"] = flags
                record["flags_hex"] = f"0x{flags:04X}"
            else:
                record[name] = int(token)
    except (ValueError, TypeError):
        rtmap.truncated_rows += 1
        return False
    if "flags" not in record:
        record["flags"] = 0
        record["flags_hex"] = "0x0000"
    rtmap.sectors.append(record)
    return True


def _parse_rt_point_row(payload: str, columns: Sequence[str], rtmap: RtMap) -> bool:
    fields = _split(payload)
    if len(fields) != len(columns):
        rtmap.truncated_rows += 1
        return False
    record: dict[str, int | float] = {}
    try:
        for name, token in zip(columns, fields):
            if name == "idx":
                record[name] = int(token)
            else:
                record[name] = float(token)
    except (ValueError, TypeError):
        rtmap.truncated_rows += 1
        return False
    rtmap.points.append(record)
    return True


def _rtmap_warnings(rtmap: RtMap) -> list[str]:
    if not rtmap.header_present or not rtmap.valid:
        return []
    header = rtmap.header
    warnings: list[str] = []
    expected_points = header.get("samples")
    if isinstance(expected_points, (int, float)) and int(expected_points) != len(rtmap.points):
        warnings.append("samples_mismatch")
    expected_sectors = header.get("sectors")
    if isinstance(expected_sectors, (int, float)) and int(expected_sectors) != len(rtmap.sectors):
        warnings.append("sectors_mismatch")
    length_mm = header.get("length_mm")
    length_sum = sum(int(s.get("length_mm", 0)) for s in rtmap.sectors)
    if isinstance(length_mm, (int, float)) and int(length_mm) != length_sum:
        warnings.append("length_mismatch")
    heading_mrad = header.get("heading_mrad")
    heading_sum = round(
        sum(float(s.get("heading_ddeg", 0)) for s in rtmap.sectors) * math.pi / 1.8
    )
    if isinstance(heading_mrad, (int, float)) and abs(int(heading_mrad) - heading_sum) > 1:
        warnings.append("heading_mismatch")
    if (
        isinstance(expected_sectors, (int, float))
        and int(expected_sectors) > 0
        and not rtmap.sector_header_present
    ):
        warnings.append("missing_sector_header")
    if (
        isinstance(expected_points, (int, float))
        and int(expected_points) > 0
        and not rtmap.point_header_present
    ):
        warnings.append("missing_point_header")
    numeric_keys = (
        "gen",
        "interval_mm",
        "samples",
        "sectors",
        "length_mm",
        "heading_mrad",
        "wheel_scale_x100",
        "wheel_sep_x100",
        "flags",
    )
    if any(
        key in header and not isinstance(header[key], (int, float))
        for key in numeric_keys
    ):
        warnings.append("invalid_header")
    if rtmap.orphan_rows > 0:
        warnings.append("orphan_rows")
    if rtmap.truncated_rows > 0:
        warnings.append("truncated_rows")
    return warnings


def _rtmap_inventory_line(rtmap: RtMap) -> str:
    if not rtmap.header_present:
        return ""
    if not rtmap.valid:
        return "# rtmap,valid=0,header_present=1,terminated=1,warnings=-"
    header = rtmap.header
    length_sum = sum(int(s.get("length_mm", 0)) for s in rtmap.sectors)
    heading_sum = round(
        sum(float(s.get("heading_ddeg", 0)) for s in rtmap.sectors) * math.pi / 1.8
    )
    flags = header.get("flags", 0)
    flags_hex = header.get("flags_hex") or (
        f"0x{int(flags):04X}" if isinstance(flags, (int, float)) else "0x0000"
    )
    warnings = ",".join(rtmap.warnings) if rtmap.warnings else "-"
    return (
        "# rtmap,valid=1,header_present=1,terminated={},gen={},sectors={},"
        "expected_sectors={},points={},expected_points={},length_mm={},"
        "length_sum_mm={},heading_mrad={},heading_sum_mrad={},flags={},"
        "orphans={},truncated={},warnings={}".format(
            int(rtmap.terminated),
            header.get("gen", "-"),
            len(rtmap.sectors),
            header.get("sectors", "-"),
            len(rtmap.points),
            header.get("samples", "-"),
            header.get("length_mm", "-"),
            length_sum,
            header.get("heading_mrad", "-"),
            heading_sum,
            flags_hex,
            rtmap.orphan_rows,
            rtmap.truncated_rows,
            warnings,
        )
    )


# ── Parseo ──────────────────────────────────────────────────────────────────


def parse_stream(lines: Iterable[str]) -> DebugLog:
    log = DebugLog(
        meta={
            "capture": {},
            "dump_begin": {},
            "dump_end": {},
            "map_begin": {},
            "map_end": {},
        }
    )
    current: Optional[Block] = None
    in_map = False
    rt_sector_cols: Optional[list[str]] = None
    rt_point_cols: Optional[list[str]] = None

    for raw in lines:
        log.total_lines += 1
        stripped = _sanitize_line(raw)
        if not stripped:
            continue

        handled = False
        for marker, key in MARKERS:
            payload = _marker_payload(stripped, marker)
            if payload is None:
                continue
            log.meta.setdefault(key, {}).update(_parse_kv(payload))
            if key == "dump_end":
                log.has_dump_end = True
                if current is not None:
                    current.terminated = True
                    current = None
                if log.rtmap.header_present and not log.rtmap.terminated:
                    log.rtmap.terminated = True
            elif key == "map_begin":
                in_map = True
            elif key == "map_end":
                in_map = False
            log.metadata_lines += 1
            handled = True
            break
        if handled:
            continue

        rt_is_header = bool(_RTMAP_RE.match(stripped))
        rt_is_sector_header = stripped.startswith("# RT_SECTOR,")
        rt_is_point_header = stripped.startswith("# RT_POINT,")
        rt_is_sector_row = stripped.startswith("RT_SECTOR,")
        rt_is_point_row = stripped.startswith("RT_POINT,")
        if (
            rt_is_header
            or rt_is_sector_header
            or rt_is_point_header
            or rt_is_sector_row
            or rt_is_point_row
        ):
            if current is not None:
                current.terminated = True
                current = None
            in_map = False
            if rt_is_header:
                if log.rtmap.header_present and not log.rtmap.terminated:
                    log.rtmap.terminated = True
                log.rtmap = RtMap()
                log.rtmap.header = _parse_rtmap_header(stripped)
                log.rtmap.header_present = True
                log.rtmap.valid = log.rtmap.header.get("valid") == 1
                if not log.rtmap.valid:
                    log.rtmap.terminated = True
                rt_sector_cols = None
                rt_point_cols = None
            elif rt_is_sector_header:
                payload = stripped[len("# RT_SECTOR,"):]
                rt_sector_cols = _split(payload)
                log.rtmap.sector_header_present = True
            elif rt_is_point_header:
                payload = stripped[len("# RT_POINT,"):]
                rt_point_cols = _split(payload)
                log.rtmap.point_header_present = True
            elif rt_is_sector_row:
                payload = stripped[len("RT_SECTOR,"):]
                if not log.rtmap.sector_header_present or rt_sector_cols is None:
                    log.rtmap.orphan_rows += 1
                    log.ignored_lines += 1
                elif not _parse_rt_sector_row(payload, rt_sector_cols, log.rtmap):
                    log.discarded_lines += 1
            else:
                payload = stripped[len("RT_POINT,"):]
                if not log.rtmap.point_header_present or rt_point_cols is None:
                    log.rtmap.orphan_rows += 1
                    log.ignored_lines += 1
                elif not _parse_rt_point_row(payload, rt_point_cols, log.rtmap):
                    log.discarded_lines += 1
            continue

        if stripped.startswith("#"):
            log.comments += 1
            continue

        if stripped.startswith("robotracer,"):
            event = _parse_robotracer(stripped)
            if event is None:
                log.ignored_lines += 1
            else:
                log.events.append(event)
            continue

        if stripped.startswith("signal,") or stripped.startswith("mark-raw,"):
            log.ignored_lines += 1
            continue

        columns = _split(stripped)
        kind = classify_header(columns)
        if kind is not None:
            if current is not None:
                current.terminated = True
            if log.rtmap.header_present and not log.rtmap.terminated:
                log.rtmap.terminated = True
            in_map = False
            current = Block(
                index=len(log.blocks) + 1,
                kind=kind,
                family=_family(kind),
                header=tuple(columns),
                header_line=log.total_lines,
                terminated=False,
            )
            log.blocks.append(current)
            continue

        if in_map and any(stripped.startswith(prefix) for prefix in MAP_DATA_PREFIXES):
            log.metadata_lines += 1
            continue

        if current is None:
            log.ignored_lines += 1
            continue

        parsed = False
        for candidate in _numeric_suffixes(stripped, len(current.header)):
            row = _split(candidate)
            try:
                values = [float(column) for column in row]
            except ValueError:
                continue
            for name, value in zip(current.header, values):
                current.data.setdefault(name, []).append(value)
            parsed = True
            break
        if not parsed:
            current.truncated_rows += 1
            log.discarded_lines += 1

    if current is not None:
        current.terminated = False
    log.rtmap.warnings = _rtmap_warnings(log.rtmap)

    _add_map_events(log)
    return log


def parse_file(path: Path | str) -> DebugLog:
    with open(path, "r", encoding="utf-8", errors="replace") as handle:
        return parse_stream(handle)


# ── Eventos de mapa (fallback sin robotracer) ───────────────────────────────


def _distance_series(log: DebugLog) -> Optional[tuple[list[float], list[float]]]:
    odometry = log.select(ODOMETRY_FAMILY)
    if odometry is not None and odometry.has("left_mm", "right_mm"):
        left = odometry.data["left_mm"]
        right = odometry.data["right_mm"]
        times = odometry.data["t"]
        return times, [(a + b) / 2.0 for a, b in zip(left, right)]
    macro = log.macroarray()
    if macro is not None and macro.has("mm"):
        return macro.data["t"], macro.data["mm"]
    return None


def _interp_distance(
    times: list[float], distances: list[float], target: float
) -> Optional[float]:
    pairs = sorted(zip(distances, times))
    if not pairs or target < pairs[0][0] or target > pairs[-1][0]:
        return None
    if target == pairs[0][0]:
        return pairs[0][1]
    for (d0, t0), (d1, t1) in zip(pairs, pairs[1:]):
        if d0 <= target <= d1:
            if d1 == d0:
                return t1
            fraction = (target - d0) / (d1 - d0)
            return t0 + fraction * (t1 - t0)
    return pairs[-1][1]


def _add_map_events(log: DebugLog) -> None:
    if any(
        event.source == "robotracer" and event.event in (1, 2)
        for event in log.events
    ):
        return
    meta = log.meta.get("map_begin", {})
    try:
        start_distance = float(meta["start_distance_mm"])
        end_distance = float(meta["end_distance_mm"])
    except (KeyError, TypeError, ValueError):
        return
    series = _distance_series(log)
    if series is None:
        return
    times, distances = series
    for distance, event in ((start_distance, 1), (end_distance, 2)):
        t_ms = _interp_distance(times, distances, distance)
        if t_ms is not None:
            log.events.append(
                Event(t_ms=t_ms, event=event, distance_mm=distance, source="map")
            )


# ── Self-test ───────────────────────────────────────────────────────────────


def _selftest() -> int:
    failures: list[str] = []
    cases = 0

    def check(name: str, condition: bool, detail: str = "") -> None:
        nonlocal cases
        cases += 1
        if not condition:
            failures.append(f"{name}{(': ' + detail) if detail else ''}")

    # 1) Fixture completo: bloques, familias, muestras y campos.
    if not FIXTURE.exists():
        print(f"debug_log self-test: FAIL (falta {FIXTURE})")
        return 1
    log = parse_file(FIXTURE)
    kinds = [block.kind for block in log.blocks]
    check("fixture.blocks", len(log.blocks) == 5, str(kinds))
    check(
        "fixture.kinds",
        kinds == [
            "control",
            "control_debug",
            "odometry",
            "odometry_debug",
            "macroarray",
        ],
        str(kinds),
    )
    check(
        "fixture.samples",
        [block.samples() for block in log.blocks]
        == [400, 400, 400, 399, 20],
        str([block.samples() for block in log.blocks]),
    )
    check(
        "fixture.fields",
        [len(block.header) for block in log.blocks] == [8, 13, 8, 20, 12],
        str([len(block.header) for block in log.blocks]),
    )
    check("fixture.dump_complete", log.has_dump_end)
    check(
        "fixture.truncated",
        log.blocks[3].truncated_rows == 1 and log.discarded_lines == 1,
        f"{log.blocks[3].truncated_rows}/{log.discarded_lines}",
    )
    check(
        "fixture.terminated",
        all(block.terminated for block in log.blocks),
        str([block.terminated for block in log.blocks]),
    )

    # 2) Selección debug > light.
    control = log.select(CONTROL_FAMILY)
    odometry = log.select(ODOMETRY_FAMILY)
    check("select.control", control is not None and control.kind == "control_debug")
    check(
        "select.odometry",
        odometry is not None and odometry.kind == "odometry_debug",
    )

    # 3) line_offset único por prioridad.
    offset = log.line_offset()
    check(
        "line_offset.control_debug",
        offset is not None and offset[0].kind == "control_debug",
        str(offset[1] if offset else None),
    )
    stream_without_control = [
        "t,left_mm,right_mm,encoder_omega,line_offset",
        "0,0,0,0,10",
        "1,0,0,0,11",
    ]
    no_control = parse_stream(stream_without_control)
    offset = no_control.line_offset()
    check(
        "line_offset.odometry_debug",
        offset is not None and offset[0].kind == "odometry_debug",
        str(offset[1] if offset else None),
    )
    only_light = parse_stream(
        [
            "t,pos_x,pos_y,angle,line_offset",
            "0,0,0,0,20",
            "1,0,0,0,21",
            "t,pos_x,pos_y,angle,line_offset",
            "2,0,0,0,22",
            "3,0,0,0,23",
        ]
    )
    offset = only_light.line_offset()
    check(
        "line_offset.light",
        offset is not None and offset[0].kind == "odometry",
        str(offset[1] if offset else None),
    )

    # 4) truncado explícito y bloque válido.
    truncated = parse_stream(
        [
            "t,pos_x,pos_y,angle",
            "0,1,2,3",
            "1,1,2",
            "2,4,5,6",
        ]
    )
    check(
        "truncated.rows",
        truncated.blocks[0].truncated_rows == 1
        and truncated.discarded_lines == 1
        and truncated.blocks[0].samples() == 2,
        str(truncated.blocks[0].samples()),
    )

    # 5) EOF cierra el bloque sin terminarlo.
    eof = parse_stream(["t,pos_x,pos_y,angle", "0,0,0,0", "1,1,1,1"])
    check("eof.terminated", eof.blocks[0].terminated is False)
    check("eof.samples", eof.blocks[0].samples() == 2)

    # 6) Dos bloques del mismo kind: gana el largo.
    two = parse_stream(
        [
            "t,pos_x,pos_y,angle",
            "0,0,0,0",
            "1,0,0,0",
            "t,pos_x,pos_y,angle",
            "0,0,0,0",
            "1,0,0,0",
            "2,0,0,0",
        ]
    )
    check("select.longest", two.select(ODOMETRY_FAMILY) is two.blocks[1])

    # 7) Marcador con prefijo de basura y `# capture` fusionado.
    prefixed = parse_stream(
        [
            "Sensor 1# dump,begin,format=1,source=debug_sram",
            "# capture,source=serial,track=exotic",
            "# capture,track=exotic-team",
            "t,pos_x,pos_y,angle",
            "0,0,0,0",
            "1,0,0,0",
        ]
    )
    check(
        "marker.prefix",
        prefixed.meta["dump_begin"].get("source") == "debug_sram",
        str(prefixed.meta["dump_begin"]),
    )
    check(
        "marker.merge",
        prefixed.meta["capture"].get("source") == "serial"
        and prefixed.meta["capture"].get("track") == "exotic-team",
        str(prefixed.meta["capture"]),
    )

    # 7b) Instrumentación F2-A en `# dump,begin` (readback LSM6DSR y bias pre-START).
    diag = parse_stream(
        [
            "# dump,begin,format=1,source=debug_sram,log_debug=1,records=0,"
            "dropped=0,flush_ok=1,wheel_scale_x100=6949,wheel_sep_x100=12564,"
            "mpu_whoami=0x6B,mpu_ctrl1_xl=0x44,mpu_ctrl2_g=0x4C,mpu_ctrl3_c=0x44,"
            "mpu_ctrl4_c=0x00,mpu_ctrl6_c=0x00,mpu_ctrl7_g=0x00,"
            "gyro_full_scale_dps=12,gyro_offset_z=4.9750,gyro_sensitivity_dps=70,"
            "gyro_bias_pre_start=0.09470,gyro_zupt_cycles_pre_start=1234,"
            "gyro_zupt_ms_pre_start=1357.000",
            "# dump,end,format=1,source=debug_sram",
        ]
    )
    dump_diag = diag.meta["dump_begin"]
    check(
        "meta.gyro_diag",
        dump_diag.get("mpu_whoami") == "0x6B"
        and dump_diag.get("mpu_ctrl2_g") == "0x4C"
        and dump_diag.get("gyro_full_scale_dps") == "12"
        and dump_diag.get("gyro_offset_z") == "4.9750"
        and dump_diag.get("gyro_bias_pre_start") == "0.09470"
        and dump_diag.get("gyro_zupt_cycles_pre_start") == "1234",
        str(dump_diag),
    )
    old_dump = parse_stream(
        [
            "# dump,begin,format=1,source=debug_sram,log_debug=1",
            "# dump,end,format=1,source=debug_sram",
        ]
    )
    check(
        "meta.gyro_diag.old_capture",
        old_dump.meta["dump_begin"].get("mpu_whoami") is None
        and old_dump.meta["dump_begin"].get("log_debug") == "1",
    )

    # 8) `other` se inventaría sin panel y sin excepción.
    other = parse_stream(
        [
            "t,foo,bar",
            "0,1,2",
            "1,3,4",
            "t,pos_x,pos_y,angle",
            "0,0,0,0",
            "1,0,0,0",
        ]
    )
    check("other.kind", other.blocks[0].kind == "other")
    check("other.inventory", "kind=other" in "\n".join(other.inventory_lines()))
    check("other.panel", "pose" in other.panels())

    # 9) parse_stream(texto) == parse_file(tmp) en contadores.
    import tempfile

    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder) / "stream.txt"
        path.write_text(FIXTURE.read_text(encoding="utf-8"), encoding="utf-8")
        from_file = parse_file(path)
        from_text = parse_stream(path.read_text(encoding="utf-8").splitlines())
    check(
        "parse.equivalent",
        (
            from_file.total_lines,
            len(from_file.blocks),
            from_file.comments,
            from_file.metadata_lines,
            from_file.ignored_lines,
            from_file.discarded_lines,
        )
        == (
            from_text.total_lines,
            len(from_text.blocks),
            from_text.comments,
            from_text.metadata_lines,
            from_text.ignored_lines,
            from_text.discarded_lines,
        ),
    )

    # 10) signal/mark-raw se ignoran sin descartes.
    noisy = parse_stream(
        [
            "t,pos_x,pos_y,angle",
            "0,0,0,0",
            "1,0,0,0",
            "signal,0,1,2,3",
            "mark-raw,0,1,2,3",
        ]
    )
    check(
        "ignored.signal",
        noisy.ignored_lines == 2 and noisy.discarded_lines == 0,
        f"{noisy.ignored_lines}/{noisy.discarded_lines}",
    )

    # 11) Eventos del fixture y de mapa.
    check(
        "events.robotracer",
        sum(1 for event in log.events if event.source == "robotracer") == 2,
        str(log.events),
    )
    map_log = parse_stream(
        [
            "# map,begin,start_distance_mm=0,end_distance_mm=100",
            "t,left_mm,right_mm,pos_x,pos_y,angle,encoder_omega",
            "0,0,0,0,0,0,0",
            "1000,50,50,0,0,0,0",
            "2000,100,100,0,0,0,0",
        ]
    )
    check(
        "events.map",
        sorted(event.event for event in map_log.events) == [1, 2]
        and all(event.source == "map" for event in map_log.events),
        str(map_log.events),
    )

    # 12) Prefijos binarios/basura (raw real de arranque).
    binary = "\x00\x1b[?25l\xff\xef\xbf\xbd"
    control_header = (
        "t,target_linear_speed,ideal_linear_speed,measured_linear_speed,"
        "left_measured_linear_speed,right_measured_linear_speed,"
        "ideal_angular_speed,measured_angular_speed,pwm_left,pwm_right,"
        "angular_voltage,line_offset,battery_voltage"
    )
    control_row = "0,1300,1200,1150,1100,1210,0.45,0.46,420,410,2.5,200,12"
    control_row2 = "1,1300,1200,1150,1100,1210,0.45,0.46,421,411,2.51,210,12"
    odo_header = (
        "t,left_speed,right_speed,angular_speed,left_mm,right_mm,pos_x,pos_y,"
        "angle,linear_speed,encoder_omega,encoder_v,gyro_rate,gyro_bias,slip,"
        "dt,line_offset,var_x,var_y,var_theta"
    )
    odo_row = (
        "0,1190,1210,0.4,0,0,0,0,0,1200,0.4,1200,0.42,0,0,0.001,20,1,1,0.0001"
    )
    odo_row2 = (
        "1,1190,1210,0.4,0,0,0,0,0,1200,0.4,1200,0.42,0,0,0.002,20,1,1,0.0001"
    )
    binary_log = parse_stream(
        [
            binary + control_header,
            binary + "BOOT 7," + control_row,
            binary + control_row2,
            binary + odo_header,
            binary + "GARBAGE " + odo_row,
            binary + odo_row2,
        ]
    )
    check(
        "binary.blocks",
        [block.kind for block in binary_log.blocks]
        == ["control_debug", "odometry_debug"],
        str([block.kind for block in binary_log.blocks]),
    )
    check(
        "binary.samples",
        [block.samples() for block in binary_log.blocks] == [2, 2],
        str([block.samples() for block in binary_log.blocks]),
    )
    check(
        "binary.select",
        binary_log.select(CONTROL_FAMILY).kind == "control_debug"
        and binary_log.select(ODOMETRY_FAMILY).kind == "odometry_debug",
    )
    check(
        "binary.values",
        binary_log.blocks[0].data["pwm_left"] == [420.0, 421.0]
        and binary_log.blocks[1].data["gyro_rate"] == [0.42, 0.42],
    )
    check(
        "binary.no_discards",
        binary_log.discarded_lines == 0,
        str(binary_log.discarded_lines),
    )

    # 13) Barómetro ligero y debug: kinds, familia y paneles.
    barometer = parse_stream(
        [
            "t,temperature_c,pressure_pa,suction_grams,fan_speed",
            "0,25.0,101325.0,0.0,0",
            "50,25.0,101320.0,1.5,20",
            "t,adc_p,adc_t,temperature_c,pressure_pa,ambient_pa,"
            "delta_pa,suction_grams,fan_speed,flags",
            "0,1000,2000,25.0,101325.0,101325.0,0.0,0.0,0,3",
            "50,1001,2001,25.0,101320.0,101325.0,5.0,1.9,20,3",
        ]
    )
    check(
        "barometer.kinds",
        [block.kind for block in barometer.blocks]
        == ["barometer", "barometer_debug"],
        str([block.kind for block in barometer.blocks]),
    )
    check(
        "barometer.select",
        barometer.select(BAROMETER_FAMILY) is barometer.blocks[1],
    )
    check(
        "barometer.panels",
        barometer.panels()
        == ["pressure", "suction", "fan", "temperature", "ambient"],
        str(barometer.panels()),
    )

    # 14) RTMAP: fixture valido, valid=0, vacio y ausencia.
    ekf_stream = parse_stream(
        [
            "t,dl_ticks,dr_ticks,gyro_rate,dt,flags",
            "0,-2,3,0.125,0.001,1",
            "1,0,0,-0.5,0.000998,0",
        ]
    )
    check(
        "ekf_input.kind",
        len(ekf_stream.blocks) == 1
        and ekf_stream.blocks[0].kind == "ekf_input"
        and ekf_stream.blocks[0].samples() == 2
        and ekf_stream.blocks[0].data["dl_ticks"] == [-2.0, 0.0]
        and ekf_stream.blocks[0].data["flags"] == [1.0, 0.0],
        str(ekf_stream.blocks),
    )
    check(
        "ekf_input.no_panels",
        ekf_stream.panels() == [] and ekf_stream.blocks[0].family is None,
        str(ekf_stream.panels()),
    )

    if not RTMAP_FIXTURE.exists():
        check("rtmap.fixture_exists", False, str(RTMAP_FIXTURE))
    else:
        rtlog = parse_file(RTMAP_FIXTURE)
        rtmap = rtlog.rtmap
        check("rtmap.valid", rtmap.valid and rtmap.header_present)
        check("rtmap.terminated", rtmap.terminated and rtlog.has_dump_end)
        check("rtmap.header", rtmap.header.get("gen") == 7 and rtmap.header.get("flags") == 1)
        check(
            "rtmap.flags_hex",
            rtmap.header.get("flags_hex") == "0x0001",
            str(rtmap.header.get("flags_hex")),
        )
        check("rtmap.counts", len(rtmap.sectors) == 6 and len(rtmap.points) == 120)
        check(
            "rtmap.points",
            rtmap.points[0]["idx"] == 0
            and rtmap.points[-1]["idx"] == 119
            and (rtmap.points[0]["x_mm"], rtmap.points[0]["y_mm"])
            != (rtmap.points[-1]["x_mm"], rtmap.points[-1]["y_mm"]),
        )
        check(
            "rtmap.sector_flags",
            rtmap.sectors[0]["flags"] == 0
            and rtmap.sectors[1]["flags"] == 3
            and rtmap.sectors[1]["flags_hex"] == "0x0003"
            and rtmap.sectors[4]["flags"] == 8,
        )
        check("rtmap.no_warnings", rtmap.warnings == [], str(rtmap.warnings))
        check(
            "rtmap.panels",
            rtlog.panels()[-3:] == list(RTMAP_PANELS)
            and len(rtlog.panels()) == 12,
            str(rtlog.panels()),
        )
        inventory = "\n".join(rtlog.inventory_lines())
        check(
            "rtmap.inventory",
            "# rtmap,valid=1" in inventory
            and "sectors=6,expected_sectors=6" in inventory
            and "points=120,expected_points=120" in inventory
            and "warnings=-" in inventory,
            inventory,
        )
        check(
            "rtmap.parse_equivalent",
            len(parse_stream(RTMAP_FIXTURE.read_text(encoding="utf-8").splitlines()).rtmap.points)
            == len(rtmap.points),
        )

    invalid = parse_stream(["# RTMAP valid=0"])
    check(
        "rtmap.invalid",
        not invalid.rtmap.valid
        and invalid.rtmap.header_present
        and invalid.rtmap.terminated
        and not invalid.rtmap.has_data()
        and not any(name.startswith("rtmap-") for name in invalid.panels()),
    )
    empty = parse_stream(
        [
            "# RTMAP valid=1 gen=1 interval_mm=10 samples=0 sectors=0 "
            "length_mm=0 heading_mrad=0 wheel_scale_x100=1 wheel_sep_x100=1 "
            "flags=0x0000"
        ]
    )
    check(
        "rtmap.empty",
        empty.rtmap.valid
        and not empty.rtmap.has_data()
        and not any(name.startswith("rtmap-") for name in empty.panels()),
    )
    no_rt = parse_file(FIXTURE)
    check(
        "rtmap.absent",
        not no_rt.rtmap.header_present
        and not any(name.startswith("rtmap-") for name in no_rt.panels())
        and "# rtmap," not in "\n".join(no_rt.inventory_lines()),
    )

    # 15) RTMAP binario, truncado, coherencia, flags hex y macroarray abierto.
    macro_header = (
        "t,mark0,mark1,mark2,mark3,mark_left,mark_right,phase,mm,battery_mv,thr2,thr3"
    )
    macro_row = "0,0,0,0,0,1,0,0,0,11800,700,650"
    rt_mismatch = parse_stream(
        [
            macro_header,
            macro_row,
            binary + "# RTMAP valid=1 gen=1 interval_mm=10 samples=2 sectors=1 "
            "length_mm=100 heading_mrad=1745 wheel_scale_x100=1 wheel_sep_x100=2 "
            "flags=0x00ab",
            binary + "# RT_SECTOR,idx,entry_mm,length_mm,entry_x_cm,entry_y_cm,"
            "entry_theta_ddeg,exit_x_cm,exit_y_cm,exit_theta_ddeg,heading_ddeg,"
            "radius_mm,chord_mm,samples,slip_count,flags,mean_omega_crads",
            binary + "RT_SECTOR,0,0,100,0,0,0,10,0,0,1000,0,100,10,0,0x0003,0",
            "RT_SECTOR,1,truncado",
            binary + "# RT_POINT,idx,x_mm,y_mm,theta_deg,omega_rads",
            binary + "RT_POINT,0,0,0,0,0",
            "RT_POINT,1,10,0,0,0.1",
            "RT_POINT,2,20,0,0,0.2",
        ]
    )
    check(
        "rtmap.binary",
        rt_mismatch.rtmap.valid
        and rt_mismatch.rtmap.header.get("flags") == 0xAB
        and rt_mismatch.rtmap.header.get("flags_hex") == "0x00AB"
        and rt_mismatch.rtmap.sectors[0]["flags"] == 3
        and len(rt_mismatch.rtmap.points) == 3,
    )
    check(
        "rtmap.mismatch_warnings",
        rt_mismatch.rtmap.warnings
        == ["samples_mismatch", "truncated_rows"],
        str(rt_mismatch.rtmap.warnings),
    )
    check(
        "rtmap.truncated_counts",
        rt_mismatch.rtmap.truncated_rows == 1
        and rt_mismatch.discarded_lines == 1,
    )
    check(
        "rtmap.macro_block_intact",
        len(rt_mismatch.blocks) == 1
        and rt_mismatch.blocks[0].kind == "macroarray"
        and rt_mismatch.blocks[0].samples() == 1
        and rt_mismatch.blocks[0].truncated_rows == 0
        and rt_mismatch.blocks[0].terminated,
    )
    orphan = parse_stream(
        [
            "# RTMAP valid=1 gen=1 interval_mm=10 samples=0 sectors=1 length_mm=0 "
            "heading_mrad=0 wheel_scale_x100=1 wheel_sep_x100=1 flags=0x0000",
            "RT_SECTOR,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0x0000,0",
        ]
    )
    check(
        "rtmap.orphan",
        orphan.rtmap.orphan_rows == 1
        and orphan.ignored_lines == 1
        and "orphan_rows" in orphan.rtmap.warnings
        and "missing_sector_header" in orphan.rtmap.warnings,
        str(orphan.rtmap.warnings),
    )
    points_only = parse_stream(
        [
            "# RTMAP valid=1 gen=1 interval_mm=10 samples=1 sectors=0 "
            "length_mm=0 heading_mrad=0 wheel_scale_x100=1 wheel_sep_x100=1 "
            "flags=0x0001",
            "# RT_POINT,idx,x_mm,y_mm,theta_deg,omega_rads",
            "RT_POINT,0,0,0,0,0",
        ]
    )
    check(
        "rtmap.points_only_panels",
        points_only.panels() == ["rtmap-map", "rtmap-profile"],
        str(points_only.panels()),
    )
    corrupt = parse_stream(
        [
            "# RTMAP valid=1 gen=1 interval_mm=10 samples=0 sectors=0 "
            "length_mm=abc heading_mrad=0 wheel_scale_x100=1 wheel_sep_x100=1 "
            "flags=0x0001"
        ]
    )
    check(
        "rtmap.invalid_header_warning",
        "invalid_header" in corrupt.rtmap.warnings,
        str(corrupt.rtmap.warnings),
    )

    if failures:
        print(f"debug_log self-test: FAIL ({cases - len(failures)}/{cases})")
        for failure in failures:
            print(f"  - {failure}")
        return 1
    print(f"debug_log self-test: PASS ({cases}/{cases})")
    return 0


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Parsea el volcado completo de debug e imprime su inventario."
    )
    parser.add_argument("path", nargs="?", type=Path)
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args(argv)

    if args.self_test:
        return _selftest()
    if args.path is None:
        parser.error("falta el volcado o --self-test")
    log = parse_file(args.path)
    for line in log.inventory_lines():
        print(line)
    return 0


if __name__ == "__main__":
    sys.exit(main())

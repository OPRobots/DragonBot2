#!/usr/bin/env python3
"""Ingesta del volcado de odometria y overlays SVG sobre la pista (F1).

Un unico entrypoint que lee el volcado SRAM por serie (``termios``/``select``,
sin ``pyserial``) o desde un fichero (``--from-file``), filtra los bloques de
odometria y escribe por defecto dos artefactos por captura (F1c):

- ``<pista>-<YYYYMMDD-HHMMSS>.txt``: comentarios de procedencia + filas de
  odometria (sin control, macroarray, eventos ni senal).
- ``<pista>-<YYYYMMDD-HHMMSS>-overlay.svg``: SVG real de la pista con la linea
  reconstruida (solida) y la pose del eje (discontinua).

Con ``--plot`` anade ``<pista>-<YYYYMMDD-HHMMSS>-plot.svg`` (lienzo limpio).

Uso:
    python3 tools/robotracer_overlay.py [--from-file PATH | --port DEV]
        [--baud N] [--track {opr,exotic} | --svg PATH]
        [--output-dir DIR] [--timeout S] [--idle-timeout S] [--plot]
        [--raw] [--quiet]
    python3 tools/robotracer_overlay.py --self-test
    python3 tools/robotracer_overlay.py --verify-artifacts TXT OVERLAY [--plot PLOT] [--min-rows N]

Codigos de salida: 0 exito, 1 self-test/verificacion fallida, 2 uso/IO/render,
3 timeout sin odometria, 130 Ctrl-C.
"""

from __future__ import annotations

import argparse
import io
import math
import os
import re
import select
import shutil
import sys
import tempfile
import time
import xml.etree.ElementTree as ET
from collections import deque
from contextlib import redirect_stderr, redirect_stdout
from dataclasses import dataclass
from datetime import datetime, timedelta
from pathlib import Path
from typing import Optional, Sequence

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import debug_log  # noqa: E402
import plot_debug_dashboard  # noqa: E402
import track_config  # noqa: E402
from parse_odometry_log import _header_kind, parse  # noqa: E402
from plot_odometry_track import (  # noqa: E402
    TRACK_OPACITY_STYLE_ID,
    build_run,
    detect_background_color,
    overlay_fragment,
    panel_layout,
    read_viewbox,
    render_overlay,
    render_plot,
)
from reconstruct_track_line import (  # noqa: E402
    START_ANCHOR_OFFSET_MM,
    ArrayGeometry,
)
from track_import import load_track_auto  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_OUTPUT_DIR = ROOT / "evidence" / "overlays"
DEFAULT_PORT = "/dev/ttyACM0"
DEFAULT_BAUD = 115200
SUPPORTED_BAUDS = (9600, 19200, 38400, 57600, 115200)
TOOL_VERSION = 1
PRE_ROLL_LIMIT = 200
OVERLAY_GROUP_ID = "f43e-overlay"
OVERLAY_PANEL_ID = "f43e-panel"
REQUIRED_ODOMETRY_FIELDS = ("pos_x", "pos_y", "angle", "line_offset")
STOP_TIMEOUT = "timeout"
STOP_IDLE = "idle"
STOP_DUMP_END = "dump_end"
STOP_EOF = "eof"
STOP_DISCONNECT = "disconnect"
STOP_IO_ERROR = "io_error"
STOP_INTERRUPT = "interrupt"
PROGRESS_INTERVAL_S = 2.0
PROGRESS_LINES = 500


# ── Maquina de estados del filtro (sin puerto, testeable) ───────────────────
class OverlayFilter:
    """Conserva comentarios y bloques de odometria; descarta el resto."""

    def __init__(self) -> None:
        self.pre_roll: deque[str] = deque(maxlen=PRE_ROLL_LIMIT)
        self.started = False
        self.kept: list[str] = []
        self.raw: list[str] = []
        self.lines = 0
        self.bytes = 0
        self.header: Optional[list[str]] = None
        self.kind: Optional[str] = None
        self.rows = 0
        self.stop_reason: Optional[str] = None

    def stop(self, reason: str) -> None:
        if self.stop_reason is None:
            self.stop_reason = reason

    def feed(self, raw: str) -> bool:
        """Procesa una linea. Devuelve True cuando hay que parar."""
        line = raw.rstrip("\r\n")
        stripped = line.strip()
        if not stripped:
            return False
        self.raw.append(line)
        self.lines += 1
        if debug_log.is_rtmap_line(line):
            return False

        if not self.started:
            index = line.find("# dump,begin")
            if index >= 0:
                self.started = True
                self.kept = [line[index:]]
                self.pre_roll.clear()
                self.header = None
                self.kind = None
                return False
            if stripped.startswith("#"):
                self.pre_roll.append(stripped)
                return False
            kind, cols = _header_kind(stripped)
            if kind == "odometry":
                self.started = True
                self.kept = list(self.pre_roll) + [stripped]
                self.pre_roll.clear()
                self.kind = "odometry"
                self.header = cols
            return False

        index = line.find("# dump,end")
        if index >= 0:
            self.kept.append(line[index:])
            self.stop(STOP_DUMP_END)
            return True
        if stripped.startswith("#"):
            self.kept.append(stripped)
            return False

        kind, cols = _header_kind(stripped)
        if kind is not None:
            if kind == "odometry":
                self.kind = "odometry"
                self.header = cols
                self.kept.append(stripped)
            else:
                # Cabecera de control/otros: se descarta y cierra el bloque.
                self.kind = kind
                self.header = None
            return False

        if self.kind == "odometry" and self.header is not None:
            fields = [field.strip() for field in stripped.split(",")]
            if len(fields) != len(self.header):
                return False
            try:
                [float(field) for field in fields]
            except ValueError:
                return False
            self.kept.append(stripped)
            self.rows += 1
        return False


class Progress:
    """Feedback de captura por stderr (D16); `--quiet` lo silencia."""

    def __init__(self, quiet: bool = False, clock=time.monotonic) -> None:
        self.quiet = quiet
        self.clock = clock
        self._last_time = clock()
        self._last_lines = 0
        self._last_bytes = 0

    def emit(self, message: str) -> None:
        if not self.quiet:
            print(message, file=sys.stderr, flush=True)

    def opening(self, port: str, baud: int) -> None:
        self.emit(f"# overlay,status=opening,port={port},baud={baud}")

    def waiting(self) -> None:
        self.emit("# overlay,status=waiting")

    def reading(self, path: Path) -> None:
        self.emit(f"# overlay,status=reading,file={path}")

    def receiving(self, overlay: OverlayFilter, force: bool = False) -> None:
        now = self.clock()
        if overlay.lines == self._last_lines and overlay.bytes == self._last_bytes:
            return
        elapsed = now - self._last_time
        new_lines = overlay.lines - self._last_lines
        if not force and elapsed < PROGRESS_INTERVAL_S and new_lines < PROGRESS_LINES:
            return
        self._last_time = now
        self._last_lines = overlay.lines
        self._last_bytes = overlay.bytes
        self.emit(
            f"# overlay,status=receiving,lines={overlay.lines},"
            f"bytes={overlay.bytes},rows={overlay.rows}"
        )

    def captured(self, overlay: OverlayFilter, stop: str) -> None:
        self.emit(
            f"# overlay,status=captured,stop={stop},lines={overlay.lines},"
            f"bytes={overlay.bytes},rows={overlay.rows}"
        )

    def rendering(self) -> None:
        self.emit("# overlay,status=rendering")

    def done(self) -> None:
        self.emit("# overlay,status=done")


def filtered_text(lines: Sequence[str], mode: str, label: str) -> str:
    header = (
        f"# capture,source=robotracer_overlay,mode={mode},"
        f"track={label},tool_version={TOOL_VERSION}"
    )
    body = list(lines)
    if not body:
        return header + "\n"
    return header + "\n" + "\n".join(body) + "\n"


# ── Captura por serie (Linux, termios/select) ───────────────────────────────
def _configure_serial(fd: int, baud: int) -> None:
    import termios

    speed = getattr(termios, f"B{baud}", None)
    if speed is None:
        raise ValueError(f"baud no soportado por termios: {baud}")
    attrs = termios.tcgetattr(fd)
    attrs[0] &= ~(
        termios.IGNBRK
        | termios.BRKINT
        | termios.PARMRK
        | termios.ISTRIP
        | termios.INLCR
        | termios.IGNCR
        | termios.ICRNL
        | termios.IXON
    )
    attrs[1] &= ~termios.OPOST
    attrs[2] &= ~(termios.CSIZE | termios.PARENB)
    attrs[2] |= termios.CS8
    attrs[3] &= ~(
        termios.ECHO
        | termios.ECHONL
        | termios.ICANON
        | termios.ISIG
        | termios.IEXTEN
    )
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    attrs[4] = attrs[5] = speed
    termios.tcsetattr(fd, termios.TCSANOW, attrs)


def _feed_chunk(
    buffer: str, chunk: bytes, overlay: OverlayFilter
) -> tuple[str, Optional[str]]:
    """Procesa un chunk de bytes; devuelve (buffer restante, stop_reason)."""
    overlay.bytes += len(chunk)
    buffer += chunk.decode("utf-8", "replace")
    while "\n" in buffer:
        line, buffer = buffer.split("\n", 1)
        if overlay.feed(line):
            break
    return buffer, overlay.stop_reason


def _serial_loop(
    overlay: OverlayFilter,
    read_chunk,
    wait_ready,
    clock,
    timeout: float,
    idle_timeout: float,
    progress: Optional["Progress"] = None,
) -> str:
    """Bucle serie puro (inyectable) con parada dump_end/idle/timeout/EOF/IO."""
    start = clock()
    last_data = start
    buffer = ""
    while True:
        now = clock()
        idle_left: Optional[float] = None
        if overlay.started:
            idle_left = idle_timeout - (now - last_data)
            if idle_left <= 0.0:
                overlay.stop(STOP_IDLE)
                break
        if now - start >= timeout:
            overlay.stop(STOP_TIMEOUT)
            break
        wait = timeout - (now - start)
        if idle_left is not None:
            wait = min(wait, idle_left)
        wait = min(max(wait, 0.0), 0.25)
        try:
            if not wait_ready(wait):
                continue
            chunk = read_chunk()
        except OSError:
            # Desconexion/IO a mitad: conservar lo ya capturado.
            overlay.stop(STOP_IO_ERROR)
            break
        if not chunk:
            # EOF del dispositivo: no girar; cerrar con lo capturado.
            overlay.stop(STOP_DISCONNECT)
            break
        last_data = clock()
        buffer, stop = _feed_chunk(buffer, chunk, overlay)
        if progress is not None:
            progress.receiving(overlay)
        if stop is not None:
            break
    if buffer.strip() and overlay.stop_reason is None:
        overlay.feed(buffer)
        if overlay.stop_reason is None:
            overlay.stop(
                STOP_TIMEOUT if clock() - start >= timeout else STOP_IDLE
            )
    return overlay.stop_reason or STOP_TIMEOUT


def capture_serial(
    port: str,
    baud: int,
    timeout: float,
    idle_timeout: float,
    overlay: OverlayFilter,
    progress: Optional[Progress] = None,
) -> str:
    if progress is not None:
        progress.opening(port, baud)
    fd = os.open(port, os.O_RDONLY | os.O_NOCTTY)
    try:
        _configure_serial(fd, baud)
        if progress is not None:
            progress.waiting()
        return _serial_loop(
            overlay,
            lambda: os.read(fd, 4096),
            lambda wait: bool(select.select([fd], [], [], wait)[0]),
            time.monotonic,
            timeout,
            idle_timeout,
            progress,
        )
    finally:
        os.close(fd)


def capture_file(
    path: Path, overlay: OverlayFilter, progress: Optional[Progress] = None
) -> str:
    if progress is not None:
        progress.reading(path)
    with open(path, "r", encoding="utf-8", errors="replace") as handle:
        for raw in handle:
            overlay.bytes += len(raw.encode("utf-8", "replace"))
            if overlay.feed(raw):
                if progress is not None:
                    progress.receiving(overlay)
                return overlay.stop_reason or STOP_DUMP_END
            if progress is not None:
                progress.receiving(overlay)
    overlay.stop(STOP_EOF)
    return overlay.stop_reason or STOP_EOF


# ── Nombres y escritura atomica ─────────────────────────────────────────────
@dataclass(frozen=True)
class ArtifactPaths:
    timestamp: str
    txt: Path
    overlay: Path
    plot: Optional[Path]
    raw: Optional[Path]
    dashboard: Optional[Path]
    dashboard_png: Optional[Path]
    panels_dir: Optional[Path]


def pick_names(
    output_dir: Path,
    label: str,
    now: datetime,
    *,
    with_plot: bool = False,
    with_raw: bool = False,
    with_dashboard: bool = True,
    with_png: bool = False,
    with_split: bool = False,
) -> ArtifactPaths:
    """Devuelve los nombres sin colisiones para todos los artefactos pedidos.

    La colision avanza el timestamp un segundo mientras exista cualquiera de los
    artefactos solicitados (incluido el directorio de paneles).
    """
    stamp = now
    while True:
        timestamp = stamp.strftime("%Y%m%d-%H%M%S")
        base = output_dir / f"{label}-{timestamp}"
        txt = Path(f"{base}.txt")
        overlay = Path(f"{base}-overlay.svg")
        plot = Path(f"{base}-plot.svg") if with_plot else None
        raw = Path(f"{base}-raw.txt") if with_raw else None
        dashboard = Path(f"{base}-dashboard.svg") if with_dashboard else None
        dashboard_png = (
            Path(f"{base}-dashboard.png") if with_dashboard and with_png else None
        )
        panels_dir = Path(f"{base}-panels") if with_split else None
        candidates = [
            path
            for path in (txt, overlay, plot, raw, dashboard, dashboard_png, panels_dir)
            if path is not None
        ]
        if not any(path.exists() for path in candidates):
            return ArtifactPaths(
                timestamp=timestamp,
                txt=txt,
                overlay=overlay,
                plot=plot,
                raw=raw,
                dashboard=dashboard,
                dashboard_png=dashboard_png,
                panels_dir=panels_dir,
            )
        stamp += timedelta(seconds=1)


def display_timestamp(timestamp: str) -> str:
    """Convierte `YYYYMMDD-HHMMSS` al formato visible `YYYY-MM-DD HH:MM:SS`."""
    try:
        return datetime.strptime(timestamp, "%Y%m%d-%H%M%S").strftime(
            "%Y-%m-%d %H:%M:%S"
        )
    except ValueError:
        return timestamp


def atomic_write(path: Path, content: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    descriptor, temporary = tempfile.mkstemp(
        dir=path.parent, prefix=".robotracer-overlay-", suffix=".tmp"
    )
    try:
        with os.fdopen(descriptor, "w", encoding="utf-8", newline="\n") as handle:
            handle.write(content)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temporary, path)
    except BaseException:
        try:
            os.unlink(temporary)
        except OSError:
            pass
        raise


# ── Seleccion de pista y render ─────────────────────────────────────────────
def resolve_svg(track: Optional[str], svg: Optional[Path]) -> Path:
    if svg is not None:
        return Path(svg)
    if track == track_config.PROFILE_OPR:
        return track_config.LEGACY_SVG
    return track_config.ACTIVE_SVG


def resolve_label(track: Optional[str], svg: Optional[Path]) -> str:
    if svg is None:
        return track or track_config.PROFILE_EXOTIC
    profile = track_config.profile(Path(svg))
    return profile if profile != track_config.PROFILE_UNKNOWN else "custom"


def render_artifacts(
    txt: Path,
    svg: Path,
    label: str,
    timestamp: str,
    overlay_path: Path,
    plot_path: Optional[Path] = None,
    start_anchor_offset_mm: Optional[float] = None,
    start_anchor_disabled: bool = False,
) -> int:
    track = load_track_auto(svg)
    run = build_run(
        txt,
        track,
        ArrayGeometry(),
        line_frame=False,
        label=label,
        start_anchor_offset_mm=start_anchor_offset_mm,
        start_anchor_disabled=start_anchor_disabled,
    )
    title = (
        f"{label} {timestamp} | solida: linea reconstruida | "
        "discontinua: pose del eje"
    )
    viewbox = read_viewbox(svg.read_text(encoding="utf-8", errors="replace"))
    panel = panel_layout(viewbox, run.line + run.pose)
    fragment = overlay_fragment(
        track, [run], pose=True, line_frame=False, title=title, panel=panel
    )
    render_overlay(
        svg,
        fragment,
        overlay_path,
        extra_points=run.line + run.pose,
        background="auto",
        panel=panel,
        viewbox=viewbox,
    )
    if plot_path is not None:
        render_plot(
            track, [run], pose=True, line_frame=False, title=title, out=plot_path
        )
    return run.metrics["line_samples"]


# ── Verificacion de artefactos ──────────────────────────────────────────────
def _tag(element: ET.Element) -> str:
    return element.tag.rsplit("}", 1)[-1]


def _parse_numbers(value: Optional[str]) -> Optional[list[float]]:
    if not value:
        return None
    try:
        return [float(item) for item in re.split(r"[,\s]+", value.strip())]
    except ValueError:
        return None


def _polyline_max_x(element: ET.Element) -> Optional[float]:
    points = _parse_numbers(element.get("points"))
    if not points or len(points) % 2 != 0:
        return None
    return max(points[0::2])


def _has_nan(text: str) -> bool:
    """Detecta `nan`/`inf` numerico sin confundirlo con base64 del SVG base."""
    stripped = re.sub(
        r'(?:xlink:)?href\s*=\s*(["\'])[^"\']*\1',
        'href=""',
        text,
        flags=re.IGNORECASE,
    )
    return (
        re.search(
            r"(?<![A-Za-z0-9_./+=])[+-]?(?:nan|inf)(?![A-Za-z0-9_./+=])",
            stripped,
            re.IGNORECASE,
        )
        is not None
    )


def verify_artifacts(
    txt: Path,
    overlay_path: Path,
    plot_path: Optional[Path],
    min_rows: int,
    report: bool = True,
    *,
    dashboard: Optional[Path] = None,
    split_dir: Optional[Path] = None,
    png: bool = False,
    png_split: bool = False,
) -> tuple[bool, list[str]]:
    failures: list[str] = []
    checks = 0

    def check(name: str, condition: bool, detail: str = "") -> None:
        nonlocal checks
        checks += 1
        if not condition:
            failures.append(f"{name}{(': ' + detail) if detail else ''}")

    datasets = parse(txt)
    usable = [
        dataset
        for dataset in datasets
        if all(field in dataset["data"] for field in REQUIRED_ODOMETRY_FIELDS)
    ]
    check("txt.odometry", bool(usable), "no hay bloque de odometria")
    rows = max((len(dataset["data"]["t"]) for dataset in usable), default=0)
    check("txt.min_rows", rows >= min_rows, f"{rows} < {min_rows}")

    txt_text = txt.read_text(encoding="utf-8", errors="replace")
    control = [
        line
        for line in txt_text.splitlines()
        if line.startswith("t,target_linear_speed")
    ]
    check("txt.no_control", not control, f"{len(control)} lineas de control")
    check("txt.capture_header", "# capture,source=robotracer_overlay" in txt_text)

    overlay_text = overlay_path.read_text(encoding="utf-8", errors="replace")
    check("overlay.no_nan", not _has_nan(overlay_text))
    try:
        overlay_root = ET.parse(overlay_path).getroot()
        overlay_parses = _tag(overlay_root) == "svg"
    except ET.ParseError as error:
        overlay_root = None
        overlay_parses = False
        failures.append(f"overlay.parse: {error}")
    check("overlay.parse", overlay_parses)
    groups = (
        [element for element in overlay_root.iter() if element.get("id") == OVERLAY_GROUP_ID]
        if overlay_root is not None
        else []
    )
    check("overlay.group", len(groups) == 1, f"{len(groups)} grupos")
    in_group_paths = 0
    total_paths = 0
    polylines: list[ET.Element] = []
    if overlay_root is not None:
        for element in overlay_root.iter():
            if _tag(element) == "path":
                total_paths += 1
        if groups:
            for element in groups[0].iter():
                if _tag(element) == "path":
                    in_group_paths += 1
                elif _tag(element) == "polyline":
                    polylines.append(element)
    check(
        "overlay.base_svg",
        total_paths - in_group_paths >= 1,
        "no queda ningun <path> base",
    )
    check("overlay.polylines", len(polylines) == 2, f"{len(polylines)} != 2")
    dashed = sum(1 for element in polylines if element.get("stroke-dasharray"))
    check("overlay.one_dashed", dashed == 1, f"{dashed} discontinuas")

    # F1c: panel vertical y fondo (5.10).
    panel_groups = (
        [
            element
            for element in overlay_root.iter()
            if element.get("id") == OVERLAY_PANEL_ID
        ]
        if overlay_root is not None
        else []
    )
    panel = panel_groups[0] if len(panel_groups) == 1 else None
    panel_x_values = _parse_numbers(panel.get("data-x")) if panel is not None else None
    panel_viewbox = (
        _parse_numbers(panel.get("data-viewbox")) if panel is not None else None
    )
    panel_width_values = (
        _parse_numbers(panel.get("data-width")) if panel is not None else None
    )
    panel_height_values = (
        _parse_numbers(panel.get("data-height")) if panel is not None else None
    )
    panel_y_values = (
        _parse_numbers(panel.get("data-y")) if panel is not None else None
    )
    panel_d33 = (panel.get("data-d33", "") if panel is not None else "").lower()
    panel_x = (
        panel_x_values[0]
        if panel_x_values is not None and len(panel_x_values) == 1
        else None
    )
    panel_width = (
        panel_width_values[0]
        if panel_width_values is not None and len(panel_width_values) == 1
        else None
    )
    panel_height = (
        panel_height_values[0]
        if panel_height_values is not None and len(panel_height_values) == 1
        else None
    )
    panel_y = (
        panel_y_values[0]
        if panel_y_values is not None and len(panel_y_values) == 1
        else None
    )
    check(
        "overlay.panel",
        len(panel_groups) == 1
        and panel_x is not None
        and panel_viewbox is not None
        and len(panel_viewbox) == 4
        and panel_width is not None
        and panel_height is not None
        and panel_y is not None
        and panel_d33 in ("pass", "fail"),
        f"{len(panel_groups)} paneles",
    )
    check(
        "overlay.panel_right",
        panel_x is not None
        and panel_viewbox is not None
        and panel_x > panel_viewbox[2],
        f"{panel_x} vs {panel_viewbox}",
    )
    polyline_x = [
        value
        for value in (_polyline_max_x(element) for element in polylines)
        if value is not None
    ]
    max_polyline_x = max(polyline_x) if polyline_x else float("-inf")
    margin_threshold = (
        max(panel_viewbox[2], max_polyline_x)
        if panel_viewbox is not None
        else None
    )
    margin_ok = (
        panel_x is not None
        and margin_threshold is not None
        and panel_x >= margin_threshold + 120.0 - 0.2
    )
    check(
        "overlay.panel_margin",
        margin_ok,
        f"{panel_x} vs {margin_threshold}",
    )

    panel_polylines = 0
    panel_coords: list[float] = []
    panel_classes: set[str] = set()
    panel_texts: list[tuple[str, Optional[float]]] = []
    panel_nodes: list[tuple[str, Optional[float], Optional[float], Optional[float]]] = []
    quality_ticks: list[set[str]] = []
    if panel is not None:
        for element in panel.iter():
            tag = _tag(element)
            if tag == "polyline":
                panel_polylines += 1
            classes = set((element.get("class") or "").split())
            panel_classes.update(classes)
            if "f43e-quality-pass" in classes or "f43e-quality-fail" in classes:
                quality_ticks.append(classes)
            for attribute in ("x", "x1", "x2", "cx"):
                value = element.get(attribute)
                if value:
                    parsed = _parse_numbers(value)
                    if parsed:
                        panel_coords.extend(parsed)
            if tag == "text":
                y_value = _parse_numbers(element.get("y") or "")
                text_value = (element.text or "").strip()
                y = y_value[0] if y_value and len(y_value) == 1 else None
                x_value = _parse_numbers(element.get("x") or "")
                width_value = _parse_numbers(element.get("data-width") or "")
                panel_nodes.append(
                    (
                        text_value,
                        x_value[0] if x_value and len(x_value) == 1 else None,
                        y,
                        width_value[0]
                        if width_value and len(width_value) == 1
                        else None,
                    )
                )
                panel_texts.append((text_value, y))
    max_coord = max(panel_coords, default=panel_x or 0.0)
    narrow_ok = (
        panel_x is not None
        and panel_width is not None
        and 0.0 < panel_width <= 1000.0
        and max_coord <= panel_x + panel_width + 0.2
    )
    check(
        "overlay.panel_narrow",
        narrow_ok,
        f"width={panel_width} max={max_coord} x={panel_x}",
    )
    check(
        "overlay.panel_tall",
        panel_width is not None
        and panel_height is not None
        and panel_height >= panel_width,
        f"{panel_height} vs {panel_width}",
    )

    section_names = ("TRAZAS", "MÉTRICAS", "CALIDAD")
    section_ys: list[Optional[float]] = []
    for name in section_names:
        matches = [y for text_value, y in panel_texts if text_value == name]
        section_ys.append(matches[0] if len(matches) == 1 else None)
    sections_ok = (
        panel_y is not None
        and panel_height is not None
        and "CIERRE D33" not in {text_value for text_value, _y in panel_texts}
        and all(
            y is not None and panel_y <= y <= panel_y + panel_height
            for y in section_ys
        )
        and all(
            section_ys[index] < section_ys[index + 1]
            for index in range(len(section_ys) - 1)
        )
    )
    check("overlay.panel_sections", sections_ok, str(section_ys))

    labels = {text_value for text_value, _y in panel_texts}
    required_labels = {
        "Línea reconstruida",
        "array de 24 sensores",
        "Pose odometría",
        "pose del eje",
        "Circuito original",
        "fondo de la pista atenuado",
        "d_theta",
        "muestras",
        "longitud",
        "residual",
    }
    check(
        "overlay.panel_labels",
        required_labels <= labels,
        str(sorted(required_labels - labels)),
    )

    quality_labels = {
        "CALIDAD",
        "escala",
        "error END",
        "marcas iniciales",
        "ajuste línea/pose",
        "L=línea · P=pose · debe ser L < P",
    }
    quality_ok = (
        len(quality_ticks) == 4
        and quality_labels <= labels
        and panel_polylines == 0
    )
    check(
        "overlay.panel_quality",
        quality_ok,
        f"ticks={len(quality_ticks)} missing={sorted(quality_labels - labels)}",
    )

    overlap_ok = True
    overlap_detail: list[str] = []
    quality_row_labels = ("escala", "error END", "marcas iniciales", "ajuste línea/pose")
    for label in quality_row_labels:
        label_node = next(
            (node for node in panel_nodes if node[0] == label and node[2] is not None),
            None,
        )
        if label_node is None:
            overlap_ok = False
            overlap_detail.append(f"{label}: sin etiqueta")
            continue
        y = label_node[2]
        values = [
            node
            for node in panel_nodes
            if node[3] is not None
            and node[1] is not None
            and node[2] is not None
            and abs(node[2] - y) < 0.1
            and node[1] > label_node[1]
        ]
        thresholds = [
            node
            for node in panel_nodes
            if node[1] is not None
            and node[2] is not None
            and abs(node[2] - y) < 0.1
            and node[0] in ("<= 1.04", "<= 500 mm", "<= 150 mm", "L < P")
        ]
        if not values or not thresholds:
            overlap_ok = False
            overlap_detail.append(f"{label}: sin valor/umbral")
            continue
        value = min(values, key=lambda node: node[1])
        threshold = min(thresholds, key=lambda node: node[1])
        if value[1] + value[3] > threshold[1] - 4.0:
            overlap_ok = False
            overlap_detail.append(
                f"{label}: {value[1] + value[3]:.1f} > {threshold[1] - 4.0:.1f}"
            )
    metric_limit = (
        panel_x + panel_width - 22.0 - 4.0
        if panel_x is not None and panel_width is not None
        else None
    )
    for label in ("d_theta", "muestras", "longitud", "residual"):
        label_node = next(
            (node for node in panel_nodes if node[0] == label and node[2] is not None),
            None,
        )
        if label_node is None or metric_limit is None:
            overlap_ok = False
            overlap_detail.append(f"{label}: sin etiqueta")
            continue
        value = next(
            (
                node
                for node in panel_nodes
                if node[3] is not None
                and node[1] is not None
                and node[2] is not None
                and abs(node[2] - label_node[2]) < 0.1
                and node[1] > label_node[1]
            ),
            None,
        )
        if value is None:
            overlap_ok = False
            overlap_detail.append(f"{label}: sin valor")
        elif value[1] + value[3] > metric_limit:
            overlap_ok = False
            overlap_detail.append(
                f"{label}: {value[1] + value[3]:.1f} > {metric_limit:.1f}"
            )
    check("overlay.panel_no_overlap", overlap_ok, "; ".join(overlap_detail))

    passes = sum(1 for classes in quality_ticks if "f43e-quality-pass" in classes)
    fails = sum(1 for classes in quality_ticks if "f43e-quality-fail" in classes)
    expected_verdict = "pass" if passes == 4 and fails == 0 else "fail"
    verdict_ok = len(quality_ticks) == 4 and panel_d33 == expected_verdict
    check(
        "overlay.panel_quality_verdict",
        verdict_ok,
        f"pass={passes} fail={fails} data={panel_d33}",
    )

    background_rects = (
        [
            element
            for element in overlay_root.iter()
            if _tag(element) == "rect"
            and "overlay-background" in (element.get("class") or "").split()
        ]
        if overlay_root is not None
        else []
    )
    background = background_rects[0] if len(background_rects) == 1 else None
    check("overlay.background", len(background_rects) == 1, f"{len(background_rects)}")
    final_viewbox = (
        _parse_numbers(overlay_root.get("viewBox"))
        if overlay_root is not None
        else None
    )
    covers = False
    if (
        background is not None
        and final_viewbox is not None
        and len(final_viewbox) == 4
    ):
        try:
            bx = float(background.get("x", ""))
            by = float(background.get("y", ""))
            bw = float(background.get("width", ""))
            bh = float(background.get("height", ""))
        except ValueError:
            bx = by = bw = bh = float("nan")
        fx, fy, fw, fh = final_viewbox
        covers = (
            abs(bx - fx) <= 0.2
            and abs(by - fy) <= 0.2
            and abs(bx + bw - (fx + fw)) <= 0.2
            and abs(by + bh - (fy + fh)) <= 0.2
        )
    check("overlay.background_covers", covers, f"{final_viewbox}")

    base_text = re.sub(
        r'<rect\b[^>]*class="[^"]*overlay-background[^"]*"[^>]*>',
        "",
        overlay_text,
        flags=re.DOTALL,
    )
    expected_fill = detect_background_color(base_text)
    actual_fill = (background.get("fill", "") if background is not None else "").lower()
    check(
        "overlay.background_color",
        actual_fill == expected_fill.lower(),
        f"{actual_fill} != {expected_fill}",
    )
    background_pos = overlay_text.find("overlay-background")
    group_pos = overlay_text.find(f'id="{OVERLAY_GROUP_ID}"')
    path_pos = overlay_text.find("<path")
    check(
        "overlay.background_first",
        background_pos >= 0
        and group_pos >= 0
        and path_pos >= 0
        and background_pos < path_pos
        and background_pos < group_pos,
        f"{background_pos} < {path_pos}/{group_pos}",
    )

    opacity_styles = (
        [
            element
            for element in overlay_root.iter()
            if _tag(element) == "style"
            and element.get("id") == TRACK_OPACITY_STYLE_ID
        ]
        if overlay_root is not None
        else []
    )
    style_text = (
        re.sub(r"\s+", "", "".join(opacity_styles[0].itertext()))
        if len(opacity_styles) == 1
        else ""
    )
    opacity_ok = (
        len(opacity_styles) == 1
        and 'path[style*="stroke:#ffffff"]' in style_text
        and 'path[style*="stroke:#efefef"]' in style_text
        and 'path[style*="stroke:#fff"]' in style_text
        and "opacity:0.55" in style_text
    )
    check("overlay.track_opacity", opacity_ok, style_text[:120])

    if plot_path is not None:
        plot_text = plot_path.read_text(encoding="utf-8", errors="replace")
        check("plot.no_nan", not _has_nan(plot_text))
        try:
            plot_root = ET.parse(plot_path).getroot()
            plot_parses = _tag(plot_root) == "svg"
        except ET.ParseError as error:
            plot_root = None
            plot_parses = False
            failures.append(f"plot.parse: {error}")
        check("plot.parse", plot_parses)
        plot_labels = (
            {
                (element.text or "").strip()
                for element in plot_root.iter()
                if _tag(element) == "text"
            }
            if plot_root is not None
            else set()
        )
        check(
            "plot.start_end",
            {"START", "END"} <= plot_labels,
            str(sorted(plot_labels)),
        )
        plot_polylines = (
            sum(1 for element in plot_root.iter() if _tag(element) == "polyline")
            if plot_root is not None
            else 0
        )
        check("plot.polylines", plot_polylines == 3, f"{plot_polylines} != 3")

    # F1: dashboard combinado, split y PNG.
    panels: list[str] = []
    panel_order = plot_debug_dashboard.PANEL_ORDER
    panel_titles = plot_debug_dashboard.PANEL_TITLES
    max_dashboard_bytes = plot_debug_dashboard.DASHBOARD_MAX_BYTES
    if dashboard is not None:
        dashboard_text = dashboard.read_text(encoding="utf-8", errors="replace")
        check("dashboard.no_nan", not _has_nan(dashboard_text))
        try:
            dashboard_root = ET.parse(dashboard).getroot()
            dashboard_parses = _tag(dashboard_root) == "svg"
        except ET.ParseError as error:
            dashboard_root = None
            dashboard_parses = False
            failures.append(f"dashboard.parse: {error}")
        check("dashboard.parse", dashboard_parses)
        attributes = dashboard_root.attrib if dashboard_root is not None else {}
        panels = [panel for panel in attributes.get("data-panels", "").split(",") if panel]
        blocks = [kind for kind in attributes.get("data-blocks", "").split(",") if kind]
        selected = [kind for kind in attributes.get("data-selected", "").split(",") if kind]
        decimation = attributes.get("data-decimation", "")
        points_value = _parse_numbers(attributes.get("data-points") or "")
        rtmap_attr = attributes.get("data-rtmap", "absent")
        rtmap_panels_attr = [
            panel
            for panel in attributes.get("data-rtmap-panels", "").split(",")
            if panel and panel != "-"
        ]
        rtmap_panels_in_data = [panel for panel in panels if panel.startswith("rtmap-")]
        rtmap_points_value = _parse_numbers(attributes.get("data-rtmap-points") or "")
        rtmap_sectors_value = _parse_numbers(attributes.get("data-rtmap-sectors") or "")
        rtmap_table_value = _parse_numbers(attributes.get("data-rtmap-table-rows") or "")
        rtmap_warnings_attr = attributes.get("data-rtmap-warnings", "-")
        rtmap_attrs_ok = (
            rtmap_attr in {"valid", "invalid", "empty", "absent"}
            and (rtmap_attr == "valid" or not rtmap_panels_in_data)
            and (
                rtmap_attr != "valid"
                or (
                    bool(rtmap_panels_attr)
                    and set(rtmap_panels_attr) == set(rtmap_panels_in_data)
                    and rtmap_points_value is not None
                    and len(rtmap_points_value) == 1
                    and rtmap_sectors_value is not None
                    and len(rtmap_sectors_value) == 1
                    and rtmap_table_value is not None
                    and len(rtmap_table_value) == 1
                    and attributes.get("data-rtmap-warnings") is not None
                )
            )
        )
        check(
            "dashboard.attrs",
            attributes.get("data-dashboard") == "1"
            and attributes.get("data-theme") == "dark"
            and attributes.get("data-legend") == "outside"
            and attributes.get("data-secondary-axis") == "none"
            and bool(attributes.get("data-title"))
            and bool(panels)
            and set(panels) <= set(panel_order)
            and bool(blocks)
            and bool(selected)
            and bool(decimation)
            and points_value is not None
            and len(points_value) == 1
            and rtmap_attrs_ok,
            str(attributes.get("data-panels")),
        )
        text_values = (
            {(element.text or "").strip() for element in dashboard_root.iter() if _tag(element) == "text"}
            if dashboard_root is not None
            else set()
        )
        check(
            "dashboard.inventory",
            all(
                plot_debug_dashboard.KIND_LABELS.get(kind, kind) in dashboard_text
                for kind in blocks
            )
            and "Muestras:" in dashboard_text
            and "Decimación:" in dashboard_text,
            str(blocks),
        )
        obligations: list[str] = []
        if "control" in selected:
            obligations.append("linear-speed")
        if "control_debug" in selected:
            obligations.append("pwm")
        if "odometry" in selected:
            obligations.extend(("pose", "heading"))
        if "odometry_debug" in selected:
            obligations.append("slip-gyro")
        panels_ok = all(panel_titles.get(panel, "") in text_values for panel in panels)
        panels_ok = panels_ok and all(panel in panels for panel in obligations)
        if set(panels) != {"pose"}:
            panels_ok = panels_ok and any("t (s)" in value for value in text_values)
        check("dashboard.panels", panels_ok, str(panels))

        units_ok = True
        if {"linear-speed", "wheel-speed"} & set(panels):
            units_ok = units_ok and "mm/s" in text_values
        if {"angular-speed", "slip-gyro"} & set(panels):
            units_ok = units_ok and "rad/s" in text_values
        if "line-offset" in panels:
            units_ok = units_ok and "line_offset (u; 80 u/sensor)" in text_values
        if "battery" in panels:
            units_ok = units_ok and ("V" in text_values or "mV" in text_values)
        if "pwm" in panels:
            units_ok = (
                units_ok and "PWM" in text_values and "V" in text_values
            )
        if "heading" in panels:
            units_ok = units_ok and "deg" in text_values
        if "pose" in panels:
            units_ok = (
                units_ok
                and "x (mm)" in text_values
                and "y (mm)" in text_values
            )
        check("dashboard.units", units_ok)
        check(
            "dashboard.theme",
            attributes.get("data-theme") == "dark"
            and "#ffffff" not in dashboard_text.lower(),
        )
        title_value = attributes.get("data-title", "")
        check(
            "dashboard.title",
            title_value.startswith("Debug Dashboard:") and "·" in title_value,
            title_value,
        )
        check(
            "dashboard.legend",
            attributes.get("data-legend") == "outside"
            and "↓" in dashboard_text
            and "↑" in dashboard_text
            and "x̄" in dashboard_text,
        )
        check(
            "dashboard.secondary_axis",
            attributes.get("data-secondary-axis") == "none"
            and (rtmap_attr == "valid" or "distancia (m)" not in dashboard_text),
        )

        decimation_ok = "Decimación" in dashboard_text
        if decimation != "none" and points_value:
            decimation_ok = decimation_ok and points_value[0] <= int(decimation) + 2
        check("dashboard.decimation", decimation_ok, str(decimation))
        events_ok = attributes.get("data-events") != "1" or (
            "START" in dashboard_text and "END" in dashboard_text
        )
        check("dashboard.events", events_ok)
        check(
            "dashboard.size",
            dashboard.stat().st_size <= max_dashboard_bytes,
            str(dashboard.stat().st_size),
        )
        if png:
            png_path = dashboard.with_suffix(".png")
            check(
                "dashboard.png",
                png_path.exists()
                and png_path.stat().st_size > 0
                and png_path.read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"
                and png_path.read_bytes()[25] == 2,
            )

        if rtmap_attr == "valid":
            rt_panels_present = [
                panel for panel in plot_debug_dashboard.RTMAP_PANELS if panel in panels
            ]
            rt_points = int(rtmap_points_value[0]) if rtmap_points_value else -1
            rt_sectors = int(rtmap_sectors_value[0]) if rtmap_sectors_value else -1
            rt_table_rows = int(rtmap_table_value[0]) if rtmap_table_value else -1
            rt_expected_panels = ["rtmap-map", "rtmap-profile"]
            if rt_sectors > 0:
                rt_expected_panels.append("rtmap-sectors-table")
            check(
                "rtmap.status",
                attributes.get("data-rtmap") == "valid"
                and rt_points >= 0
                and rt_sectors >= 0
                and rt_table_rows == min(rt_sectors, plot_debug_dashboard.RTMAP_TABLE_MAX_ROWS)
                and rtmap_warnings_attr is not None
                and set(rtmap_panels_attr) == set(rt_panels_present)
                and set(rt_panels_present) == set(rt_expected_panels),
                str(attributes.get("data-rtmap-panels")),
            )
            summary_text = "\n".join(text_values)
            summary_ok = all(
                token in summary_text
                for token in (
                    "RTMAP: valid=1",
                    "gen=",
                    "pts",
                    "sectores",
                    " m",
                    "°",
                    "Δ",
                    "flags 0x",
                    "wheel_scale/sep=",
                )
            )
            if rtmap_warnings_attr not in ("-", ""):
                summary_ok = summary_ok and "Avisos:" in summary_text
            check("rtmap.summary", summary_ok, summary_text[:160])

            def _rt_split_values(name: str):
                if split_dir is None:
                    return None
                path = split_dir / f"{name}.svg"
                if not path.exists():
                    return None
                try:
                    root = ET.parse(path).getroot()
                except (ET.ParseError, OSError):
                    return None
                return {
                    (element.text or "").strip()
                    for element in root.iter()
                    if _tag(element) == "text"
                }

            section_title = plot_debug_dashboard.RTMAP_SECTION_TITLE
            rtmap_titles_ok = section_title in text_values and all(
                plot_debug_dashboard.PANEL_TITLES[panel] in text_values
                and panel in panels
                for panel in rt_expected_panels
            )
            if split_dir is not None:
                for rt_panel in rt_expected_panels:
                    svg_path = split_dir / f"{rt_panel}.svg"
                    rtmap_titles_ok = rtmap_titles_ok and svg_path.exists()
                    if png_split:
                        rtmap_titles_ok = rtmap_titles_ok and svg_path.with_suffix(".png").exists()
            check("rtmap.panels", rtmap_titles_ok)

            map_values = _rt_split_values("rtmap-map") if split_dir is not None else None
            map_ok = (
                "x (mm)" in text_values
                and "y (mm)" in text_values
                and any("inicio" in value for value in text_values)
                and any("fin" in value for value in text_values)
            )
            if rt_sectors > 0:
                map_ok = map_ok and any(
                    any(token in value for token in ("RECTA", "IZQUIERDA", "DERECHA"))
                    for value in text_values
                )
            if map_values is not None:
                map_ok = (
                    map_ok
                    and "x (mm)" in map_values
                    and "y (mm)" in map_values
                    and any("inicio" in value for value in map_values)
                    and any("fin" in value for value in map_values)
                )
                if rt_sectors > 0:
                    map_ok = map_ok and any(
                        any(token in value for token in ("RECTA", "IZQUIERDA", "DERECHA"))
                        for value in map_values
                    )
            check("rtmap.map", map_ok)

            profile_values = _rt_split_values("rtmap-profile") if split_dir is not None else None
            profile_ok = all(
                token in text_values
                for token in ("distancia (m)", "omega (rad/s)", "theta (deg)")
            )
            if profile_values is not None:
                profile_ok = profile_ok and all(
                    token in profile_values
                    for token in ("distancia (m)", "omega (rad/s)", "theta (deg)")
                )
                profile_ok = (
                    profile_ok
                    and "↓" in "\n".join(profile_values)
                    and "↑" in "\n".join(profile_values)
                )
            check("rtmap.profile", profile_ok)

            table_values = _rt_split_values("rtmap-sectors-table") if split_dir is not None else None
            table_tokens = (
                "Tipo",
                "Entrada (m)",
                "L (mm)",
                "R (mm)",
                "Δθ (°)",
                "ω̄ (rad/s)",
                "Slip",
                "Muestras",
            )
            if rt_sectors > 0:
                table_ok = all(token in text_values for token in table_tokens)
                if rt_sectors > plot_debug_dashboard.RTMAP_TABLE_MAX_ROWS:
                    table_ok = (
                        table_ok
                        and rt_table_rows == plot_debug_dashboard.RTMAP_TABLE_MAX_ROWS
                        and any("…" in value and "más" in value for value in text_values)
                    )
                if table_values is not None:
                    table_ok = table_ok and all(token in table_values for token in table_tokens)
                    table_ok = table_ok and not any(
                        "…" in value and "más" in value for value in table_values
                    )
            else:
                table_ok = "rtmap-sectors-table" not in panels and rt_table_rows == 0
                if split_dir is not None:
                    table_ok = table_ok and not (split_dir / "rtmap-sectors-table.svg").exists()
            check("rtmap.sectors_table", table_ok)

            check(
                "rtmap.warnings",
                rtmap_warnings_attr in ("-", "")
                or "Avisos:" in dashboard_text,
            )
            check("rtmap.no_nan", not _has_nan(dashboard_text))
            rt_size_ok = dashboard.stat().st_size <= max_dashboard_bytes
            if split_dir is not None:
                for rt_panel in rt_expected_panels:
                    svg_path = split_dir / f"{rt_panel}.svg"
                    rt_size_ok = rt_size_ok and svg_path.exists() and svg_path.stat().st_size > 0
                    if png_split:
                        png_rt = svg_path.with_suffix(".png")
                        rt_size_ok = rt_size_ok and png_rt.exists() and png_rt.stat().st_size > 0
            check("rtmap.size", rt_size_ok)

    if split_dir is not None:
        split_ok = split_dir.is_dir()
        if split_ok:
            split_files = {path.stem for path in split_dir.glob("*.svg")}
            split_ok = split_files == set(panels)
        check("split.dir", split_ok, str(split_dir))
        split_svg_ok = split_ok
        split_png_ok = split_ok
        for panel in panels:
            path = split_dir / f"{panel}.svg"
            try:
                split_root = ET.parse(path).getroot()
                split_parses = _tag(split_root) == "svg"
            except (ET.ParseError, OSError):
                split_root = None
                split_parses = False
            split_text = path.read_text(encoding="utf-8", errors="replace") if path.exists() else ""
            split_values = (
                {(element.text or "").strip() for element in split_root.iter() if _tag(element) == "text"}
                if split_root is not None
                else set()
            )
            if panel in ("pose", "rtmap-map"):
                axis_label = "x (mm)"
            elif panel == "rtmap-profile":
                axis_label = "distancia (m)"
            elif panel == "rtmap-sectors-table":
                axis_label = None
            else:
                axis_label = "t (s)"
            is_rtmap_panel = panel in plot_debug_dashboard.RTMAP_PANELS
            split_svg_ok = (
                split_svg_ok
                and split_parses
                and (split_root.get("data-panel") if split_root is not None else None) == panel
                and (split_root.get("data-theme") if split_root is not None else None) == "dark"
                and (split_root.get("data-legend") if split_root is not None else None) == "outside"
                and (
                    split_root.get("data-secondary-axis")
                    if split_root is not None
                    else None
                )
                == "none"
                and (
                    split_root.get("data-title", "") if split_root is not None else ""
                ).startswith("Debug Dashboard:")
                and panel_titles.get(panel, "") in split_values
                and (axis_label is None or axis_label in split_values)
                and (is_rtmap_panel or "distancia (m)" not in split_text)
                and (is_rtmap_panel or ("↓" in split_text and "↑" in split_text))
                and not _has_nan(split_text)
            )
            if png_split:
                png_panel = path.with_suffix(".png")
                split_png_ok = (
                    split_png_ok
                    and png_panel.exists()
                    and png_panel.read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"
                )
        check("split.svg", split_svg_ok)
        if png_split:
            check("split.png", split_png_ok)

    if failures:
        if report:
            print(f"VERIFY: FAIL ({len(failures)}/{checks})")
            for failure in failures:
                print(f"  - {failure}")
        return False, failures
    if report:
        print(
            f"VERIFY: PASS ({checks} checks, rows={rows}, txt={txt}, "
            f"overlay={overlay_path}, plot={plot_path or '-'})"
        )
    return True, []


# ── Fixture sintetico (self-test) ───────────────────────────────────────────
def _circle_rows(count: int = 361, radius_mm: float = 9420.0 / (2.0 * math.pi)) -> list[str]:
    lines = []
    dt_ms = 20.0
    duration_s = (count - 1) * dt_ms / 1000.0
    linear = 9420.0 / duration_s
    angular = 360.0 / duration_s
    for index in range(count):
        fraction = index / (count - 1)
        angle = 360.0 * fraction
        rad = math.radians(angle)
        x = radius_mm * math.sin(rad)
        y = radius_mm * (1.0 - math.cos(rad))
        lines.append(
            f"{index * dt_ms:.3f},{x:.3f},{y:.3f},{angle:.3f},"
            f"{linear:.3f},{angular:.3f},0.000,0.000"
        )
    return lines


def fixture_text() -> str:
    control_header = (
        "t,target_linear_speed,target_angular_speed,"
        "left_pwm,right_pwm,mode"
    )
    control_rows = [
        "0.000,900.000,0.000,120,120,1",
        "20.000,900.000,0.000,120,120,1",
        "40.000,900.000,0.000,120,120,1",
    ]
    odometry_header = (
        "t,pos_x,pos_y,angle,linear_speed,angular_speed,line_offset,slip"
    )
    short_block = [
        "0.000,0.000,0.000,0.000,1308.000,50.000,0.000,0.000",
        "20.000,26.160,0.437,0.764,1308.000,50.000,0.000,0.000",
        "40.000,52.320,1.745,1.528,1308.000,50.000,0.000,0.000",
        "60.000,78.480,3.927,2.292,1308.000,50.000,0.000,0.000",
    ]
    circle = _circle_rows()
    control_debug_header = (
        "t,target_linear_speed,ideal_linear_speed,measured_linear_speed,"
        "left_measured_linear_speed,right_measured_linear_speed,"
        "ideal_angular_speed,measured_angular_speed,pwm_left,pwm_right,"
        "angular_voltage,line_offset,battery_voltage"
    )
    control_debug_rows = [
        "0.000,900.000,900.000,880.000,430.000,440.000,0.000,0.000,"
        "400,410,2.500,10.000,12.000",
        "20.000,900.000,900.000,890.000,435.000,445.000,0.000,0.000,"
        "405,415,2.520,11.000,12.000",
        "40.000,900.000,900.000,900.000,440.000,450.000,0.000,0.000,"
        "410,420,2.540,12.000,12.000",
    ]
    macroarray_header = (
        "t,mark0,mark1,mark2,mark3,mark_left,mark_right,phase,mm,battery_mv,thr2,thr3"
    )
    macroarray_rows = [
        "0,0,0,0,0,1,0,0,0,11800,700,650",
        "40,0,0,0,0,1,0,0,40,11800,700,650",
    ]
    parts = [
        "# capture,source=serial,mode=file,track=exotic,tool_version=1",
        "# dump,begin,reason=menu,sram_kb=32",
        "# map,begin,valid=0",
        control_header,
        *control_rows,
        odometry_header,
        *short_block,
        odometry_header,
        *circle,
        control_debug_header,
        *control_debug_rows,
        macroarray_header,
        *macroarray_rows,
        f"# dump,end,rows={len(circle)}",
    ]
    return "\n".join(parts) + "\n"


# ── Self-test ───────────────────────────────────────────────────────────────
def _selftest() -> int:
    failures: list[str] = []
    cases = 0

    def check(name: str, condition: bool, detail: str = "") -> None:
        nonlocal cases
        cases += 1
        if not condition:
            failures.append(f"{name}{(': ' + detail) if detail else ''}")

    # 1) Filtro: control fuera, comentarios y ambas odometrias dentro.
    overlay = OverlayFilter()
    for line in fixture_text().splitlines():
        if overlay.feed(line):
            break
    check("filter.started", overlay.started)
    check("filter.stop", overlay.stop_reason == STOP_DUMP_END, str(overlay.stop_reason))
    check("filter.rows", overlay.rows == 4 + 361, str(overlay.rows))
    check(
        "filter.no_control",
        not any("target_linear_speed" in line for line in overlay.kept),
    )
    check(
        "filter.raw_control",
        any("target_linear_speed" in line for line in overlay.raw),
    )
    check(
        "filter.raw_macro",
        any(line.startswith("t,mark0") for line in overlay.raw),
    )
    check(
        "filter.kept_no_macro",
        not any(line.startswith("t,mark0") for line in overlay.kept),
    )
    check(
        "filter.keeps_comments",
        any(line.startswith("# map,begin") for line in overlay.kept)
        and any(line.startswith("# dump,end") for line in overlay.kept),
    )
    text = filtered_text(overlay.kept, "file", "exotic")
    check(
        "filter.header",
        text.startswith(
            "# capture,source=robotracer_overlay,mode=file,track=exotic,tool_version=1"
        ),
    )

    # 2) Pre-roll: sin marcador, la primera cabecera de odometria inicia.
    bare = OverlayFilter()
    for line in [
        "# map,begin,valid=0",
        "t,pos_x,pos_y,angle,linear_speed,angular_speed,line_offset,slip",
        "0,0,0,0,1,1,0,0",
        "1,0,0,0,1,1,0,0",
    ]:
        bare.feed(line)
    check("preroll.started", bare.started and bare.rows == 2)
    check("preroll.keeps_comment", any(l.startswith("# map,begin") for l in bare.kept))

    # 3) Nombres y colision.
    with tempfile.TemporaryDirectory() as folder:
        out = Path(folder)
        now = datetime(2026, 1, 2, 3, 4, 5)
        paths1 = pick_names(out, "exotic", now)
        check("names.timestamp", paths1.timestamp == "20260102-030405", paths1.timestamp)
        check("names.no_plot_default", paths1.plot is None)
        check("names.dashboard_default", paths1.dashboard is not None)
        check("names.png_default", paths1.dashboard_png is None)
        check("names.raw_default", paths1.raw is None)
        paths1.txt.write_text("x", encoding="utf-8")
        paths2 = pick_names(out, "exotic", now)
        check("names.collision", paths2.timestamp == "20260102-030406", paths2.timestamp)
        check(
            "names.txt",
            paths2.txt.name == "exotic-20260102-030406.txt",
            paths2.txt.name,
        )
        check("names.overlay", paths2.overlay.name.endswith("-overlay.svg"), paths2.overlay.name)
        check("names.no_plot_collision", paths2.plot is None)
        paths3 = pick_names(out, "exotic", now, with_plot=True)
        check(
            "names.plot_opt_in",
            paths3.plot is not None and paths3.timestamp == "20260102-030406",
        )
        paths4 = pick_names(
            out,
            "exotic",
            now,
            with_raw=True,
            with_png=True,
            with_split=True,
        )
        check(
            "names.all",
            paths4.raw is not None
            and paths4.dashboard is not None
            and paths4.dashboard_png is not None
            and paths4.panels_dir is not None
            and paths4.dashboard.name.endswith("-dashboard.svg")
            and paths4.dashboard_png.name.endswith("-dashboard.png")
            and paths4.panels_dir.name.endswith("-panels"),
        )
        # La colision considera tambien el directorio de paneles.
        paths4.panels_dir.mkdir()
        paths5 = pick_names(out, "exotic", now, with_split=True)
        check("names.collision_panels", paths5.timestamp == "20260102-030407", paths5.timestamp)

    # 4) Seleccion de pista y etiqueta.
    check("track.default", resolve_label(None, None) == "exotic")
    check("track.opr", resolve_svg("opr", None) == track_config.LEGACY_SVG)
    check("track.exotic", resolve_svg("exotic", None) == track_config.ACTIVE_SVG)
    check(
        "track.svg_profile",
        resolve_label(None, track_config.LEGACY_SVG) == "opr",
    )

    # 5) Bucle serie: EOF y OSError a mitad no giran y conservan lo leido.
    header = (
        "t,pos_x,pos_y,angle,linear_speed,angular_speed,line_offset,slip\n"
    )
    row = "1.000,0.000,0.000,0.000,1.000,1.000,0.000,0.000\n"

    def make_reader(sequence):
        calls = {"n": 0}

        def reader():
            index = calls["n"]
            calls["n"] += 1
            if index < len(sequence):
                item = sequence[index]
                if isinstance(item, Exception):
                    raise item
                return item
            raise AssertionError("giro: read llamado tras parar")

        return reader, calls

    eof_overlay = OverlayFilter()
    reader, calls = make_reader([(header + row).encode(), b""])
    try:
        eof_stop = _serial_loop(
            eof_overlay, reader, lambda wait: True, lambda: 0.0, 5.0, 1.0
        )
    except AssertionError as error:
        eof_stop = f"spin ({error})"
    check("serial.eof.stop", eof_stop == STOP_DISCONNECT, str(eof_stop))
    check("serial.eof.rows", eof_overlay.rows == 1, str(eof_overlay.rows))
    check("serial.eof.no_spin", calls["n"] == 2, str(calls["n"]))

    io_overlay = OverlayFilter()
    reader, calls = make_reader([(header + row).encode(), OSError("desconectado")])
    io_stop = _serial_loop(
        io_overlay, reader, lambda wait: True, lambda: 0.0, 5.0, 1.0
    )
    check("serial.io.stop", io_stop == STOP_IO_ERROR, str(io_stop))
    check("serial.io.rows", io_overlay.rows == 1, str(io_overlay.rows))
    check("serial.io.keeps_lines", len(io_overlay.kept) == 2, str(len(io_overlay.kept)))
    check("counters.lines", eof_overlay.lines == 2, str(eof_overlay.lines))
    check(
        "counters.bytes",
        eof_overlay.bytes == len((header + row).encode("utf-8")),
        str(eof_overlay.bytes),
    )

    # 6) Progreso: mensajes y --quiet.
    quiet_buffer = io.StringIO()
    with redirect_stderr(quiet_buffer):
        quiet_progress = Progress(quiet=True)
        quiet_progress.opening("dev", 115200)
        quiet_progress.waiting()
        quiet_progress.receiving(eof_overlay, force=True)
        quiet_progress.captured(eof_overlay, STOP_EOF)
        quiet_progress.rendering()
        quiet_progress.done()
    check("progress.quiet", quiet_buffer.getvalue() == "", quiet_buffer.getvalue())
    progress_buffer = io.StringIO()
    with redirect_stderr(progress_buffer):
        progress = Progress(quiet=False)
        progress.opening("dev", 115200)
        progress.waiting()
        progress.receiving(eof_overlay, force=True)
        progress.captured(eof_overlay, STOP_EOF)
        progress.rendering()
        progress.done()
    progress_text = progress_buffer.getvalue()
    expected_bytes = len((header + row).encode("utf-8"))
    for message in (
        "# overlay,status=opening,port=dev,baud=115200",
        "# overlay,status=waiting",
        f"# overlay,status=receiving,lines=2,bytes={expected_bytes},rows=1",
        f"# overlay,status=captured,stop=eof,lines=2,bytes={expected_bytes},rows=1",
        "# overlay,status=rendering",
        "# overlay,status=done",
    ):
        check(f"progress.{message}", message in progress_text)

    # 7) NaN: base64 no dispara; nan/inf numerico si.
    check("nan.base64_attr", not _has_nan(
        '<image href="data:image/png;base64,AAAAhtNAnb+/AAAA"/>'
    ))
    check("nan.base64_text", not _has_nan("AAAAhtNAnb+/AAAA"))
    check("nan.base64_plus", not _has_nan("AAA+/NAn/+AAA"))
    check("nan.real", _has_nan('<polyline points="nan,0 1,2"/>'))
    check("nan.signed", _has_nan('<polyline points="-nan,0"/>'))
    check("nan.inf", _has_nan('<circle cx="inf"/>'))

    # 7) End-to-end con fixture para exotic y opr + rechazo de manipulados.
    with tempfile.TemporaryDirectory() as folder:
        out = Path(folder)
        fixture = out / "fixture.txt"
        fixture.write_text(fixture_text(), encoding="utf-8")
        generated: dict[str, tuple[Path, Path]] = {}
        for track in ("exotic", "opr"):
            stream = OverlayFilter()
            stop = capture_file(fixture, stream)
            check(f"e2e.{track}.stop", stop == STOP_DUMP_END, stop)
            check(f"e2e.{track}.rows", stream.rows == 365, str(stream.rows))
            txt = out / f"{track}.txt"
            atomic_write(txt, filtered_text(stream.kept, "file", track))
            svg = resolve_svg(track, None)
            label = resolve_label(track, None)
            timestamp = "20260102-030405"
            overlay_path = out / f"{track}-overlay.svg"
            expected_plot = out / f"{track}-plot.svg"
            try:
                render_artifacts(
                    txt, svg, label, timestamp, overlay_path, None
                )
            except Exception as error:  # noqa: BLE001 - self-test informa el fallo
                failures.append(f"e2e.{track}.render: {error}")
                cases += 1
                continue
            check(f"e2e.{track}.no_plot", not expected_plot.exists())
            ok, detail = verify_artifacts(txt, overlay_path, None, 2)
            check(f"e2e.{track}.verify", ok, "; ".join(detail))
            generated[track] = (txt, overlay_path)

        # CLI: default sin plot (`plot=-`) y `--quiet` sin progreso.
        cli_dir = out / "cli-default"
        cli_stdout = io.StringIO()
        cli_stderr = io.StringIO()
        with redirect_stdout(cli_stdout), redirect_stderr(cli_stderr):
            cli_rc = main(
                [
                    "--from-file",
                    str(fixture),
                    "--output-dir",
                    str(cli_dir),
                    "--track",
                    "exotic",
                    "--quiet",
                ]
            )
        check("cli.default.rc", cli_rc == 0, str(cli_rc))
        cli_summary = cli_stdout.getvalue()
        check("cli.default.plot", "plot=-" in cli_summary)
        check("cli.default.quality", "quality=fail" in cli_summary)
        check(
            "cli.default.count",
            len(list(cli_dir.glob("*.txt"))) == 1
            and len(list(cli_dir.glob("*.svg"))) == 2
            and len(list(cli_dir.glob("*.png"))) == 0,
            f"txt={len(list(cli_dir.glob('*.txt')))} "
            f"svg={len(list(cli_dir.glob('*.svg')))} "
            f"png={len(list(cli_dir.glob('*.png')))}",
        )
        check(
            "cli.default.dashboard",
            "dashboard=" in cli_summary
            and "dashboard_png=-" in cli_summary
            and "split=-" in cli_summary,
            cli_summary,
        )
        check("cli.quiet.stderr", cli_stderr.getvalue() == "", cli_stderr.getvalue())
        dashboard_match = re.search(r"dashboard=([^,]+)", cli_summary)
        if dashboard_match and dashboard_match.group(1) != "-":
            ok, detail = verify_artifacts(
                Path(re.search(r"txt=([^,]+)", cli_summary).group(1)),
                Path(re.search(r"overlay=([^,]+)", cli_summary).group(1)),
                None,
                2,
                dashboard=Path(dashboard_match.group(1)),
            )
            check("cli.default.verify_dashboard", ok, "; ".join(detail))
        else:
            check("cli.default.verify_dashboard", False, "dashboard=-")

        # CLI: `--plot` opt-in, con progreso y verify con plot.
        plot_dir = out / "cli-plot"
        plot_stdout = io.StringIO()
        plot_stderr = io.StringIO()
        with redirect_stdout(plot_stdout), redirect_stderr(plot_stderr):
            plot_rc = main(
                [
                    "--from-file",
                    str(fixture),
                    "--output-dir",
                    str(plot_dir),
                    "--track",
                    "exotic",
                    "--plot",
                ]
            )
        check("cli.plot.rc", plot_rc == 0, str(plot_rc))
        plot_summary = plot_stdout.getvalue()
        txt_match = re.search(r"txt=([^,]+)", plot_summary)
        overlay_match = re.search(r"overlay=([^,]+)", plot_summary)
        plot_match = re.search(r"plot=([^\s]+)", plot_summary)
        check("cli.plot.summary", bool(txt_match and overlay_match and plot_match))
        plot_artifact: Optional[tuple[Path, Path, Path]] = None
        if txt_match and overlay_match and plot_match:
            plot_artifact = (
                Path(txt_match.group(1)),
                Path(overlay_match.group(1)),
                Path(plot_match.group(1)),
            )
            check(
                "cli.plot.files",
                all(path.exists() for path in plot_artifact),
            )
            ok, detail = verify_artifacts(
                plot_artifact[0], plot_artifact[1], plot_artifact[2], 2
            )
            check("cli.plot.verify", ok, "; ".join(detail))
        check(
            "cli.plot.progress",
            "# overlay,status=done" in plot_stderr.getvalue(),
        )

        # `--plot` con valor en captura -> error 2.
        bad_stderr = io.StringIO()
        with redirect_stdout(io.StringIO()), redirect_stderr(bad_stderr):
            bad_rc = main(
                [
                    "--from-file",
                    str(fixture),
                    "--output-dir",
                    str(out / "cli-bad"),
                    "--track",
                    "exotic",
                    "--plot",
                    "foo.svg",
                ]
            )
        check("cli.plot.value", bad_rc == 2, str(bad_rc))

        def run_cli(arguments):
            stdout_buffer = io.StringIO()
            stderr_buffer = io.StringIO()
            with redirect_stdout(stdout_buffer), redirect_stderr(stderr_buffer):
                code = main(arguments)
            return code, stdout_buffer.getvalue(), stderr_buffer.getvalue()

        def summary_path(summary, field, optional=False):
            match = re.search(rf"{field}=([^,]+)", summary)
            if match is None:
                return None
            value = match.group(1)
            if optional and value == "-":
                return None
            return Path(value.strip())

        # CLI: --raw guarda el volcado completo; el .txt sigue filtrado.
        raw_dir = out / "cli-raw"
        raw_rc, raw_summary, _raw_err = run_cli(
            [
                "--from-file",
                str(fixture),
                "--output-dir",
                str(raw_dir),
                "--track",
                "exotic",
                "--raw",
                "--no-dashboard",
                "--quiet",
            ]
        )
        check("cli.raw.rc", raw_rc == 0, str(raw_rc))
        raw_txt = summary_path(raw_summary, "txt")
        raw_path = raw_txt.with_name(raw_txt.stem + "-raw.txt") if raw_txt else None
        check("cli.raw.file", raw_path is not None and raw_path.exists())
        if raw_path is not None and raw_path.exists():
            raw_text = raw_path.read_text(encoding="utf-8")
            raw_filtered = raw_txt.read_text(encoding="utf-8")
            check(
                "cli.raw.control",
                "target_linear_speed" in raw_text
                and "target_linear_speed" not in raw_filtered,
            )
            check(
                "cli.raw.macro",
                "t,mark0" in raw_text and "t,mark0" not in raw_filtered,
            )
        else:
            check("cli.raw.control", False)
            check("cli.raw.macro", False)

        # CLI: dashboard completo desde el fixture raw.
        full_dir = out / "cli-full"
        full_rc, full_summary, _full_err = run_cli(
            [
                "--from-file",
                str(debug_log.FIXTURE),
                "--output-dir",
                str(full_dir),
                "--track",
                "exotic",
                "--quiet",
            ]
        )
        check("cli.full.rc", full_rc == 0, str(full_rc))
        full_txt = summary_path(full_summary, "txt")
        full_overlay = summary_path(full_summary, "overlay")
        full_dashboard = summary_path(full_summary, "dashboard", optional=True)
        full_panels = (
            re.search(r'data-panels="([^"]*)"', full_dashboard.read_text(encoding="utf-8")).group(1)
            if full_dashboard is not None and full_dashboard.exists()
            else ""
        )
        check(
            "cli.full.panels",
            full_panels
            == "pose,linear-speed,wheel-speed,angular-speed,line-offset,battery,pwm,slip-gyro,heading",
            full_panels,
        )
        if full_txt and full_overlay and full_dashboard:
            ok, detail = verify_artifacts(
                full_txt, full_overlay, None, 2, dashboard=full_dashboard
            )
            check("cli.full.verify", ok, "; ".join(detail))
        else:
            check("cli.full.verify", False, "faltan artefactos")

        # CLI: --split --png -> dashboard combinado + PNG + 9 SVG de split (sin PNG por panel).
        split_dir_out = out / "cli-split"
        split_rc, split_summary, _split_err = run_cli(
            [
                "--from-file",
                str(debug_log.FIXTURE),
                "--output-dir",
                str(split_dir_out),
                "--track",
                "exotic",
                "--split",
                "--png",
                "--quiet",
            ]
        )
        check("cli.split.rc", split_rc == 0, str(split_rc))
        split_txt = summary_path(split_summary, "txt")
        split_overlay = summary_path(split_summary, "overlay")
        split_dashboard = summary_path(split_summary, "dashboard", optional=True)
        split_png = summary_path(split_summary, "dashboard_png", optional=True)
        split_panels_dir = summary_path(split_summary, "split", optional=True)
        check(
            "cli.split.names",
            split_dashboard is not None
            and split_png is not None
            and split_panels_dir is not None
            and split_png.name.endswith("-dashboard.png"),
            split_summary,
        )
        if split_panels_dir is not None:
            check(
                "cli.split.count",
                len(list(split_panels_dir.glob("*.svg"))) == 9
                and len(list(split_panels_dir.glob("*.png"))) == 0,
                str(split_panels_dir),
            )
            ok, detail = verify_artifacts(
                split_txt,
                split_overlay,
                None,
                2,
                dashboard=split_dashboard,
                split_dir=split_panels_dir,
                png=True,
            )
            check("cli.split.verify", ok, "; ".join(detail))
        else:
            check("cli.split.count", False)
            check("cli.split.verify", False)

        # CLI: --no-dashboard -> solo .txt + overlay.
        nodash_dir = out / "cli-nodash"
        nodash_rc, nodash_summary, _nodash_err = run_cli(
            [
                "--from-file",
                str(debug_log.FIXTURE),
                "--output-dir",
                str(nodash_dir),
                "--track",
                "exotic",
                "--no-dashboard",
                "--quiet",
            ]
        )
        check("cli.nodash.rc", nodash_rc == 0, str(nodash_rc))
        check(
            "cli.nodash.summary",
            "dashboard=-" in nodash_summary and "split=-" in nodash_summary,
            nodash_summary,
        )
        check(
            "cli.nodash.files",
            bool(list(nodash_dir.glob("*.txt")))
            and bool(list(nodash_dir.glob("*-overlay.svg")))
            and not list(nodash_dir.glob("*-dashboard.svg"))
            and not list(nodash_dir.glob("*-panels")),
        )

        # CLI: --from-file con un .txt filtrado -> aviso y paneles de odometria.
        filtered_src = out / "cli-filtered-src"
        filter_rc, filter_summary, _filter_err = run_cli(
            [
                "--from-file",
                str(debug_log.FIXTURE),
                "--output-dir",
                str(filtered_src),
                "--track",
                "exotic",
                "--no-dashboard",
                "--quiet",
            ]
        )
        filtered_txt = summary_path(filter_summary, "txt") if filter_rc == 0 else None
        filtered_dir = out / "cli-filtered-rerun"
        filtered_rc, filtered_summary, filtered_err = run_cli(
            [
                "--from-file",
                str(filtered_txt),
                "--output-dir",
                str(filtered_dir),
                "--track",
                "exotic",
                "--quiet",
            ]
        )
        check("cli.filtered.rc", filtered_rc == 0, str(filtered_rc))
        check("cli.filtered.warn", "filtered_input" in filtered_err, filtered_err)
        check("cli.filtered.rtmap_warn", "rtmap_absent" in filtered_err, filtered_err)
        filtered_dashboard = summary_path(filtered_summary, "dashboard", optional=True)
        filtered_panels = (
            re.search(
                r'data-panels="([^"]*)"',
                filtered_dashboard.read_text(encoding="utf-8"),
            ).group(1)
            if filtered_dashboard is not None and filtered_dashboard.exists()
            else ""
        )
        check(
            "cli.filtered.panels",
            filtered_panels
            == "pose,linear-speed,wheel-speed,angular-speed,line-offset,slip-gyro,heading",
            filtered_panels,
        )
        if filtered_txt and filtered_dashboard:
            ok, detail = verify_artifacts(
                summary_path(filtered_summary, "txt"),
                summary_path(filtered_summary, "overlay"),
                None,
                2,
                dashboard=filtered_dashboard,
            )
            check("cli.filtered.verify", ok, "; ".join(detail))
        else:
            check("cli.filtered.verify", False, "faltan artefactos")

        # CLI: fallo simulado del dashboard -> rc 4, artefactos previos intactos.
        original_build = plot_debug_dashboard.build_dashboard

        def failing_build(*_args, **_kwargs):
            raise OSError("fallo simulado")

        fail_dir = out / "cli-dashfail"
        plot_debug_dashboard.build_dashboard = failing_build
        try:
            fail_rc, fail_summary, fail_err = run_cli(
                [
                    "--from-file",
                    str(debug_log.FIXTURE),
                    "--output-dir",
                    str(fail_dir),
                    "--track",
                    "exotic",
                    "--quiet",
                ]
            )
        finally:
            plot_debug_dashboard.build_dashboard = original_build
        check("cli.fail.rc", fail_rc == 4, str(fail_rc))
        check("cli.fail.error", "# dashboard,status=error" in fail_err, fail_err)
        check("cli.fail.summary", "dashboard=-" in fail_summary, fail_summary)
        check(
            "cli.fail.keeps",
            summary_path(fail_summary, "txt") is not None
            and summary_path(fail_summary, "txt").exists()
            and summary_path(fail_summary, "overlay") is not None
            and summary_path(fail_summary, "overlay").exists(),
        )

        # CLI: --max-points limita el dashboard combinado.
        long_raw = out / "long-raw.txt"
        long_raw.write_text(plot_debug_dashboard._make_long_stream(2000), encoding="utf-8")
        long_dir = out / "cli-long"
        long_rc, long_summary, _long_err = run_cli(
            [
                "--from-file",
                str(long_raw),
                "--output-dir",
                str(long_dir),
                "--track",
                "exotic",
                "--max-points",
                "500",
                "--quiet",
            ]
        )
        check("cli.maxpoints.rc", long_rc == 0, str(long_rc))
        long_dashboard = summary_path(long_summary, "dashboard", optional=True)
        long_points = (
            re.search(r'data-points="([^"]*)"', long_dashboard.read_text(encoding="utf-8")).group(1)
            if long_dashboard is not None and long_dashboard.exists()
            else ""
        )
        check(
            "cli.maxpoints.points",
            long_points.isdigit() and int(long_points) <= 502,
            long_points,
        )

        # verify: mutaciones del dashboard y del split.
        if full_dashboard is not None and full_dashboard.exists():
            base_text = full_dashboard.read_text(encoding="utf-8")
            mutations = {
                "no_panels": re.sub(r' data-panels="[^"]*"', "", base_text, count=1),
                "nan": base_text.replace("</svg>", "<text>nan</text></svg>", 1),
                "title": base_text.replace(
                    plot_debug_dashboard.PANEL_TITLES["linear-speed"],
                    "Velocidad X",
                    1,
                ),
                "obligation": re.sub(
                    r' data-panels="[^"]*"',
                    ' data-panels="pose"',
                    re.sub(
                        r' data-selected="[^"]*"',
                        ' data-selected="control_debug"',
                        base_text,
                        count=1,
                    ),
                    count=1,
                ),
                "no_theme": base_text.replace(' data-theme="dark"', "", 1),
                "legend_inside": base_text.replace(
                    'data-legend="outside"', 'data-legend="inside"', 1
                ),
                "secondary_distance": base_text.replace(
                    'data-secondary-axis="none"',
                    'data-secondary-axis="distance"',
                    1,
                ),
                "no_prefix": base_text.replace(
                    'data-title="Debug Dashboard: ', 'data-title="', 1
                ),
                "distance_text": base_text.replace(
                    "</svg>", "<text>distancia (m)</text></svg>", 1
                ),
            }
            for name, mutated in mutations.items():
                path = out / f"dashboard-{name}.svg"
                path.write_text(mutated, encoding="utf-8")
                ok, _ = verify_artifacts(
                    full_txt,
                    full_overlay,
                    None,
                    2,
                    report=False,
                    dashboard=path,
                )
                check(f"verify.rejects_dashboard_{name}", not ok)
        else:
            for name in ("no_panels", "nan", "title", "obligation"):
                check(f"verify.rejects_dashboard_{name}", False)

        if split_panels_dir is not None and split_panels_dir.is_dir():
            missing_dir = out / "split-missing"
            shutil.copytree(split_panels_dir, missing_dir)
            (missing_dir / "heading.svg").unlink()
            ok, _ = verify_artifacts(
                split_txt,
                split_overlay,
                None,
                2,
                report=False,
                dashboard=split_dashboard,
                split_dir=missing_dir,
                png=True,
            )
            check("verify.rejects_split_missing", not ok)

            no_png_dir = out / "split-nopng"
            shutil.copytree(split_panels_dir, no_png_dir)
            for png_file in no_png_dir.glob("*.png"):
                png_file.unlink()
            ok, detail = verify_artifacts(
                split_txt,
                split_overlay,
                None,
                2,
                report=False,
                dashboard=split_dashboard,
                split_dir=no_png_dir,
                png=True,
            )
            check("verify.accepts_split_without_png", ok, "; ".join(detail))
            ok, _ = verify_artifacts(
                split_txt,
                split_overlay,
                None,
                2,
                report=False,
                dashboard=split_dashboard,
                split_dir=no_png_dir,
                png=True,
                png_split=True,
            )
            check("verify.rejects_split_png_split", not ok)

            fake_png_dir = out / "split-fakepng"
            shutil.copytree(no_png_dir, fake_png_dir)
            dashboard_png_path = (
                split_dashboard.with_suffix(".png") if split_dashboard else None
            )
            if dashboard_png_path is not None and dashboard_png_path.exists():
                for svg_file in fake_png_dir.glob("*.svg"):
                    shutil.copyfile(
                        dashboard_png_path, fake_png_dir / f"{svg_file.stem}.png"
                    )
                ok, detail = verify_artifacts(
                    split_txt,
                    split_overlay,
                    None,
                    2,
                    report=False,
                    dashboard=split_dashboard,
                    split_dir=fake_png_dir,
                    png=True,
                    png_split=True,
                )
                check("verify.accepts_split_png_split", ok, "; ".join(detail))
                (fake_png_dir / "heading.png").unlink()
                ok, _ = verify_artifacts(
                    split_txt,
                    split_overlay,
                    None,
                    2,
                    report=False,
                    dashboard=split_dashboard,
                    split_dir=fake_png_dir,
                    png=True,
                    png_split=True,
                )
                check("verify.rejects_split_png_split_missing", not ok)
            else:
                check("verify.accepts_split_png_split", False)
                check("verify.rejects_split_png_split_missing", False)
        else:
            check("verify.rejects_split_missing", False)
            check("verify.accepts_split_without_png", False)
            check("verify.rejects_split_png_split", False)
            check("verify.accepts_split_png_split", False)
            check("verify.rejects_split_png_split_missing", False)

        # --split-dir exige --dashboard; --png exige dashboard o split.
        if split_panels_dir is not None:
            rc, _out, _err = run_cli(
                [
                    "--verify-artifacts",
                    str(split_txt),
                    str(split_overlay),
                    "--split-dir",
                    str(split_panels_dir),
                ]
            )
            check("cli.verify.split_needs_dashboard", rc == 2, str(rc))
        rc, _out, _err = run_cli(
            [
                "--verify-artifacts",
                str(split_txt),
                str(split_overlay),
                "--png",
            ]
        )
        check("cli.verify.png_needs_source", rc == 2, str(rc))
        rc, _out, _err = run_cli(
            [
                "--verify-artifacts",
                str(split_txt),
                str(split_overlay),
                "--png-split",
            ]
        )
        check("cli.verify.png_split_needs_dir", rc == 2, str(rc))
        rc, _out, _err = run_cli(
            [
                "--from-file",
                str(debug_log.FIXTURE),
                "--output-dir",
                str(out / "cli-pngsplit-error"),
                "--track",
                "exotic",
                "--png-split",
                "--quiet",
            ]
        )
        check("cli.png_split.needs_split", rc == 2, str(rc))

        # --png --no-dashboard sin --split -> error 2.
        rc, _out, _err = run_cli(
            [
                "--from-file",
                str(debug_log.FIXTURE),
                "--output-dir",
                str(out / "cli-png-error"),
                "--track",
                "exotic",
                "--png",
                "--no-dashboard",
                "--quiet",
            ]
        )
        check("cli.png.nodash", rc == 2, str(rc))

        # --no-dashboard --split --png-split -> SVG+PNG por panel sin combinado.
        nodash_png_dir = out / "cli-nodash-pngsplit"
        nodash_png_rc, nodash_png_summary, nodash_png_err = run_cli(
            [
                "--from-file",
                str(debug_log.FIXTURE),
                "--output-dir",
                str(nodash_png_dir),
                "--track",
                "exotic",
                "--no-dashboard",
                "--split",
                "--png-split",
                "--quiet",
            ]
        )
        check("cli.png_split.nodash.rc", nodash_png_rc == 0, nodash_png_err)
        nodash_png_split = summary_path(nodash_png_summary, "split", optional=True)
        check(
            "cli.png_split.nodash.summary",
            "dashboard=-" in nodash_png_summary
            and "dashboard_png=-" in nodash_png_summary
            and nodash_png_split is not None,
            nodash_png_summary,
        )
        check(
            "cli.png_split.nodash.no_combined",
            not list(nodash_png_dir.glob("*-dashboard.svg"))
            and not list(nodash_png_dir.glob("*-dashboard.png")),
        )
        check(
            "cli.png_split.nodash.panels",
            nodash_png_split is not None
            and len(list(nodash_png_split.glob("*.svg"))) == 9
            and len(list(nodash_png_split.glob("*.png"))) == 9,
            str(nodash_png_split),
        )

        if "exotic" in generated:
            txt, overlay_path = generated["exotic"]
            broken_overlay = out / "broken-overlay.svg"
            broken_overlay.write_text(
                overlay_path.read_text(encoding="utf-8").replace(
                    f'id="{OVERLAY_GROUP_ID}"', 'id="wrong-group"'
                ),
                encoding="utf-8",
            )
            ok, _ = verify_artifacts(txt, broken_overlay, None, 2, report=False)
            check("verify.rejects_group", not ok)

            broken_txt = out / "broken.txt"
            broken_txt.write_text(
                txt.read_text(encoding="utf-8")
                + "t,target_linear_speed,target_angular_speed\n",
                encoding="utf-8",
            )
            ok, _ = verify_artifacts(broken_txt, overlay_path, None, 2, report=False)
            check("verify.rejects_control", not ok)

            overlay_text = overlay_path.read_text(encoding="utf-8")
            check(
                "panel.no_visible_d33",
                "D33 PASS" not in overlay_text and "D33 FAIL" not in overlay_text,
            )
            check(
                "panel.no_threshold_note",
                "verde: dentro de umbral" not in overlay_text,
            )
            check(
                "panel.no_footer_note",
                "fondo: pista" not in overlay_text,
            )
            background = re.search(
                r'<rect class="overlay-background"[^>]*/>\s*', overlay_text
            )
            check("verify.mutation_background", background is not None)
            if background:
                moved = overlay_text.replace(background.group(0), "", 1)
                moved = moved.replace(
                    f'id="{OVERLAY_GROUP_ID}"',
                    background.group(0) + f'id="{OVERLAY_GROUP_ID}"',
                    1,
                )
                broken_background = out / "broken-background.svg"
                broken_background.write_text(moved, encoding="utf-8")
                ok, _ = verify_artifacts(
                    txt, broken_background, None, 2, report=False
                )
                check("verify.rejects_background_order", not ok)

            # Calidad: caso todo PASS, mixto y opacidad ausente/wrong.
            pass_text = overlay_text.replace(
                "f43e-quality-fail", "f43e-quality-pass"
            )
            pass_text = pass_text.replace('data-d33="fail"', 'data-d33="pass"', 1)
            pass_path = out / "quality-pass-overlay.svg"
            pass_path.write_text(pass_text, encoding="utf-8")
            ok, detail = verify_artifacts(txt, pass_path, None, 2, report=False)
            check("verify.panel_quality_pass", ok, "; ".join(detail))

            mixed_text = pass_text.replace(
                "f43e-quality-pass", "f43e-quality-fail", 1
            )
            mixed_text = mixed_text.replace(
                'data-d33="pass"', 'data-d33="fail"', 1
            )
            mixed_path = out / "quality-mixed-overlay.svg"
            mixed_path.write_text(mixed_text, encoding="utf-8")
            ok, detail = verify_artifacts(txt, mixed_path, None, 2, report=False)
            check("verify.panel_quality_mixed", ok, "; ".join(detail))

            no_style_text = re.sub(
                r'<style id="f43e-track-opacity".*?</style>',
                "",
                overlay_text,
                flags=re.DOTALL,
            )
            no_style_path = out / "no-opacity-overlay.svg"
            no_style_path.write_text(no_style_text, encoding="utf-8")
            ok, _ = verify_artifacts(txt, no_style_path, None, 2, report=False)
            check("verify.rejects_no_opacity", not ok)

            wrong_opacity_path = out / "wrong-opacity-overlay.svg"
            wrong_opacity_path.write_text(
                overlay_text.replace("opacity: 0.55", "opacity: 0.9", 1),
                encoding="utf-8",
            )
            ok, _ = verify_artifacts(
                txt, wrong_opacity_path, None, 2, report=False
            )
            check("verify.rejects_wrong_opacity", not ok)

            # Anti-solape: peor caso 999.9 / 999.9 mm y anchura forzada.
            ajuste_pattern = re.compile(
                r'(>ajuste línea/pose</text>\s*<text[^>]*data-width=")'
                r'[^"]*("[^>]*>)[^<]*(</text>)'
            )
            worst_value = "999.9 / 999.9 mm"
            worst_width = len(worst_value) * 24.0 * 0.6
            worst_text = ajuste_pattern.sub(
                lambda match: (
                    match.group(1)
                    + f"{worst_width:.1f}"
                    + match.group(2)
                    + worst_value
                    + match.group(3)
                ),
                overlay_text,
                count=1,
            )
            check("panel.mutation_worst", worst_text != overlay_text)
            worst_path = out / "worst-overlap-overlay.svg"
            worst_path.write_text(worst_text, encoding="utf-8")
            ok, detail = verify_artifacts(txt, worst_path, None, 2, report=False)
            check("verify.panel_no_overlap_worst", ok, "; ".join(detail))

            overlap_text = ajuste_pattern.sub(
                lambda match: (
                    match.group(1)
                    + '400.0'
                    + match.group(2)
                    + worst_value
                    + match.group(3)
                ),
                overlay_text,
                count=1,
            )
            overlap_path = out / "forced-overlap-overlay.svg"
            overlap_path.write_text(overlap_text, encoding="utf-8")
            ok, _ = verify_artifacts(txt, overlap_path, None, 2, report=False)
            check("verify.rejects_overlap", not ok)

            if plot_artifact is not None:
                broken_plot = out / "broken-plot.svg"
                broken_plot.write_text(
                    plot_artifact[2].read_text(encoding="utf-8").replace(
                        "</svg>", "nan</svg>"
                    ),
                    encoding="utf-8",
                )
                ok, _ = verify_artifacts(
                    txt, overlay_path, broken_plot, 2, report=False
                )
                check("verify.rejects_nan", not ok)

        if debug_log.RTMAP_FIXTURE.exists():
            rt_filter = OverlayFilter()
            capture_file(debug_log.RTMAP_FIXTURE, rt_filter)
            check(
                "rtmap.filter.kept",
                not any(
                    marker in line
                    for line in rt_filter.kept
                    for marker in ("RTMAP", "RT_SECTOR", "RT_POINT")
                ),
            )
            check(
                "rtmap.filter.raw",
                any("RTMAP" in line for line in rt_filter.raw)
                and any("RT_SECTOR," in line for line in rt_filter.raw)
                and any("RT_POINT," in line for line in rt_filter.raw),
            )
            rt_dir = out / "cli-rtmap"
            rt_rc, rt_summary, _rt_err = run_cli(
                [
                    "--from-file",
                    str(debug_log.RTMAP_FIXTURE),
                    "--output-dir",
                    str(rt_dir),
                    "--track",
                    "exotic",
                    "--split",
                    "--png",
                    "--raw",
                    "--quiet",
                ]
            )
            check("rtmap.cli.rc", rt_rc == 0, str(rt_rc))
            rt_txt = summary_path(rt_summary, "txt")
            rt_overlay = summary_path(rt_summary, "overlay")
            rt_dashboard = summary_path(rt_summary, "dashboard", optional=True)
            rt_split = summary_path(rt_summary, "split", optional=True)
            rt_raw = rt_txt.with_name(rt_txt.stem + "-raw.txt") if rt_txt else None
            check(
                "rtmap.cli.raw",
                rt_raw is not None
                and rt_raw.exists()
                and "RTMAP" in rt_raw.read_text(encoding="utf-8")
                and "RT_SECTOR," in rt_raw.read_text(encoding="utf-8")
                and rt_txt is not None
                and "RTMAP" not in rt_txt.read_text(encoding="utf-8")
                and "RT_SECTOR," not in rt_txt.read_text(encoding="utf-8"),
            )
            rt_text = (
                rt_dashboard.read_text(encoding="utf-8")
                if rt_dashboard is not None and rt_dashboard.exists()
                else ""
            )
            rt_panels_match = re.search(r'data-panels="([^"]*)"', rt_text)
            rt_panels_list = (
                rt_panels_match.group(1).split(",") if rt_panels_match else []
            )
            check(
                "rtmap.cli.dashboard",
                'data-rtmap="valid"' in rt_text
                and 'data-rtmap-points="120"' in rt_text
                and 'data-rtmap-sectors="6"' in rt_text
                and all(panel in rt_panels_list for panel in plot_debug_dashboard.RTMAP_PANELS)
                and plot_debug_dashboard.RTMAP_SECTION_TITLE in rt_text,
            )
            check(
                "rtmap.cli.split",
                rt_split is not None
                and len(list(rt_split.glob("*.svg"))) == 12
                and len(list(rt_split.glob("*.png"))) == 0
                and all((rt_split / f"{panel}.svg").exists() for panel in plot_debug_dashboard.RTMAP_PANELS),
            )
            if rt_txt and rt_overlay and rt_dashboard and rt_split:
                ok, detail = verify_artifacts(
                    rt_txt,
                    rt_overlay,
                    None,
                    2,
                    dashboard=rt_dashboard,
                    split_dir=rt_split,
                    png=True,
                )
                check("rtmap.cli.verify", ok, "; ".join(detail))
            else:
                check("rtmap.cli.verify", False, "faltan artefactos")

            if full_txt is not None and full_overlay is not None:
                sector_header = (
                    "# RT_SECTOR,idx,entry_mm,length_mm,entry_x_cm,entry_y_cm,"
                    "entry_theta_ddeg,exit_x_cm,exit_y_cm,exit_theta_ddeg,"
                    "heading_ddeg,radius_mm,chord_mm,samples,slip_count,flags,"
                    "mean_omega_crads"
                )
                base_lines = debug_log.FIXTURE.read_text(encoding="utf-8").splitlines()
                extra_cases = {
                    "fallback_no_points": base_lines
                    + [
                        "# RTMAP valid=1 gen=1 interval_mm=10 samples=0 sectors=1 "
                        "length_mm=100 heading_mrad=1745 wheel_scale_x100=1 "
                        "wheel_sep_x100=1 flags=0x0001",
                        sector_header,
                        "RT_SECTOR,0,0,100,0,0,0,10,0,0,1000,0,100,10,0,0x0003,0",
                    ],
                    "points_only": base_lines
                    + [
                        "# RTMAP valid=1 gen=1 interval_mm=10 samples=2 sectors=0 "
                        "length_mm=0 heading_mrad=0 wheel_scale_x100=1 "
                        "wheel_sep_x100=1 flags=0x0001",
                        "# RT_POINT,idx,x_mm,y_mm,theta_deg,omega_rads",
                        "RT_POINT,0,0,0,0,0",
                        "RT_POINT,1,10,5,10,0.2",
                    ],
                }
                fixture_lines = debug_log.RTMAP_FIXTURE.read_text(encoding="utf-8").splitlines()
                insert_at = next(
                    (
                        index
                        for index, line in enumerate(fixture_lines)
                        if line.startswith("# RTMAP")
                    ),
                    len(fixture_lines),
                )
                barometer_lines = [
                    "t,adc_p,adc_t,temperature_c,pressure_pa,ambient_pa,delta_pa,"
                    "suction_grams,fan_speed,flags",
                    "0,1000,2000,25.0,101325.0,101325.0,0.0,0.0,0,3",
                    "50,1001,2001,25.0,101320.0,101325.0,5.0,1.9,20,3",
                ]
                extra_cases["barometer"] = (
                    fixture_lines[:insert_at] + barometer_lines + fixture_lines[insert_at:]
                )
                for case_name, case_lines in extra_cases.items():
                    extra_log = debug_log.parse_stream(case_lines)
                    extra_dash = out / f"rtmap-{case_name}-dashboard.svg"
                    extra_split = out / f"rtmap-{case_name}-panels"
                    plot_debug_dashboard.build_dashboard(
                        extra_log,
                        extra_dash,
                        split=True,
                        png=True,
                        split_dir=extra_split,
                        title="exotic · 2026-12-15 12:00:00",
                        label="exotic",
                    )
                    ok, detail = verify_artifacts(
                        full_txt,
                        full_overlay,
                        None,
                        2,
                        report=False,
                        dashboard=extra_dash,
                        split_dir=extra_split,
                        png=True,
                    )
                    check(f"rtmap.verify_{case_name}", ok, "; ".join(detail))
                    if case_name == "barometer":
                        extra_text = extra_dash.read_text(encoding="utf-8")
                        panels_match = re.search(r'data-panels="([^"]*)"', extra_text)
                        panel_count = (
                            len(panels_match.group(1).split(",")) if panels_match else 0
                        )
                        check("rtmap.barometer_17_panels", panel_count == 17, str(panel_count))
            rt_filtered_dir = out / "cli-rtmap-filtered"
            rt_filt_rc, rt_filt_summary, rt_filt_err = run_cli(
                [
                    "--from-file",
                    str(rt_txt),
                    "--output-dir",
                    str(rt_filtered_dir),
                    "--track",
                    "exotic",
                    "--quiet",
                ]
            )
            check("rtmap.filtered.rc", rt_filt_rc == 0, str(rt_filt_rc))
            check(
                "rtmap.filtered.warn",
                "filtered_input" in rt_filt_err and "rtmap_absent" in rt_filt_err,
                rt_filt_err,
            )
            rt_filt_dash = summary_path(rt_filt_summary, "dashboard", optional=True)
            rt_filt_text = (
                rt_filt_dash.read_text(encoding="utf-8")
                if rt_filt_dash is not None and rt_filt_dash.exists()
                else ""
            )
            check(
                "rtmap.filtered.dashboard",
                'data-rtmap="absent"' in rt_filt_text
                and "rtmap-map" not in rt_filt_text,
            )
            if rt_filt_dash is not None:
                ok, detail = verify_artifacts(
                    summary_path(rt_filt_summary, "txt"),
                    summary_path(rt_filt_summary, "overlay"),
                    None,
                    2,
                    dashboard=rt_filt_dash,
                )
                check("rtmap.filtered.verify", ok, "; ".join(detail))
            else:
                check("rtmap.filtered.verify", False, "faltan artefactos")
            if rt_dashboard is not None and rt_dashboard.exists() and rt_split is not None:
                rt_base_text = rt_dashboard.read_text(encoding="utf-8")
                rt_mutations = {
                    "rtmap_invalid": rt_base_text.replace(
                        'data-rtmap="valid"', 'data-rtmap="invalid"', 1
                    ),
                    "rtmap_panels_attr": rt_base_text.replace(
                        'data-rtmap-panels="rtmap-map,rtmap-profile,rtmap-sectors-table"',
                        'data-rtmap-panels="rtmap-map"',
                        1,
                    ),
                    "rtmap_points": re.sub(
                        r'data-rtmap-points="[^"]*"',
                        'data-rtmap-points="x"',
                        rt_base_text,
                        count=1,
                    ),
                    "rtmap_sectors": re.sub(
                        r'data-rtmap-sectors="[^"]*"',
                        'data-rtmap-sectors="0"',
                        rt_base_text,
                        count=1,
                    ),
                    "rtmap_remove_panel": re.sub(
                        r' data-panels="[^"]*"',
                        ' data-panels="pose,linear-speed,wheel-speed,angular-speed,line-offset,battery,pwm,slip-gyro,heading"',
                        rt_base_text,
                        count=1,
                    ),
                    "rtmap_table_header": rt_base_text.replace(
                        ">Entrada (m)<", ">EntradaX<", 1
                    ),
                    "rtmap_no_section": rt_base_text.replace(
                        plot_debug_dashboard.RTMAP_SECTION_TITLE, "MAPA X", 1
                    ),
                }
                for name, mutated in rt_mutations.items():
                    path = out / f"rtmap-mutation-{name}.svg"
                    path.write_text(mutated, encoding="utf-8")
                    ok, _ = verify_artifacts(
                        rt_txt,
                        rt_overlay,
                        None,
                        2,
                        report=False,
                        dashboard=path,
                        split_dir=rt_split,
                        png=True,
                    )
                    check(f"verify.rejects_{name}", not ok)

        if full_dashboard is not None and full_dashboard.exists():
            full_rtmap = re.search(
                r'data-rtmap="([^"]*)"', full_dashboard.read_text(encoding="utf-8")
            )
            check(
                "rtmap.absent_default",
                full_rtmap is not None and full_rtmap.group(1) == "absent",
            )

        # D21: overlay propaga frame/offset; nuevo frame=start_mark -> 0.
        if "exotic" in generated:
            legacy_overlay_text = generated["exotic"][1].read_text(encoding="utf-8")
            check(
                "d21.overlay_legacy_offset",
                'data-start-frame="legacy"' in legacy_overlay_text
                and 'data-start-anchor-offset-mm="47.0"' in legacy_overlay_text,
                "faltan atributos legacy en overlay",
            )
        d21_fixture = out / "fixture-d21.txt"
        d21_fixture.write_text(
            fixture_text().replace(
                "# map,begin,valid=0",
                "# map,begin,format=1,source=robotracer,valid=0,"
                "frame=start_mark,start_distance_mm=0,end_distance_mm=0,"
                "start_x_mm=-47.00,start_y_mm=0.00,start_theta_deg=0.00",
                1,
            ),
            encoding="utf-8",
        )
        d21_stream = OverlayFilter()
        d21_stop = capture_file(d21_fixture, d21_stream)
        check("d21.fixture.stop", d21_stop == STOP_DUMP_END, d21_stop)
        d21_txt = out / "d21.txt"
        atomic_write(d21_txt, filtered_text(d21_stream.kept, "file", "exotic"))
        d21_overlay = out / "d21-overlay.svg"
        try:
            render_artifacts(
                d21_txt,
                resolve_svg("exotic", None),
                "exotic",
                "20260102-030405",
                d21_overlay,
                None,
            )
            d21_text = d21_overlay.read_text(encoding="utf-8")
            check(
                "d21.overlay_new_offset_0",
                'data-start-frame="start_mark"' in d21_text
                and 'data-start-anchor-offset-mm="0.0"' in d21_text
                and 'data-start-anchor-offset-source="metadata:frame=start_mark"'
                in d21_text,
                "overlay D21 sin frame/offset 0",
            )
            d21_override = out / "d21-override-overlay.svg"
            render_artifacts(
                d21_txt,
                resolve_svg("exotic", None),
                "exotic",
                "20260102-030405",
                d21_override,
                None,
                START_ANCHOR_OFFSET_MM,
            )
            d21_override_text = d21_override.read_text(encoding="utf-8")
            check(
                "d21.overlay_explicit_override",
                'data-start-anchor-offset-mm="47.0"' in d21_override_text
                and 'data-start-anchor-offset-source="flag:start_anchor_offset_mm"'
                in d21_override_text,
                "overlay D21 override no aplicado",
            )
        except Exception as error:  # noqa: BLE001 - self-test informa el fallo
            check("d21.overlay", False, str(error))

    if failures:
        print(f"robotracer_overlay self-test: FAIL ({cases - len(failures)}/{cases})")
        for failure in failures:
            print(f"  - {failure}")
        return 1
    print(f"robotracer_overlay self-test: PASS ({cases}/{cases})")
    return 0


# ── CLI ─────────────────────────────────────────────────────────────────────
def _parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Captura y filtra odometria y dibuja overlays sobre la pista."
    )
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--from-file", type=Path, help="volcado ya grabado (offline)")
    source.add_argument("--port", help=f"puerto serie (defecto {DEFAULT_PORT})")
    parser.add_argument(
        "--baud", type=int, choices=SUPPORTED_BAUDS, default=DEFAULT_BAUD
    )
    track_group = parser.add_mutually_exclusive_group()
    track_group.add_argument(
        "--track", choices=(track_config.PROFILE_OPR, track_config.PROFILE_EXOTIC)
    )
    track_group.add_argument("--svg", type=Path)
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUTPUT_DIR)
    parser.add_argument("--timeout", type=float, default=180.0)
    parser.add_argument("--idle-timeout", type=float, default=5.0)
    parser.add_argument(
        "--plot",
        nargs="?",
        const=True,
        default=False,
        help="genera tambien -plot.svg (en captura, sin valor)",
    )
    parser.add_argument(
        "--raw",
        action="store_true",
        help="guarda el volcado completo en -raw.txt",
    )
    parser.add_argument(
        "--no-dashboard",
        action="store_true",
        help="omite el -dashboard.svg combinado",
    )
    parser.add_argument(
        "--split",
        action="store_true",
        help="genera un SVG por panel a resolucion completa",
    )
    parser.add_argument(
        "--png",
        action="store_true",
        help="genera el PNG del dashboard combinado (captura) o lo exige (--verify-artifacts)",
    )
    parser.add_argument(
        "--png-split",
        action="store_true",
        help="genera PNG por panel con --split (opt-in); con --verify-artifacts exige esos PNG",
    )
    parser.add_argument(
        "--max-points",
        type=int,
        default=plot_debug_dashboard.DEFAULT_MAX_POINTS,
        help="puntos por serie en el dashboard combinado (0 = sin limite)",
    )
    parser.add_argument(
        "--quiet", action="store_true", help="silencia el progreso por stderr"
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
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument(
        "--verify-artifacts",
        nargs=2,
        metavar=("TXT", "OVERLAY"),
        help="valida un .txt y su overlay (--plot PLOT opcional)",
    )
    parser.add_argument("--dashboard", type=Path, help="dashboard SVG a validar")
    parser.add_argument("--split-dir", type=Path, help="directorio de paneles a validar")
    parser.add_argument("--min-rows", type=int, default=2)
    return parser.parse_args(argv)


def _run(args: argparse.Namespace) -> int:
    if args.verify_artifacts:
        txt, overlay_path = (Path(item) for item in args.verify_artifacts)
        if args.plot is True:
            print(
                "--plot requiere una ruta con --verify-artifacts",
                file=sys.stderr,
            )
            return 2
        if args.split_dir is not None and args.dashboard is None:
            print("--split-dir requiere --dashboard", file=sys.stderr)
            return 2
        if args.png and args.dashboard is None and args.split_dir is None:
            print("--png requiere --dashboard o --split-dir", file=sys.stderr)
            return 2
        if args.png_split and args.split_dir is None:
            print("--png-split requiere --split-dir en --verify-artifacts", file=sys.stderr)
            return 2
        plot_path = Path(args.plot) if args.plot else None
        required = [txt, overlay_path] + ([plot_path] if plot_path else [])
        if args.dashboard is not None:
            required.append(args.dashboard)
        missing = [str(path) for path in required if not path.exists()]
        if args.split_dir is not None and not args.split_dir.is_dir():
            missing.append(str(args.split_dir))
        if missing:
            print(f"faltan artefactos: {', '.join(missing)}", file=sys.stderr)
            return 2
        ok, _ = verify_artifacts(
            txt,
            overlay_path,
            plot_path,
            max(1, args.min_rows),
            dashboard=args.dashboard,
            split_dir=args.split_dir,
            png=args.png,
            png_split=args.png_split,
        )
        return 0 if ok else 1

    if args.plot not in (False, True):
        print("--plot no acepta valor en captura", file=sys.stderr)
        return 2
    if args.max_points < 0:
        print("--max-points debe ser >= 0", file=sys.stderr)
        return 2
    if args.no_dashboard and args.png:
        print(
            "--png requiere dashboard combinado; usa --split --png-split "
            "para PNG por panel con --no-dashboard",
            file=sys.stderr,
        )
        return 2
    if args.png_split and not args.split:
        print("--png-split requiere --split", file=sys.stderr)
        return 2
    with_plot = args.plot is True
    progress = Progress(quiet=args.quiet)

    label = resolve_label(args.track, args.svg)
    svg = resolve_svg(args.track, args.svg)
    if not svg.exists():
        print(f"no existe el SVG de pista: {svg}", file=sys.stderr)
        return 2

    overlay = OverlayFilter()
    mode = "file" if args.from_file is not None else "serial"
    try:
        if args.from_file is not None:
            if not args.from_file.exists():
                print(f"no existe el fichero: {args.from_file}", file=sys.stderr)
                return 2
            stop = capture_file(args.from_file, overlay, progress)
        else:
            port = args.port or DEFAULT_PORT
            stop = capture_serial(
                port,
                args.baud,
                args.timeout,
                args.idle_timeout,
                overlay,
                progress,
            )
    except KeyboardInterrupt:
        if overlay.rows == 0:
            print("# overlay,status=interrupted,rows=0", file=sys.stderr)
            return 130
        stop = STOP_INTERRUPT
    except (OSError, ValueError) as error:
        print(f"error de captura: {error}", file=sys.stderr)
        return 2

    progress.captured(overlay, stop)
    if overlay.rows == 0:
        print(
            f"# overlay,status=empty,stop={stop},rows=0",
            file=sys.stderr,
        )
        return 2 if stop == STOP_IO_ERROR else 3

    anchor_offset = args.start_anchor_offset_mm
    anchor_disabled = args.no_start_anchor_offset
    with_dashboard = not args.no_dashboard
    paths = pick_names(
        args.output_dir,
        label,
        datetime.now(),
        with_plot=with_plot,
        with_raw=args.raw,
        with_dashboard=with_dashboard,
        with_png=args.png,
        with_split=args.split,
    )

    raw_failed = False
    dashboard_failed = False
    try:
        atomic_write(paths.txt, filtered_text(overlay.kept, mode, label))
        if paths.raw is not None:
            try:
                atomic_write(
                    paths.raw,
                    "\n".join(overlay.raw) + ("\n" if overlay.raw else ""),
                )
            except OSError as error:
                print(f"# raw,warn=write_failed,reason={error}", file=sys.stderr)
                raw_failed = True
        progress.rendering()
        render_artifacts(
            paths.txt,
            svg,
            label,
            paths.timestamp,
            paths.overlay,
            paths.plot,
            anchor_offset,
            anchor_disabled,
        )
    except (OSError, ValueError) as error:
        print(f"error de render: {error}", file=sys.stderr)
        return 2

    dashboard_path: Optional[Path] = None
    dashboard_png: Optional[Path] = None
    split_dir: Optional[Path] = None
    if with_dashboard or args.split:
        try:
            log = debug_log.parse_stream(overlay.raw)
            if log.looks_filtered():
                print(
                    f"# dashboard,warn=filtered_input,panels={len(log.panels())}",
                    file=sys.stderr,
                )
                if not (log.rtmap.valid and log.rtmap.has_data()):
                    print(
                        "# dashboard,warn=rtmap_absent,reason=filtered_input",
                        file=sys.stderr,
                    )
            result = plot_debug_dashboard.build_dashboard(
                log,
                paths.dashboard,
                max_points=args.max_points,
                png=args.png,
                png_split=args.png_split,
                split=args.split,
                split_dir=paths.panels_dir,
                title=f"{label} · {display_timestamp(paths.timestamp)}",
                label=label,
                progress=(
                    (lambda message: print(message, file=sys.stderr, flush=True))
                    if not args.quiet
                    else None
                ),
            )
            dashboard_path = result.path
            dashboard_png = result.png
            split_dir = result.split_dir
            if result.warning:
                print(
                    f"# dashboard,warn=size,bytes={result.size},"
                    f"limit={plot_debug_dashboard.DASHBOARD_MAX_BYTES},"
                    "hint=--split",
                    file=sys.stderr,
                )
        except plot_debug_dashboard.DashboardUnavailable as error:
            print(
                f"# dashboard,status=error,reason={error}",
                file=sys.stderr,
            )
            dashboard_failed = True
        except (ValueError, OSError) as error:
            print(
                f"# dashboard,status=error,reason={error}",
                file=sys.stderr,
            )
            dashboard_failed = True
        if dashboard_failed:
            if paths.dashboard is not None and paths.dashboard.exists():
                dashboard_path = paths.dashboard
            if paths.dashboard_png is not None and paths.dashboard_png.exists():
                dashboard_png = paths.dashboard_png
            if paths.panels_dir is not None and paths.panels_dir.exists():
                split_dir = paths.panels_dir

    progress.done()
    quality = "fail"
    try:
        match = re.search(
            r'data-d33="(pass|fail)"',
            paths.overlay.read_text(encoding="utf-8", errors="replace"),
        )
        if match:
            quality = match.group(1)
    except OSError:
        pass

    print(
        f"# overlay,status=ok,track={label},stop={stop},rows={overlay.rows},"
        f"quality={quality},dashboard={dashboard_path or '-'},"
        f"dashboard_png={dashboard_png or '-'},split={split_dir or '-'},"
        f"txt={paths.txt},overlay={paths.overlay},plot={paths.plot or '-'}"
    )
    code = 130 if stop == STOP_INTERRUPT else 0
    if dashboard_failed or raw_failed:
        code = 4
    return code


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = _parse_args(argv)
    if args.self_test:
        return _selftest()
    if not args.verify_artifacts and args.from_file is None and args.port is None:
        args.port = DEFAULT_PORT
    try:
        return _run(args)
    except KeyboardInterrupt:
        return 130


if __name__ == "__main__":
    sys.exit(main())

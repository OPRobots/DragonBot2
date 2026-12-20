#!/usr/bin/env python3
"""Dashboard de debug del volcado completo (F1).

Genera un SVG (y PNG/split optativos) con un panel por familia de datos del
volcado de ``main``: pose, velocidades, sensor de línea, batería, PWM, slip/gyro,
rumbo y barómetro (presión, succión, ventilador, temperatura y ambiente). Usa
matplotlib Agg de forma **lazy**: si falta, lanza
``DashboardUnavailable`` y el entrypoint conserva ``.txt``/overlay con código 4.

Uso:
    python3 tools/plot_debug_dashboard.py <volcado> --out <dashboard.svg>
        [--png] [--png-split] [--split] [--split-dir DIR] [--max-points N]
    python3 tools/plot_debug_dashboard.py --self-test

`--png` genera solo el PNG del dashboard combinado; `--png-split` (opt-in con
`--split`) genera además un PNG por panel. El progreso se emite por stderr como
`# dashboard,stage=...`.

API:
    build_dashboard(log, out, *, max_points, png, png_split, split, split_dir,
                    title, label, progress)
    decimate(t, y, max_points) -> list[tuple[float, float]]
"""

from __future__ import annotations

import html
import math
import re
import statistics
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Iterable, Optional, Sequence

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import debug_log  # noqa: E402
from debug_log import DebugLog  # noqa: E402

DEFAULT_MAX_POINTS = 6000
DASHBOARD_MAX_BYTES = 20 * 1024 * 1024
PNG_DPI = 220
# Hueco adaptativo por serie (ver ``_segments``): umbral = 4x la mediana
# del dt, acotado a [MIN_GAP_S, MAX_GAP_S]. El suelo 0.05 s conserva el corte
# previo para series rápidas (no las fragmenta más) y el techo 1.0 s sigue
# partiendo huecos reales.
GAP_FACTOR = 4.0
MIN_GAP_S = 0.05
MAX_GAP_S = 1.0

# D13: tema oscuro (el fondo coincide con las pistas).
DARK_BG = "#000000"
DARK_AXES = "#000000"
DARK_GRID = "#1f2937"
DARK_TEXT = "#e5e7eb"
DARK_MUTED = "#9ca3af"
DARK_SPINE = "#374151"
HEADER_IN = 0.95
HSPACE = 0.32
START_COLOR = "#4ade80"
END_COLOR = "#f87171"
RTMAP_TABLE_MAX_ROWS = 64
RTMAP_SECTION_TITLE = "MAPA ROBOTRACER (RTMAP)"

PANEL_ORDER = debug_log.PANEL_ORDER
RTMAP_PANELS = debug_log.RTMAP_PANELS
# Paneles opcionales: solo aparecen si el volcado trae bloques de barómetro.
BAROMETER_PANELS = ("pressure", "suction", "fan", "temperature", "ambient")
PANEL_TITLES = {
    "pose": "Pose XY",
    "linear-speed": "Velocidad lineal",
    "wheel-speed": "Velocidad de ruedas",
    "angular-speed": "Velocidad angular",
    "line-offset": "Sensor de línea",
    "battery": "Batería",
    "pwm": "PWM y tensión angular",
    "slip-gyro": "Slip, gyro y encoder",
    "heading": "Rumbo",
    "pressure": "Presión",
    "suction": "Succión",
    "fan": "Ventilador",
    "temperature": "Temperatura",
    "ambient": "Presión ambiente y delta",
    "rtmap-map": "Mapa XY RTMAP",
    "rtmap-profile": "Perfil RTMAP (omega/theta)",
    "rtmap-sectors-table": "Sectores RTMAP: tabla",
}

KIND_LABELS = {
    "control": "Control",
    "control_debug": "Control debug",
    "odometry": "Odometría",
    "odometry_debug": "Odometría debug",
    "ekf_input": "Entrada EKF 1 kHz",
    "macroarray": "Macroarray",
    "yaw_step": "Yaw step",
    "barometer": "Barómetro",
    "barometer_debug": "Barómetro debug",
    "other": "Other",
}

# D17: paleta semántica sobre #000000.
COLORS = {
    "target": "#cbd5e1",
    "ideal": "#60a5fa",
    "measured": "#fb923c",
    "ekf": "#4ade80",
    "encoder": "#c084fc",
    "gyro": "#f87171",
    "left": "#38bdf8",
    "right": "#fb7185",
    "battery": "#facc15",
    "line_offset": "#fde047",
    "pwm_left": "#38bdf8",
    "pwm_right": "#fb7185",
    "angular_voltage": "#f472b6",
    "slip": "#f87171",
    "pressure": "#38bdf8",
    "ambient": "#60a5fa",
    "delta": "#fb923c",
    "suction": "#4ade80",
    "fan": "#c084fc",
    "temperature": "#facc15",
    "zero": "#6b7280",
    "band": "#6b7280",
    "rtmap_straight": "#f8fafc",
    "rtmap_left": "#f87171",
    "rtmap_right": "#60a5fa",
    "rtmap_forced": "#c084fc",
    "rtmap_point": "#38bdf8",
    "rtmap_path": "#cbd5e1",
    "rtmap_omega": "#fb923c",
    "rtmap_theta": "#60a5fa",
    "rtmap_boundary": "#6b7280",
    "rtmap_length": "#60a5fa",
}


class DashboardUnavailable(RuntimeError):
    """matplotlib no está instalado o no se puede cargar."""


@dataclass
class Series:
    label: str
    t: list[float]
    y: list[float]
    color: str
    unit: str
    style: str = "-"
    width: float = 1.2


@dataclass
class DashboardResult:
    path: Optional[Path]
    png: Optional[Path]
    split_dir: Optional[Path]
    panels: tuple[str, ...]
    blocks: tuple[str, ...]
    points: int
    decimation: Optional[int]
    events: bool
    size: int
    warning: Optional[str]


_PLT = None


def _pyplot():
    global _PLT
    if _PLT is not None:
        return _PLT
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        matplotlib.rcParams["svg.fonttype"] = "none"
        matplotlib.rcParams.update(
            {
                "figure.facecolor": DARK_BG,
                "savefig.facecolor": DARK_BG,
                "axes.facecolor": DARK_AXES,
                "axes.edgecolor": DARK_SPINE,
                "axes.labelcolor": DARK_TEXT,
                "xtick.color": DARK_TEXT,
                "ytick.color": DARK_TEXT,
                "text.color": DARK_TEXT,
                "grid.color": DARK_GRID,
                "legend.facecolor": DARK_BG,
                "legend.edgecolor": DARK_SPINE,
            }
        )
        _PLT = plt
    except Exception as error:  # noqa: BLE001 - se traduce a error de dashboard
        raise DashboardUnavailable(
            "matplotlib no disponible: instala python3-matplotlib"
        ) from error
    return _PLT


# ── Decimación y series ─────────────────────────────────────────────────────


def decimate(t: Sequence[float], y: Sequence[float], max_points: int) -> list[tuple[float, float]]:
    """Decima preservando primero/último y min/max de cada bucket (D7)."""
    n = len(t)
    if max_points <= 0 or n <= max_points:
        return list(zip(t, y))
    buckets = max(1, max_points // 2)
    out = [(t[0], y[0])]
    for b in range(buckets):
        lo = 1 + (n - 2) * b // buckets
        hi = 1 + (n - 2) * (b + 1) // buckets
        if hi <= lo:
            continue
        i_min = min(range(lo, hi), key=lambda i: y[i])
        i_max = max(range(lo, hi), key=lambda i: y[i])
        for i in sorted({i_min, i_max}):
            out.append((t[i], y[i]))
    out.append((t[-1], y[-1]))
    return out


def _gap_threshold(points: Sequence[tuple[float, float]]) -> float:
    """Umbral de hueco adaptativo a la cadencia real de la serie.

    ``GAP_FACTOR`` veces la mediana de los intervalos positivos, acotado a
    ``[MIN_GAP_S, MAX_GAP_S]``. Con menos de dos intervalos no se parte: el
    umbral devuelto es ``math.inf``.
    """
    intervals = sorted(
        current[0] - previous[0]
        for previous, current in zip(points, points[1:])
        if current[0] > previous[0]
    )
    if len(intervals) < 2:
        return math.inf
    median = statistics.median(intervals)
    return min(max(GAP_FACTOR * median, MIN_GAP_S), MAX_GAP_S)


def _segments(points: Sequence[tuple[float, float]]) -> list[list[tuple[float, float]]]:
    """Parte una serie donde el hueco supera el umbral adaptativo; sin NaN.

    ``points`` llega con X en **segundos** (ver ``_draw_series``). El umbral
    depende de la cadencia de la propia serie (``_gap_threshold``): una serie
    regular de 20 Hz (dt 50 ms) o 1 kHz no se parte por jitter normal, pero un
    hueco real (> 1 s) sí.
    """
    if not points:
        return []
    threshold = _gap_threshold(points)
    chunks = [[points[0]]]
    for previous, current in zip(points, points[1:]):
        if current[0] - previous[0] > threshold:
            chunks.append([current])
        else:
            chunks[-1].append(current)
    return chunks


def _finite_pairs(t: Sequence[float], y: Sequence[float]) -> list[tuple[float, float]]:
    pairs = []
    for xt, yt in zip(t, y):
        if math.isfinite(xt) and math.isfinite(yt):
            pairs.append((xt, yt))
    return pairs


def _series(
    block: Optional[debug_log.Block],
    field: str,
    label: str,
    color: str,
    unit: str,
    style: str = "-",
    width: float = 1.2,
) -> Optional[Series]:
    if block is None or field not in block.data:
        return None
    times = block.data.get("t", [])
    values = block.data[field]
    pairs = _finite_pairs(times, values)
    if len(pairs) < 2:
        return None
    return Series(
        label=label,
        t=[pair[0] for pair in pairs],
        y=[pair[1] for pair in pairs],
        color=color,
        unit=unit,
        style=style,
        width=width,
    )


def _t0(log: DebugLog) -> float:
    starts = [
        block.data["t"][0]
        for block in log.selected_blocks()
        if block.data.get("t")
    ]
    if log.macroarray() is not None and log.macroarray().data.get("t"):
        starts.append(log.macroarray().data["t"][0])
    return min(starts) if starts else 0.0


def _series_for_panel(log: DebugLog, panel: str) -> list[Series]:
    control = log.select(debug_log.CONTROL_FAMILY)
    odometry = log.select(debug_log.ODOMETRY_FAMILY)
    barometer = log.select(debug_log.BAROMETER_FAMILY)
    macro = log.macroarray()
    series: list[Series] = []

    def add(item: Optional[Series]) -> None:
        if item is not None:
            series.append(item)

    if panel == "linear-speed":
        add(_series(control, "target_linear_speed", "target (control)", COLORS["target"], "mm/s", "--"))
        add(_series(control, "ideal_linear_speed", "ideal (control)", COLORS["ideal"], "mm/s"))
        add(_series(control, "measured_linear_speed", "measured (control)", COLORS["measured"], "mm/s"))
        add(_series(odometry, "linear_speed", "EKF (odometry)", COLORS["ekf"], "mm/s", "-", 1.6))
        add(_series(odometry, "encoder_v", "encoder (odometry_debug)", COLORS["encoder"], "mm/s", "--"))
    elif panel == "wheel-speed":
        if control is not None and control.kind == "control_debug":
            add(_series(control, "left_measured_linear_speed", "left (control_debug)", COLORS["left"], "mm/s"))
            add(_series(control, "right_measured_linear_speed", "right (control_debug)", COLORS["right"], "mm/s"))
        if not series and odometry is not None and odometry.kind == "odometry_debug":
            add(_series(odometry, "left_speed", "left (odometry_debug)", COLORS["left"], "mm/s"))
            add(_series(odometry, "right_speed", "right (odometry_debug)", COLORS["right"], "mm/s"))
    elif panel == "angular-speed":
        add(_series(control, "ideal_angular_speed", "ideal (control)", COLORS["ideal"], "rad/s"))
        add(_series(control, "measured_angular_speed", "measured (control)", COLORS["measured"], "rad/s"))
        add(_series(odometry, "angular_speed", "EKF (odometry)", COLORS["ekf"], "rad/s", "-", 1.6))
        add(_series(odometry, "encoder_omega", "encoder (odometry_debug)", COLORS["encoder"], "rad/s", "--"))
        add(_series(odometry, "gyro_rate", "gyro (odometry_debug)", COLORS["gyro"], "rad/s"))
    elif panel == "line-offset":
        offset = log.line_offset()
        if offset is not None:
            block, kind = offset
            add(_series(block, "line_offset", f"line_offset ({kind})", COLORS["line_offset"], "line_offset"))
    elif panel == "battery":
        if control is not None and "battery_voltage" in control.data:
            add(_series(control, "battery_voltage", "battery (control)", COLORS["battery"], "V"))
        elif macro is not None and "battery_mv" in macro.data:
            add(_series(macro, "battery_mv", "battery (macroarray)", COLORS["battery"], "mV"))
    elif panel == "pwm":
        add(_series(control, "pwm_left", "pwm_left", COLORS["pwm_left"], "PWM"))
        add(_series(control, "pwm_right", "pwm_right", COLORS["pwm_right"], "PWM"))
        add(_series(control, "angular_voltage", "angular_voltage", COLORS["angular_voltage"], "V"))
    elif panel == "slip-gyro":
        add(_series(odometry, "gyro_rate", "gyro (odometry_debug)", COLORS["gyro"], "rad/s"))
        add(_series(odometry, "encoder_omega", "encoder (odometry_debug)", COLORS["encoder"], "rad/s", "--"))
        add(_series(odometry, "gyro_bias", "gyro_bias (odometry_debug)", COLORS["gyro"], "rad/s", ":"))
    elif panel == "heading":
        add(_series(odometry, "angle", "angle (odometry)", COLORS["ekf"], "deg"))
    elif panel == "pressure":
        add(_series(barometer, "pressure_pa", "presión", COLORS["pressure"], "Pa"))
    elif panel == "suction":
        add(_series(barometer, "suction_grams", "succión", COLORS["suction"], "g"))
    elif panel == "fan":
        add(_series(barometer, "fan_speed", "ventilador", COLORS["fan"], "%"))
    elif panel == "temperature":
        add(_series(barometer, "temperature_c", "temperatura", COLORS["temperature"], "°C"))
    elif panel == "ambient":
        add(_series(barometer, "ambient_pa", "ambiente", COLORS["ambient"], "Pa"))
        add(_series(barometer, "delta_pa", "delta", COLORS["delta"], "Pa"))
    return series


# ── Dibujo ──────────────────────────────────────────────────────────────────


def _format_value(unit: str, value: float) -> str:
    if unit == "mm/s":
        return f"{value:.1f}"
    if unit in ("rad/s", "V"):
        return f"{value:.2f}"
    if unit in ("PWM", "mV", "line_offset"):
        return f"{value:.0f}"
    if unit == "deg":
        return f"{value:.1f}"
    if unit == "%":
        return f"{value:.0f}"
    if unit in ("Pa", "g", "°C"):
        return f"{value:.2f}"
    return f"{value:.2f}"


def _display_title(title: str, label: str) -> str:
    base = (title or label or "debug").strip()
    prefix = "Debug Dashboard: "
    if base.startswith(prefix):
        return base
    return prefix + base


def _stats_label(item: Series) -> str:
    values = item.y
    if not values:
        return item.label
    unit = "u" if item.unit == "line_offset" else item.unit
    suffix = f" {unit}" if unit else ""
    return (
        f"{item.label}\n"
        f"↓ {_format_value(item.unit, min(values))}  "
        f"↑ {_format_value(item.unit, max(values))}  "
        f"x̄ {_format_value(item.unit, sum(values) / len(values))}{suffix}"
    )


def _style_axes(ax) -> None:
    ax.set_facecolor(DARK_AXES)
    ax.set_axisbelow(True)
    ax.grid(True, color=DARK_GRID, linewidth=0.6)
    ax.tick_params(colors=DARK_TEXT, labelcolor=DARK_TEXT, labelsize=7)
    for spine in ax.spines.values():
        spine.set_color(DARK_SPINE)
    for label in ax.get_xticklabels() + ax.get_yticklabels():
        label.set_color(DARK_TEXT)


def _style_legend(legend) -> None:
    if legend is None:
        return
    legend.get_frame().set_facecolor(DARK_BG)
    legend.get_frame().set_alpha(0.0)
    for text in legend.get_texts():
        text.set_color(DARK_TEXT)
        text.set_fontsize(6.4)


def _outside_legend(ax, handles, labels):
    legend = ax.legend(
        handles,
        labels,
        bbox_to_anchor=(1.01, 1.0),
        loc="upper left",
        borderaxespad=0,
        frameon=False,
        fontsize=6.4,
        handlelength=1.4,
        handletextpad=0.4,
        labelspacing=0.25,
    )
    _style_legend(legend)
    return legend


def _legend_layout(ax) -> Optional[dict]:
    legend = ax.get_legend()
    if legend is None:
        return None
    ax.figure.canvas.draw()
    renderer = ax.figure.canvas.get_renderer()
    return {
        "axes": ax.get_window_extent(renderer),
        "legend": legend.get_window_extent(renderer),
        "figure": ax.figure.bbox,
        "frame_on": legend.get_frame_on(),
        "entries": len(legend.get_texts()),
        "labels": [text.get_text() for text in legend.get_texts()],
        "facecolor": ax.figure.get_facecolor(),
        "axes_facecolor": ax.get_facecolor(),
    }


def _draw_series(ax, item: Series, t0: float, max_points: int, state: dict) -> None:
    points = decimate(item.t, item.y, max_points) if max_points > 0 else list(zip(item.t, item.y))
    if max_points > 0 and len(item.t) > max_points:
        state["decimated"] = True
    state["points"] = max(state["points"], len(points))
    xs = [(point[0] - t0) / 1000.0 for point in points]
    ys = [point[1] for point in points]
    segments = _segments(list(zip(xs, ys)))
    for index, chunk in enumerate(segments):
        ax.plot(
            [point[0] for point in chunk],
            [point[1] for point in chunk],
            color=item.color,
            linestyle=item.style,
            linewidth=item.width,
            label=item.label if index == 0 else None,
        )


def _draw_events(ax, log: DebugLog, t0: float, first: bool) -> bool:
    drawn = False
    for event in log.events:
        if event.event not in (1, 2):
            continue
        x = (event.t_ms - t0) / 1000.0
        color = START_COLOR if event.event == 1 else END_COLOR
        ax.axvline(x, color=color, linestyle=":", linewidth=1.0, alpha=0.9)
        if first:
            ax.text(
                x,
                1.01,
                "START" if event.event == 1 else "END",
                transform=ax.get_xaxis_transform(),
                color=color,
                fontsize=7,
                ha="center",
                va="bottom",
            )
        drawn = True
    return drawn


def _draw_pose(ax, log: DebugLog, max_points: int, state: dict) -> None:
    from matplotlib.lines import Line2D

    odometry = log.select(debug_log.ODOMETRY_FAMILY)
    if odometry is None or not odometry.has("pos_x", "pos_y"):
        return
    pairs = _finite_pairs(odometry.data["pos_x"], odometry.data["pos_y"])
    if len(pairs) < 2:
        return
    x_values = [pair[0] for pair in pairs]
    y_values = [pair[1] for pair in pairs]
    if max_points > 0 and len(pairs) > max_points:
        stride = max(1, math.ceil(len(pairs) / max_points))
        pairs = pairs[::stride]
        if pairs[-1] != (odometry.data["pos_x"][-1], odometry.data["pos_y"][-1]):
            pairs.append((odometry.data["pos_x"][-1], odometry.data["pos_y"][-1]))
        state["decimated"] = True
    state["points"] = max(state["points"], len(pairs))
    xs = [pair[0] for pair in pairs]
    ys = [pair[1] for pair in pairs]
    ax.plot(xs, ys, color=COLORS["ekf"], linewidth=1.4)
    ax.plot([xs[0]], [ys[0]], marker="o", color=COLORS["ekf"], markersize=5)
    ax.plot([xs[-1]], [ys[-1]], marker="s", color=COLORS["ekf"], markersize=5)
    ax.annotate(
        "inicio",
        (xs[0], ys[0]),
        textcoords="offset points",
        xytext=(6, 6),
        fontsize=7,
        color=DARK_MUTED,
    )
    ax.annotate(
        "fin",
        (xs[-1], ys[-1]),
        textcoords="offset points",
        xytext=(6, -10),
        fontsize=7,
        color=DARK_MUTED,
    )
    times = odometry.data["t"]
    for event in log.events:
        if event.event not in (1, 2):
            continue
        nearest = min(range(len(times)), key=lambda index: abs(times[index] - event.t_ms))
        ax.annotate(
            "START" if event.event == 1 else "END",
            (odometry.data["pos_x"][nearest], odometry.data["pos_y"][nearest]),
            textcoords="offset points",
            xytext=(6, 10 if event.event == 1 else -14),
            fontsize=7,
            color=START_COLOR if event.event == 1 else END_COLOR,
        )
        state["events"] = True

    def _stats(prefix: str, values: Sequence[float]) -> str:
        return (
            f"{prefix}\n"
            f"↓ {_format_value('mm', min(values))}  "
            f"↑ {_format_value('mm', max(values))}\n"
            f"x̄ {_format_value('mm', sum(values) / len(values))} mm"
        )

    handles = [
        Line2D([0], [0], color=COLORS["ekf"], linewidth=1.4),
        Line2D([0], [0], color="none"),
        Line2D([0], [0], color="none"),
        Line2D(
            [0],
            [0],
            marker="o",
            color="none",
            markerfacecolor=COLORS["ekf"],
            markeredgecolor=COLORS["ekf"],
        ),
        Line2D(
            [0],
            [0],
            marker="s",
            color="none",
            markerfacecolor=COLORS["ekf"],
            markeredgecolor=COLORS["ekf"],
        ),
    ]
    labels = [
        "EKF (odometry)",
        _stats("x", x_values),
        _stats("y", y_values),
        "● inicio",
        "■ fin",
    ]
    _outside_legend(ax, handles, labels)


def _draw_temporal(ax, log: DebugLog, panel: str, t0: float, max_points: int, state: dict, first: bool, label_x: bool) -> None:
    series = _series_for_panel(log, panel)
    twin = None
    handles = []
    labels = []
    if panel == "pwm":
        pwm_series = [item for item in series if item.unit == "PWM"]
        angular_series = [item for item in series if item.unit == "V"]
        for item in pwm_series:
            _draw_series(ax, item, t0, max_points, state)
        if pwm_series:
            handles.extend(ax.get_legend_handles_labels()[0])
            labels.extend(_stats_label(item) for item in pwm_series)
        if angular_series:
            twin = ax.twinx()
            for item in angular_series:
                _draw_series(twin, item, t0, max_points, state)
            handles.extend(twin.get_legend_handles_labels()[0])
            labels.extend(_stats_label(item) for item in angular_series)
            twin.set_ylabel("V", fontsize=8, color=DARK_TEXT)
            twin.tick_params(colors=DARK_TEXT, labelcolor=DARK_TEXT, labelsize=7)
            for spine in twin.spines.values():
                spine.set_color(DARK_SPINE)
    else:
        for item in series:
            _draw_series(ax, item, t0, max_points, state)
        if series:
            handles = ax.get_legend_handles_labels()[0]
            labels = [_stats_label(item) for item in series]

    _style_axes(ax)
    ax.set_title(PANEL_TITLES[panel], fontsize=9, loc="left", color=DARK_TEXT)
    if label_x:
        ax.set_xlabel("t (s)", fontsize=8, color=DARK_TEXT)
    if panel == "linear-speed":
        ax.set_ylabel("mm/s", fontsize=8, color=DARK_TEXT)
    elif panel == "wheel-speed":
        ax.set_ylabel("mm/s", fontsize=8, color=DARK_TEXT)
    elif panel == "angular-speed":
        ax.set_ylabel("rad/s", fontsize=8, color=DARK_TEXT)
        ax.axhline(0, color=COLORS["zero"], linestyle=":", linewidth=0.9)
    elif panel == "line-offset":
        ax.set_ylabel("line_offset (u; 80 u/sensor)", fontsize=8, color=DARK_TEXT)
        ax.axhline(920, color=COLORS["band"], linestyle="--", linewidth=0.9)
        ax.axhline(-920, color=COLORS["band"], linestyle="--", linewidth=0.9)
        ax.text(
            0.99,
            0.02,
            "bandas ±920 · 24 sensores · 80 u/sensor",
            transform=ax.transAxes,
            ha="right",
            va="bottom",
            fontsize=6,
            color=DARK_MUTED,
        )
    elif panel == "battery":
        unit = series[0].unit if series else "V"
        ax.set_ylabel(unit, fontsize=8, color=DARK_TEXT)
    elif panel == "pwm":
        ax.set_ylabel("PWM", fontsize=8, color=DARK_TEXT)
        ax.text(
            0.99,
            0.02,
            "MOTORS_MAX_PWM=1049",
            transform=ax.transAxes,
            ha="right",
            va="bottom",
            fontsize=6,
            color=DARK_MUTED,
        )
    elif panel == "slip-gyro":
        ax.set_ylabel("rad/s", fontsize=8, color=DARK_TEXT)
        odometry = log.select(debug_log.ODOMETRY_FAMILY)
        if odometry is not None and "slip" in odometry.data:
            slip_times = odometry.data["t"]
            slip_values = odometry.data["slip"]
            xs = [(value - t0) / 1000.0 for value in slip_times]
            if len(xs) > 1:
                try:
                    import numpy as np

                    ax.fill_between(
                        np.asarray(xs),
                        np.zeros(len(xs)),
                        np.ones(len(xs)),
                        where=np.asarray(slip_values) > 0.5,
                        transform=ax.get_xaxis_transform(),
                        color=COLORS["slip"],
                        alpha=0.12,
                        linewidth=0,
                    )
                except Exception:  # noqa: BLE001 - la sombra es opcional
                    pass
    elif panel == "heading":
        ax.set_ylabel("deg", fontsize=8, color=DARK_TEXT)

    if handles:
        _outside_legend(ax, handles, labels)
    if first:
        state["events"] = _draw_events(ax, log, t0, first) or state["events"]
    else:
        _draw_events(ax, log, t0, False)


# ── RTMAP ────────────────────────────────────────────────────────────────────


def sector_type(flags: int) -> str:
    flags = int(flags)
    if flags & 0x0008:
        return "RECTA FORZADA"
    if flags & 0x0001 and flags & 0x0002:
        return "IZQUIERDA"
    if flags & 0x0001 and flags & 0x0004:
        return "DERECHA"
    return "RECTA"


def _sector_color(name: str) -> str:
    return {
        "RECTA": COLORS["rtmap_straight"],
        "IZQUIERDA": COLORS["rtmap_left"],
        "DERECHA": COLORS["rtmap_right"],
        "RECTA FORZADA": COLORS["rtmap_forced"],
    }.get(name, COLORS["rtmap_straight"])


def _rtmap_sector_start_indices(point_count: int, sectors: list[dict]) -> list[int]:
    total_samples = sum(int(sector.get("samples", 0) or 0) for sector in sectors)
    cursor = max(0, point_count - total_samples)
    starts: list[int] = []
    for sector in sectors:
        starts.append(cursor)
        cursor += int(sector.get("samples", 0) or 0)
    return starts


def _rtmap_status(log: DebugLog) -> str:
    rt = log.rtmap
    if not rt.header_present:
        return "absent"
    if not rt.valid:
        return "invalid"
    if not rt.has_data():
        return "empty"
    return "valid"


def _rtmap_header_number(
    header: dict, key: str, default: float = 0.0
) -> float:
    value = header.get(key, default)
    if isinstance(value, (int, float)):
        return float(value)
    try:
        return float(str(value).strip())
    except (TypeError, ValueError):
        return float(default)


def _rtmap_summary_line(log: DebugLog) -> Optional[str]:
    rt = log.rtmap
    if not rt.header_present:
        return None
    if not rt.valid:
        return "RTMAP: valid=0"
    if not rt.has_data():
        return "RTMAP: valid=1 · sin datos"
    header = rt.header
    length_mm = _rtmap_header_number(header, "length_mm")
    length_sum = sum(
        _rtmap_header_number(sector, "length_mm") for sector in rt.sectors
    )
    delta = length_mm - length_sum
    heading_mrad = _rtmap_header_number(header, "heading_mrad")
    heading_deg = heading_mrad / 1000.0 * 180.0 / math.pi
    flags = header.get("flags", 0)
    flags_hex = header.get("flags_hex") or (
        f"0x{int(flags):04X}" if isinstance(flags, (int, float)) else "0x0000"
    )
    delta_text = f"{delta:.0f}" if abs(delta - round(delta)) < 1e-6 else f"{delta:g}"
    text = (
        f"RTMAP: valid=1 · gen={header.get('gen', '-')} · "
        f"{len(rt.points)} pts · {len(rt.sectors)} sectores · "
        f"{length_mm / 1000.0:.2f} m · rumbo {heading_deg:.2f}° · "
        f"Δ {delta_text} mm · flags {flags_hex} · "
        f"wheel_scale/sep={header.get('wheel_scale_x100', '-')}/"
        f"{header.get('wheel_sep_x100', '-')}"
    )
    if rt.warnings:
        text += " · Avisos: " + ",".join(rt.warnings)
    return text


def _rtmap_table_rows(log: DebugLog, max_rows: Optional[int]) -> int:
    if not log.rtmap.valid:
        return 0
    count = len(log.rtmap.sectors)
    return count if max_rows is None else min(count, max_rows)


def _rtmap_panel_height(log: DebugLog, panel: str) -> float:
    if panel == "rtmap-map":
        return 4.6
    if panel == "rtmap-profile":
        return 2.8
    rows = _rtmap_table_rows(log, RTMAP_TABLE_MAX_ROWS)
    return max(1.2, 0.55 + 0.14 * rows)


def _create_rtmap_axes(fig, spec, panel: str):
    return [fig.add_subplot(spec)]


def _decimate_points(points: list[dict], max_points: int) -> tuple[list[dict], bool]:
    if max_points <= 0 or len(points) <= max_points:
        return list(points), False
    stride = max(1, math.ceil(len(points) / max_points))
    out = list(points[::stride])
    if out[-1] is not points[-1]:
        out.append(points[-1])
    return out, True


def _decimate_points_slice(points: list[dict], stride: int) -> list[dict]:
    if stride <= 1 or len(points) <= 2:
        return list(points)
    out = list(points[::stride])
    if out[-1] is not points[-1]:
        out.append(points[-1])
    return out


def _rtmap_stats(prefix: str, values: Sequence[float], unit: str) -> str:
    if not values:
        return prefix
    suffix = f" {unit}" if unit else ""
    return (
        f"{prefix}\n"
        f"↓ {_format_value(unit, min(values))}  "
        f"↑ {_format_value(unit, max(values))}  "
        f"x̄ {_format_value(unit, sum(values) / len(values))}{suffix}"
    )


def _draw_rtmap_map(ax, log: DebugLog, max_points: int, state: dict) -> None:
    from matplotlib.lines import Line2D

    rt = log.rtmap
    points = list(rt.points)
    sectors = list(rt.sectors)
    stride = 1
    if max_points > 0 and len(points) > max_points:
        stride = max(1, math.ceil(len(points) / max_points))
        state["decimated"] = True
    drawn_points = _decimate_points_slice(points, stride)
    interval = _rtmap_header_number(rt.header, "interval_mm")

    if len(drawn_points) >= 2:
        xs = [float(p.get("x_mm", 0)) for p in drawn_points]
        ys = [float(p.get("y_mm", 0)) for p in drawn_points]
        ax.plot(xs, ys, color=COLORS["rtmap_path"], linewidth=1.2)

    type_counts: dict[str, int] = {}
    first_entry = None
    last_exit = None
    sector_starts = _rtmap_sector_start_indices(len(points), sectors)
    for sector_index, sector in enumerate(sectors):
        flags = int(sector.get("flags", 0))
        stype = sector_type(flags)
        type_counts[stype] = type_counts.get(stype, 0) + 1
        color = _sector_color(stype)
        entry_x = float(sector.get("entry_x_cm", 0)) * 10.0
        entry_y = float(sector.get("entry_y_cm", 0)) * 10.0
        exit_x = float(sector.get("exit_x_cm", 0)) * 10.0
        exit_y = float(sector.get("exit_y_cm", 0)) * 10.0
        if first_entry is None:
            first_entry = (entry_x, entry_y)
        last_exit = (exit_x, exit_y)
        start_idx = None
        end_idx = None
        if points and interval > 0:
            start_idx = sector_starts[sector_index]
            samples = int(sector.get("samples", 0) or 0)
            end_idx = min(start_idx + samples, len(points) - 1)
        drew_path = False
        midpoint = ((entry_x + exit_x) / 2.0, (entry_y + exit_y) / 2.0)
        if (
            len(points) >= 2
            and start_idx is not None
            and end_idx is not None
            and 0 <= start_idx < end_idx
        ):
            segment = _decimate_points_slice(points[start_idx : end_idx + 1], stride)
            if len(segment) >= 2:
                seg_x = [float(p.get("x_mm", 0)) for p in segment]
                seg_y = [float(p.get("y_mm", 0)) for p in segment]
                ax.plot(seg_x, seg_y, color=color, linewidth=1.6)
                mid = segment[len(segment) // 2]
                midpoint = (float(mid.get("x_mm", 0)), float(mid.get("y_mm", 0)))
                drew_path = True
        if not drew_path:
            ax.plot([entry_x, exit_x], [entry_y, exit_y], color=color, linewidth=1.6)
        ax.plot([entry_x], [entry_y], marker="o", markersize=2.5, color=color)
        ax.plot([exit_x], [exit_y], marker="x", markersize=3.0, color=color)
        ax.annotate(
            str(sector.get("idx", "")),
            midpoint,
            fontsize=5,
            color=DARK_MUTED,
            ha="center",
            va="bottom",
        )

    if len(points) >= 2:
        start_point = (
            float(points[0].get("x_mm", 0)),
            float(points[0].get("y_mm", 0)),
        )
        end_point = (
            float(points[-1].get("x_mm", 0)),
            float(points[-1].get("y_mm", 0)),
        )
    else:
        start_point = first_entry or (0.0, 0.0)
        end_point = last_exit or (0.0, 0.0)
    ax.plot([start_point[0]], [start_point[1]], marker="o", markersize=5, color=COLORS["rtmap_point"])
    ax.plot([end_point[0]], [end_point[1]], marker="s", markersize=5, color=COLORS["rtmap_point"])
    ax.annotate("inicio", start_point, textcoords="offset points", xytext=(6, 6), fontsize=7, color=DARK_MUTED)
    ax.annotate("fin", end_point, textcoords="offset points", xytext=(6, -10), fontsize=7, color=DARK_MUTED)

    _style_axes(ax)
    ax.set_title(PANEL_TITLES["rtmap-map"], fontsize=9, loc="left", color=DARK_TEXT)
    ax.set_xlabel("x (mm)", fontsize=8, color=DARK_TEXT)
    ax.set_ylabel("y (mm)", fontsize=8, color=DARK_TEXT)
    ax.set_aspect("equal", adjustable="datalim")

    handles = []
    labels = []
    if len(points) >= 2:
        handles.append(Line2D([0], [0], color=COLORS["rtmap_path"], linewidth=1.2))
        labels.append("RT_POINT")
    for stype in ("RECTA", "IZQUIERDA", "DERECHA", "RECTA FORZADA"):
        count = type_counts.get(stype, 0)
        if count:
            handles.append(Line2D([0], [0], color=_sector_color(stype), linewidth=1.6))
            labels.append(f"{stype} ({count})")
    handles.append(
        Line2D(
            [0], [0], marker="o", color="none", markerfacecolor=COLORS["rtmap_point"],
            markeredgecolor=COLORS["rtmap_point"],
        )
    )
    labels.append("● inicio")
    handles.append(
        Line2D(
            [0], [0], marker="s", color="none", markerfacecolor=COLORS["rtmap_point"],
            markeredgecolor=COLORS["rtmap_point"],
        )
    )
    labels.append("■ fin")
    if handles:
        _outside_legend(ax, handles, labels)
    state["points"] = max(state["points"], len(drawn_points))


def _draw_rtmap_profile(ax, log: DebugLog, max_points: int, state: dict) -> None:
    from matplotlib.lines import Line2D

    rt = log.rtmap
    points = list(rt.points)
    sectors = list(rt.sectors)
    _style_axes(ax)
    ax.set_title(PANEL_TITLES["rtmap-profile"], fontsize=9, loc="left", color=DARK_TEXT)
    ax.set_xlabel("distancia (m)", fontsize=8, color=DARK_TEXT)
    ax.set_ylabel("omega (rad/s)", fontsize=8, color=DARK_TEXT)
    point_distances_mm: list[float] = []
    if points:
        point_distances_mm.append(0.0)
        for index in range(1, len(points)):
            prev_point = points[index - 1]
            point = points[index]
            step_mm = math.hypot(
                float(point.get("x_mm", 0)) - float(prev_point.get("x_mm", 0)),
                float(point.get("y_mm", 0)) - float(prev_point.get("y_mm", 0)),
            )
            point_distances_mm.append(point_distances_mm[-1] + step_mm)
    sector_starts = _rtmap_sector_start_indices(len(points), sectors)
    if sectors:
        if points and point_distances_mm:
            for start in sector_starts:
                source_index = min(max(start, 0), len(point_distances_mm) - 1)
                boundary_m = point_distances_mm[source_index] / 1000.0
                ax.axvline(boundary_m, color=COLORS["rtmap_boundary"], linestyle="--", linewidth=0.7, alpha=0.7)
            ax.axvline(point_distances_mm[-1] / 1000.0, color=COLORS["rtmap_boundary"], linestyle="--", linewidth=0.7, alpha=0.7)
        else:
            for sector in sectors:
                entry_m = _rtmap_header_number(sector, "entry_mm") / 1000.0
                ax.axvline(entry_m, color=COLORS["rtmap_boundary"], linestyle="--", linewidth=0.7, alpha=0.7)
            last = sectors[-1]
            end_m = (
                _rtmap_header_number(last, "entry_mm")
                + _rtmap_header_number(last, "length_mm")
            ) / 1000.0
            ax.axvline(end_m, color=COLORS["rtmap_boundary"], linestyle="--", linewidth=0.7, alpha=0.7)
    ax.axhline(0, color=COLORS["zero"], linestyle=":", linewidth=0.9)
    if points:
        x_values = [distance_mm / 1000.0 for distance_mm in point_distances_mm]
        omega = [float(p.get("omega_rads", 0)) for p in points]
        theta = [float(p.get("theta_deg", 0)) for p in points]
        omega_label = "omega"
        theta_label = "theta"
    elif sectors:
        x_values = [
            _rtmap_header_number(sector, "entry_mm") / 1000.0
            for sector in sectors
        ]
        omega = [
            _rtmap_header_number(sector, "mean_omega_crads") / 100.0
            for sector in sectors
        ]
        theta = [
            _rtmap_header_number(sector, "entry_theta_ddeg") / 10.0
            for sector in sectors
        ]
        omega_label = "omega media"
        theta_label = "theta entrada"
    else:
        ax.text(0.5, 0.5, "sin puntos RT_POINT", transform=ax.transAxes, ha="center", va="center", color=DARK_MUTED)
        state["points"] = max(state["points"], 0)
        return
    omega_series = Series(omega_label, x_values, omega, COLORS["rtmap_omega"], "rad/s")
    theta_series = Series(theta_label, x_values, theta, COLORS["rtmap_theta"], "deg")
    drawn = 0
    for series in (omega_series, theta_series):
        if max_points > 0 and len(series.t) > max_points:
            state["decimated"] = True
        if max_points > 0:
            plotted = decimate(series.t, series.y, max_points)
        else:
            plotted = list(zip(series.t, series.y))
        drawn = max(drawn, len(plotted))
    omega_plot = decimate(omega_series.t, omega_series.y, max_points) if max_points > 0 else list(zip(omega_series.t, omega_series.y))
    theta_plot = decimate(theta_series.t, theta_series.y, max_points) if max_points > 0 else list(zip(theta_series.t, theta_series.y))
    ax.plot([p[0] for p in omega_plot], [p[1] for p in omega_plot], color=COLORS["rtmap_omega"], linewidth=1.4)
    twin = ax.twinx()
    twin.plot([p[0] for p in theta_plot], [p[1] for p in theta_plot], color=COLORS["rtmap_theta"], linewidth=1.4)
    twin.set_ylabel("theta (deg)", fontsize=8, color=DARK_TEXT)
    twin.tick_params(colors=DARK_TEXT, labelcolor=DARK_TEXT, labelsize=7)
    for spine in twin.spines.values():
        spine.set_color(DARK_SPINE)
    handles = [
        Line2D([0], [0], color=COLORS["rtmap_omega"], linewidth=1.4),
        Line2D([0], [0], color=COLORS["rtmap_theta"], linewidth=1.4),
    ]
    labels = [_stats_label(omega_series), _stats_label(theta_series)]
    _outside_legend(ax, handles, labels)
    state["points"] = max(state["points"], drawn)


def _draw_rtmap_table(ax, log: DebugLog, state: dict, max_rows: Optional[int]) -> None:
    from matplotlib.lines import Line2D

    rt = log.rtmap
    sectors = list(rt.sectors)
    rows = sectors if max_rows is None else sectors[:max_rows]
    state["table_rows"] = len(rows)
    ax.axis("off")
    ax.set_title(PANEL_TITLES["rtmap-sectors-table"], fontsize=9, loc="left", color=DARK_TEXT)
    if not rows:
        ax.text(0.5, 0.5, "sin sectores", transform=ax.transAxes, ha="center", va="center", color=DARK_MUTED, fontsize=10)
        state["points"] = max(state["points"], 0)
        return
    headers = ["#", "Tipo", "Entrada (m)", "L (mm)", "R (mm)", "Δθ (°)", "ω̄ (rad/s)", "Slip", "Muestras"]
    cell_text = []
    for sector in rows:
        flags = int(sector.get("flags", 0))
        cell_text.append(
            [
                str(sector.get("idx", "")),
                sector_type(flags),
                f"{float(sector.get('entry_mm', 0) or 0) / 1000.0:.2f}",
                str(int(float(sector.get("length_mm", 0) or 0))),
                str(int(float(sector.get("radius_mm", 0) or 0))),
                f"{float(sector.get('heading_ddeg', 0) or 0) / 10.0:+.1f}",
                f"{float(sector.get('mean_omega_crads', 0) or 0) / 100.0:+.2f}",
                str(int(float(sector.get("slip_count", 0) or 0))),
                str(int(float(sector.get("samples", 0) or 0))),
            ]
        )
    note = None
    if max_rows is not None and len(sectors) > len(rows):
        note = f"… {len(sectors) - len(rows)} más"
    bbox = [0.0, 0.08 if note else 0.02, 1.0, 0.88 if note else 0.96]
    table = ax.table(
        cellText=cell_text,
        colLabels=headers,
        loc="upper center",
        cellLoc="center",
        colLoc="center",
        bbox=bbox,
    )
    table.auto_set_font_size(False)
    table.set_fontsize(7 if len(rows) <= 20 else 6)
    for (row_index, col_index), cell in table.get_celld().items():
        cell.set_facecolor(DARK_BG)
        cell.set_edgecolor(DARK_SPINE)
        text = cell.get_text()
        text.set_color(DARK_TEXT)
        if row_index == 0:
            text.set_fontweight("bold")
        elif col_index == 1:
            data_index = row_index - 1
            if 0 <= data_index < len(rows):
                text.set_color(_sector_color(sector_type(int(rows[data_index].get("flags", 0)))))
    if note:
        ax.text(0.02, 0.02, note, transform=ax.transAxes, color=DARK_MUTED, fontsize=8, ha="left", va="bottom")
    types = sorted({sector_type(int(s.get("flags", 0))) for s in sectors})
    handles = [Line2D([0], [0], color=_sector_color(stype), linewidth=4) for stype in types]
    if handles:
        _outside_legend(ax, handles, types)
    state["points"] = max(state["points"], len(rows))


def _draw_rtmap_panel(
    fig,
    axes: Sequence,
    log: DebugLog,
    panel: str,
    max_points: int,
    state: dict,
    max_rows: Optional[int],
) -> None:
    if panel == "rtmap-map":
        _draw_rtmap_map(axes[0], log, max_points, state)
    elif panel == "rtmap-profile":
        _draw_rtmap_profile(axes[0], log, max_points, state)
    elif panel == "rtmap-sectors-table":
        _draw_rtmap_table(axes[0], log, state, max_rows)


def _dashboard_layout(height: float) -> dict[str, float]:
    return {
        "top": 1.0 - HEADER_IN / height,
        "hspace": HSPACE,
        "header_in": HEADER_IN,
    }


def _header(
    fig,
    log: DebugLog,
    display_title: str,
    decimation: Optional[int],
    height: float,
    t0: float,
) -> int:
    total = sum(block.samples() for block in log.blocks)
    ends = [block.data["t"][-1] for block in log.blocks if block.data.get("t")]
    end = max(ends) if ends else t0
    kind_text = " · ".join(
        f"{KIND_LABELS.get(block.kind, block.kind)} {block.samples()}"
        for block in log.blocks
    )
    decimation_text = (
        f"{decimation} pts/serie"
        if decimation
        else "ninguna (resolución completa)"
    )
    lines = [
        f"Bloques: {kind_text} · Decimación: {decimation_text}",
        f"Muestras: {total} · Rango: 0.00–{(end - t0) / 1000.0:.2f} s",
    ]
    extra = []
    if log.looks_filtered():
        extra.append("Aviso: entrada filtrada (solo odometría)")
    rtmap_line = _rtmap_summary_line(log)
    if rtmap_line:
        extra.append(rtmap_line)
    if extra:
        lines.append(" · ".join(extra))
    fig.text(
        0.012,
        1.0 - 0.18 / height,
        display_title,
        fontsize=13,
        fontweight="bold",
        va="top",
        color=DARK_TEXT,
    )
    for index, line in enumerate(lines[:3]):
        fig.text(
            0.012,
            1.0 - (0.36 + index * 0.16) / height,
            line,
            fontsize=6.8,
            va="top",
            color=DARK_MUTED,
        )
    return len(lines)


def _panel_figure(
    log: DebugLog,
    panel: str,
    t0: float,
    max_points: int,
    state: dict,
    title: str,
    label: str,
):
    plt = _pyplot()
    display = _display_title(title, label)
    panel_title = f"{display} · {PANEL_TITLES[panel]}"
    if panel in RTMAP_PANELS:
        if panel == "rtmap-sectors-table":
            rows = _rtmap_table_rows(log, None)
            height = max(2.0, 0.55 + 0.14 * rows)
            bottom = 0.08
        elif panel == "rtmap-map":
            height = 7.0
            bottom = 0.10
        else:
            height = 3.2
            bottom = 0.18
        fig = plt.figure(figsize=(14, height))
        fig.patch.set_facecolor(DARK_BG)
        grid = fig.add_gridspec(1, 1)
        axes = _create_rtmap_axes(fig, grid[0, 0], panel)
        _draw_rtmap_panel(fig, axes, log, panel, max_points, state, None)
        layout = _dashboard_layout(height)
        fig.subplots_adjust(
            top=layout["top"],
            bottom=bottom,
            left=0.06 if panel != "rtmap-map" else 0.08,
            right=0.80 if panel == "rtmap-map" else 0.76,
        )
        fig.text(
            0.012,
            1.0 - 0.18 / height,
            panel_title,
            fontsize=10 if panel == "rtmap-map" else 9,
            va="top",
            color=DARK_TEXT,
        )
        return fig
    if panel == "pose":
        height = 7.0
        fig = plt.figure(figsize=(8, height))
        right = 0.82
        bottom = 0.10
    else:
        height = 3.2
        fig = plt.figure(figsize=(14, height))
        right = 0.76
        bottom = 0.20
    fig.patch.set_facecolor(DARK_BG)
    ax = fig.add_subplot(111)
    if panel == "pose":
        _draw_pose(ax, log, max_points, state)
        _style_axes(ax)
        ax.set_title(PANEL_TITLES[panel], fontsize=10, loc="left", color=DARK_TEXT)
        ax.set_xlabel("x (mm)", fontsize=9, color=DARK_TEXT)
        ax.set_ylabel("y (mm)", fontsize=9, color=DARK_TEXT)
        ax.set_aspect("equal", adjustable="datalim")
        ax.tick_params(colors=DARK_TEXT, labelcolor=DARK_TEXT, labelsize=8)
    else:
        _draw_temporal(ax, log, panel, t0, max_points, state, True, True)
    layout = _dashboard_layout(height)
    fig.subplots_adjust(
        top=layout["top"],
        bottom=bottom,
        left=0.075 if panel != "pose" else 0.12,
        right=right,
    )
    fig.text(
        0.012,
        1.0 - 0.18 / height,
        panel_title,
        fontsize=10 if panel == "pose" else 9,
        va="top",
        color=DARK_TEXT,
    )
    if log.looks_filtered():
        fig.text(
            0.012,
            1.0 - 0.36 / height,
            "Aviso: entrada filtrada (solo odometría)",
            fontsize=7,
            va="top",
            color=DARK_MUTED,
        )
    return fig


def _save_svg(fig, path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(
        path,
        format="svg",
        bbox_inches="tight",
        facecolor=fig.get_facecolor(),
        transparent=False,
        metadata={"Date": None},
    )


def _save_png(fig, path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(
        path,
        format="png",
        dpi=PNG_DPI,
        bbox_inches="tight",
        facecolor=fig.get_facecolor(),
        transparent=False,
    )
    # D13: PNG sin canal alfa (matplotlib Agg suele escribir RGBA).
    try:
        from PIL import Image

        with Image.open(path) as image:
            if image.mode == "RGBA":
                image.convert("RGB").save(
                    path, format="PNG", dpi=(PNG_DPI, PNG_DPI)
                )
    except Exception:  # noqa: BLE001 - sin Pillow se conserva el PNG de Agg
        pass


def _inject_attributes(path: Path, attributes: dict[str, str]) -> None:
    text = path.read_text(encoding="utf-8")
    match = re.search(r"<svg\b[^>]*>", text)
    if match is None:
        raise OSError(f"SVG sin etiqueta <svg>: {path}")
    tag = match.group(0)
    extra = "".join(
        f' {key}="{html.escape(str(value), quote=True)}"'
        for key, value in attributes.items()
    )
    replacement = tag[:-1] + extra + ">"
    path.write_text(text.replace(tag, replacement, 1), encoding="utf-8")


def _unique_kinds(log: DebugLog) -> tuple[str, ...]:
    seen: list[str] = []
    for block in log.blocks:
        if block.kind not in seen:
            seen.append(block.kind)
    return tuple(seen)


def _selected_kinds(log: DebugLog) -> tuple[str, ...]:
    selected = {id(block) for block in log.selected_blocks()}
    return tuple(
        block.kind for block in log.blocks if id(block) in selected
    )


def build_dashboard(
    log: DebugLog,
    out: Optional[Path | str],
    *,
    max_points: int = DEFAULT_MAX_POINTS,
    png: bool = False,
    png_split: bool = False,
    split: bool = False,
    split_dir: Optional[Path | str] = None,
    title: str = "",
    label: str = "",
    layout_state: Optional[dict] = None,
    progress: Optional[Callable[[str], None]] = None,
) -> DashboardResult:
    panels = tuple(log.panels())
    if not panels:
        raise ValueError("sin paneles representables")
    if out is None and not split:
        raise ValueError("sin salida: out=None exige split=True")

    emit = progress or (lambda _message: None)
    plt = _pyplot()
    t0 = _t0(log)
    state = {"decimated": False, "points": 0, "events": False, "table_rows": 0}
    blocks = _unique_kinds(log)
    selected = _selected_kinds(log)
    display_title = _display_title(title, label)
    rtmap_status = _rtmap_status(log)
    rtmap_present = [panel for panel in panels if panel in RTMAP_PANELS]
    base_panels = [panel for panel in panels if panel not in RTMAP_PANELS]

    path: Optional[Path] = None
    png_path: Optional[Path] = None
    size = 0
    warning: Optional[str] = None
    decimation: Optional[int] = None

    if out is not None:
        emit("# dashboard,stage=combined")
        path = Path(out)
        pose = "pose" in base_panels
        temporal = [panel for panel in base_panels if panel != "pose"]
        base_heights = ([4.6] if pose else []) + [2.2] * len(temporal)
        ratios = list(base_heights)
        if rtmap_present:
            ratios.append(0.45)
            ratios.extend(_rtmap_panel_height(log, panel) for panel in rtmap_present)
        height = sum(ratios) + 1.6
        fig = plt.figure(figsize=(16, height))
        fig.patch.set_facecolor(DARK_BG)
        grid = fig.add_gridspec(len(ratios), 1, height_ratios=ratios)
        row = 0
        if pose:
            ax = fig.add_subplot(grid[row, 0])
            _draw_pose(ax, log, max_points, state)
            _style_axes(ax)
            ax.set_title(PANEL_TITLES["pose"], fontsize=9, loc="left", color=DARK_TEXT)
            ax.set_xlabel("x (mm)", fontsize=8, color=DARK_TEXT)
            ax.set_ylabel("y (mm)", fontsize=8, color=DARK_TEXT)
            ax.set_aspect("equal", adjustable="datalim")
            ax.tick_params(colors=DARK_TEXT, labelcolor=DARK_TEXT, labelsize=7)
            row += 1
        first = True
        axes_by_panel = {}
        for index, panel in enumerate(temporal):
            if first:
                ax = fig.add_subplot(grid[row, 0])
                first_ax = ax
            else:
                ax = fig.add_subplot(grid[row, 0], sharex=first_ax)
            axes_by_panel[panel] = ax
            _draw_temporal(
                ax,
                log,
                panel,
                t0,
                max_points,
                state,
                first,
                index == len(temporal) - 1,
            )
            first = False
            row += 1
        if rtmap_present:
            section_ax = fig.add_subplot(grid[row, 0])
            section_ax.axis("off")
            section_ax.text(
                0.0,
                0.55,
                RTMAP_SECTION_TITLE,
                transform=section_ax.transAxes,
                fontsize=11,
                fontweight="bold",
                color=DARK_TEXT,
                ha="left",
                va="center",
            )
            row += 1
            for panel in rtmap_present:
                axes = _create_rtmap_axes(fig, grid[row, 0], panel)
                _draw_rtmap_panel(
                    fig,
                    axes,
                    log,
                    panel,
                    max_points,
                    state,
                    RTMAP_TABLE_MAX_ROWS,
                )
                row += 1
        decimation = max_points if state["decimated"] and max_points > 0 else None
        header_lines = _header(fig, log, display_title, decimation, height, t0)
        if layout_state is not None:
            layout_state["header_lines"] = header_lines
        layout = _dashboard_layout(height)
        fig.subplots_adjust(
            top=layout["top"],
            bottom=0.055,
            left=0.06,
            right=0.79,
            hspace=layout["hspace"],
        )
        if layout_state is not None and axes_by_panel:
            representative = axes_by_panel.get("pwm") or next(iter(axes_by_panel.values()))
            layout_state["combined"] = _legend_layout(representative)
        _save_svg(fig, path)
        if png:
            png_path = path.with_suffix(".png")
            _save_png(fig, png_path)
        plt.close(fig)
        _inject_attributes(
            path,
            {
                "data-dashboard": "1",
                "data-theme": "dark",
                "data-legend": "outside",
                "data-secondary-axis": "none",
                "data-title": display_title,
                "data-blocks": ",".join(blocks),
                "data-selected": ",".join(selected) or "-",
                "data-panels": ",".join(panels),
                "data-decimation": str(decimation) if decimation else "none",
                "data-points": str(max_points if decimation else state["points"]),
                "data-events": "1" if state["events"] else "0",
                "data-rtmap": rtmap_status,
                "data-rtmap-points": str(len(log.rtmap.points) if log.rtmap.header_present else 0),
                "data-rtmap-sectors": str(len(log.rtmap.sectors) if log.rtmap.header_present else 0),
                "data-rtmap-panels": ",".join(rtmap_present) or "-",
                "data-rtmap-warnings": ",".join(log.rtmap.warnings) or "-",
                "data-rtmap-table-rows": str(
                    state.get("table_rows", 0) if rtmap_status == "valid" else 0
                ),
            },
        )
        size = path.stat().st_size
        if size > DASHBOARD_MAX_BYTES:
            warning = f"size={size} > limit={DASHBOARD_MAX_BYTES}"

    split_path = Path(split_dir) if split_dir is not None else None
    if split:
        if split_path is None:
            base = path if path is not None else Path("dashboard.svg")
            stem = base.stem
            if stem.endswith("-dashboard"):
                stem = stem[: -len("-dashboard")]
            split_path = base.parent / f"{stem}-panels"
        split_path.mkdir(parents=True, exist_ok=True)
        total_panels = len(panels)
        for panel_index, panel in enumerate(panels, 1):
            emit(
                f"# dashboard,stage=split,panel={panel_index}/{total_panels},name={panel}"
            )
            split_state = {"decimated": False, "points": 0, "events": False}
            fig = _panel_figure(log, panel, t0, 0, split_state, title, label)
            if layout_state is not None:
                layout_state.setdefault("split", {})[panel] = _legend_layout(
                    fig.axes[0]
                )
            panel_path = split_path / f"{panel}.svg"
            _save_svg(fig, panel_path)
            if png_split:
                _save_png(fig, panel_path.with_suffix(".png"))
            plt.close(fig)
            _inject_attributes(
                panel_path,
                {
                    "data-panel": panel,
                    "data-theme": "dark",
                    "data-legend": "outside",
                    "data-secondary-axis": "none",
                    "data-title": f"{display_title} · {PANEL_TITLES[panel]}",
                    "data-points": str(split_state["points"]),
                },
            )

    emit("# dashboard,stage=done")
    return DashboardResult(
        path=path,
        png=png_path,
        split_dir=split_path if split else None,
        panels=panels,
        blocks=blocks,
        points=state["points"],
        decimation=decimation,
        events=state["events"],
        size=size,
        warning=warning,
    )


# ── Self-test ───────────────────────────────────────────────────────────────


def _make_long_stream(rows: int = 50000) -> str:
    lines = [
        "t,target_linear_speed,ideal_linear_speed,measured_linear_speed,"
        "ideal_angular_speed,measured_angular_speed,line_offset,battery_voltage,"
        "left_measured_linear_speed,right_measured_linear_speed,pwm_left,pwm_right,"
        "angular_voltage",
    ]
    for i in range(rows):
        t = i * 1.0
        peak = 2500.0 if i == rows // 2 else 1200.0
        lines.append(
            f"{t:.3f},1300,1200,{peak},0.4,0.42,10,12.0,1100,1200,400,410,2.5"
        )
    lines.append(
        "t,left_speed,right_speed,angular_speed,left_mm,right_mm,pos_x,pos_y,angle,"
        "linear_speed,encoder_omega,encoder_v,gyro_rate,gyro_bias,slip,dt,line_offset,"
        "var_x,var_y,var_theta"
    )
    for i in range(rows):
        t = i * 1.0
        lines.append(
            f"{t:.3f},1190,1210,0.4,{i * 0.5:.2f},{i * 0.5:.2f},"
            f"{1000 * math.sin(i / 9000.0):.2f},{1000 * math.cos(i / 9000.0):.2f},"
            f"{(i * 0.01) % 360:.2f},1200,0.4,1200,0.42,0.0,0.0,0.001,20,1,1,0.0001"
        )
    return "\n".join(lines) + "\n"


def _attribute(path: Path, name: str) -> Optional[str]:
    text = path.read_text(encoding="utf-8", errors="replace")
    match = re.search(rf'{name}="([^"]*)"', text)
    return match.group(1) if match else None


def _has_nan(text: str) -> bool:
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


def _relative_luminance(color: str) -> float:
    color = color.lstrip("#")
    channels = [int(color[index : index + 2], 16) / 255.0 for index in (0, 2, 4)]
    linear = [
        value / 12.92 if value <= 0.04045 else ((value + 0.055) / 1.055) ** 2.4
        for value in channels
    ]
    return 0.2126 * linear[0] + 0.7152 * linear[1] + 0.0722 * linear[2]


def _contrast_ratio(foreground: str, background: str) -> float:
    a = _relative_luminance(foreground)
    b = _relative_luminance(background)
    lighter, darker = max(a, b), min(a, b)
    return (lighter + 0.05) / (darker + 0.05)


def _png_color_type(path: Path) -> int:
    return path.read_bytes()[25]


def _legend_geometry_ok(layout: dict) -> bool:
    axes = layout["axes"]
    legend = layout["legend"]
    figure = layout["figure"]
    outside = legend.x0 >= axes.x1 - 1.0
    inside = (
        legend.x0 >= figure.x0 - 1.0
        and legend.x1 <= figure.x1 + 1.0
        and legend.y0 >= figure.y0 - 1.0
        and legend.y1 <= figure.y1 + 1.0
    )
    overlap_width = max(0.0, min(legend.x1, axes.x1) - max(legend.x0, axes.x0))
    overlap_height = max(0.0, min(legend.y1, axes.y1) - max(legend.y0, axes.y0))
    return outside and inside and overlap_width * overlap_height == 0.0


def _selftest() -> int:
    failures: list[str] = []
    cases = 0

    def check(name: str, condition: bool, detail: str = "") -> None:
        nonlocal cases
        cases += 1
        if not condition:
            failures.append(f"{name}{(': ' + detail) if detail else ''}")

    fixture = debug_log.FIXTURE
    if not fixture.exists():
        print(f"plot_debug_dashboard self-test: FAIL (falta {fixture})")
        return 1
    log = debug_log.parse_file(fixture)

    with tempfile.TemporaryDirectory() as folder:
        base = Path(folder)

        title = "exotic · 2026-12-08 14:13:28"
        display_title = f"Debug Dashboard: {title}"
        layout_state: dict = {}

        # 1) Fixture: 9 paneles exactos en orden y atributos F1b.
        print("H7 theme")
        dashboard = base / "fixture-dashboard.svg"
        result = build_dashboard(
            log,
            dashboard,
            title=title,
            label="exotic",
            layout_state=layout_state,
        )
        expected = [panel for panel in PANEL_ORDER if panel not in BAROMETER_PANELS and panel not in RTMAP_PANELS]
        check("panels.exact", list(result.panels) == expected, str(result.panels))
        check("panels.attr", _attribute(dashboard, "data-panels") == ",".join(expected))
        check("attrs.dashboard", _attribute(dashboard, "data-dashboard") == "1")
        check("attrs.theme", _attribute(dashboard, "data-theme") == "dark")
        check("attrs.legend", _attribute(dashboard, "data-legend") == "outside")
        check(
            "attrs.secondary", _attribute(dashboard, "data-secondary-axis") == "none"
        )
        check("attrs.title", _attribute(dashboard, "data-title") == display_title)
        check(
            "attrs.blocks",
            _attribute(dashboard, "data-blocks")
            == "control,control_debug,odometry,odometry_debug,macroarray",
            str(_attribute(dashboard, "data-blocks")),
        )
        check(
            "attrs.selected",
            _attribute(dashboard, "data-selected") == "control_debug,odometry_debug",
            str(_attribute(dashboard, "data-selected")),
        )
        check("attrs.events", _attribute(dashboard, "data-events") == "1")
        check("attrs.decimation", _attribute(dashboard, "data-decimation") == "none")
        points_attr = _attribute(dashboard, "data-points")
        check("attrs.points", points_attr is not None and int(points_attr) > 0, str(points_attr))

        text = dashboard.read_text(encoding="utf-8", errors="replace")
        combined_face = layout_state.get("combined", {}).get("facecolor")
        combined_axes_face = layout_state.get("combined", {}).get("axes_facecolor")
        check(
            "theme.bg",
            combined_face is not None
            and tuple(round(value, 3) for value in combined_face[:3]) == (0, 0, 0),
            str(combined_face),
        )
        check(
            "theme.axes_bg",
            combined_axes_face is not None
            and tuple(round(value, 3) for value in combined_axes_face[:3]) == (0, 0, 0),
            str(combined_axes_face),
        )
        check("theme.no_white", "#ffffff" not in text.lower())
        check("theme.text", DARK_TEXT in text and DARK_MUTED in text)
        check("theme.grid", DARK_GRID in text and DARK_SPINE in text)
        check(
            "theme.contrast_text",
            _contrast_ratio(DARK_TEXT, DARK_BG) >= 4.5
            and _contrast_ratio(DARK_MUTED, DARK_BG) >= 4.5,
            f"{_contrast_ratio(DARK_TEXT, DARK_BG):.2f}/"
            f"{_contrast_ratio(DARK_MUTED, DARK_BG):.2f}",
        )
        for key, color in COLORS.items():
            if key in ("zero", "band"):
                continue
            check(
                f"theme.contrast.{key}",
                _contrast_ratio(color, DARK_BG) >= 3.0,
                f"{_contrast_ratio(color, DARK_BG):.2f}",
            )

        # 2) Títulos, unidades, leyenda con stats y bandas.
        print("H8 header")
        for panel in expected:
            check(f"title.{panel}", PANEL_TITLES[panel] in text)
        for token in ("mm/s", "rad/s", "80 u/sensor", "±920", "PWM", "deg", "mm", "V"):
            check(f"units.{token}", token in text)
        check("header.title", display_title in text)
        check("header.timestamp", "2026-12-08 14:13:28" in text)
        for token in ("Bloques:", "Muestras:", "Rango:", "Decimación:"):
            check(f"header.{token}", token in text)
        for label in ("Control debug", "Odometría debug", "Macroarray"):
            check(f"header.label.{label}", label in text)
        header_lines = int(layout_state.get("header_lines", 99))
        check("header.lines", 1 <= header_lines <= 3, str(header_lines))
        fixture_height = 4.6 + 2.2 * 8 + 1.6
        fixture_layout = _dashboard_layout(fixture_height)
        check("header.top", fixture_layout["top"] >= 0.93, str(fixture_layout["top"]))
        check("header.hspace", fixture_layout["hspace"] <= 0.36)
        last_line_in = 0.36 + 0.16 * (header_lines - 1) + 0.10
        check(
            "header.gap",
            0.0 < HEADER_IN - last_line_in <= 0.35,
            str(HEADER_IN - last_line_in),
        )
        combined_layout = layout_state.get("combined")
        check(
            "legend.combined.geometry",
            bool(combined_layout) and _legend_geometry_ok(combined_layout),
        )
        check(
            "legend.combined.frame",
            bool(combined_layout) and combined_layout["frame_on"] is False,
        )
        check(
            "legend.combined.entries",
            bool(combined_layout) and combined_layout["entries"] == 3,
            str(combined_layout.get("entries") if combined_layout else None),
        )
        combined_labels = "\n".join(combined_layout["labels"]) if combined_layout else ""
        check(
            "legend.stats",
            "↓" in combined_labels
            and "↑" in combined_labels
            and "x̄" in combined_labels,
        )
        check(
            "legend.units",
            "PWM" in combined_labels and "V" in combined_labels,
        )
        check("stats.min", "↓" in text and "↑" in text and "x̄" in text)
        check("decimation.note", "Decimación" in text)
        check("events.labels", "START" in text and "END" in text)
        check("size.limit", result.size <= DASHBOARD_MAX_BYTES, str(result.size))
        check("no_nan", not _has_nan(text))

        # 3) Decimación corta: sin pérdida.
        short_t = list(range(100))
        short_y = [float(i) for i in short_t]
        check("decimate.short", len(decimate(short_t, short_y, 6000)) == 100)

        # 4) Decimación larga: <=6000+2, pico preservado.
        long_t = [float(i) for i in range(50000)]
        long_y = [0.0] * 50000
        long_y[25000] = 999.0
        points = decimate(long_t, long_y, 6000)
        check("decimate.long", len(points) <= 6002, str(len(points)))
        check("decimate.peak", max(point[1] for point in points) == 999.0)

        # 5) Dashboard largo: presupuesto y decimación.
        stream = _make_long_stream()
        long_log = debug_log.parse_stream(stream.splitlines())
        long_dashboard = base / "long-dashboard.svg"
        long_result = build_dashboard(long_log, long_dashboard, title="long", label="long")
        check("long.panels", len(long_result.panels) == 9, str(long_result.panels))
        long_attr = _attribute(long_dashboard, "data-decimation")
        long_points = _attribute(long_dashboard, "data-points")
        check("long.decimated", long_attr == "6000", str(long_attr))
        check(
            "long.points",
            long_points is not None and int(long_points) <= 6002,
            str(long_points),
        )
        check("long.size", long_dashboard.stat().st_size <= DASHBOARD_MAX_BYTES, str(long_dashboard.stat().st_size))

        # 6) Split y PNG a resolución completa.
        print("H9 legend")
        split_dir = base / "fixture-panels"
        split_layout_state: dict = {}
        split_progress: list[str] = []
        split_result = build_dashboard(
            log,
            None,
            max_points=300,
            png=True,
            split=True,
            split_dir=split_dir,
            title=title,
            label="exotic",
            layout_state=split_layout_state,
            progress=split_progress.append,
        )
        svgs = sorted(path.name for path in split_dir.glob("*.svg"))
        pngs = sorted(path.name for path in split_dir.glob("*.png"))
        check("split.files", svgs == sorted(f"{panel}.svg" for panel in expected), str(svgs))
        check("split.pngs_default", pngs == [], str(pngs))
        check(
            "split.progress",
            split_progress
            and split_progress[0] == "# dashboard,stage=split,panel=1/9,name=pose"
            and split_progress[-1] == "# dashboard,stage=done",
            str(split_progress[:2]),
        )
        check("split.dir", split_result.split_dir == split_dir)
        for panel in expected:
            check(
                f"split.panel.{panel}",
                _attribute(split_dir / f"{panel}.svg", "data-panel") == panel,
            )
            check(
                f"split.theme.{panel}",
                _attribute(split_dir / f"{panel}.svg", "data-theme") == "dark"
                and _attribute(split_dir / f"{panel}.svg", "data-legend") == "outside"
                and _attribute(split_dir / f"{panel}.svg", "data-secondary-axis")
                == "none",
            )
            check(
                f"split.title.{panel}",
                _attribute(split_dir / f"{panel}.svg", "data-title")
                == f"{display_title} · {PANEL_TITLES[panel]}",
                str(_attribute(split_dir / f"{panel}.svg", "data-title")),
            )
        heading_split_text = (split_dir / "heading.svg").read_text(encoding="utf-8")
        check("split.no_distance", "distancia (m)" not in heading_split_text)
        heading_layout = split_layout_state.get("split", {}).get("heading", {})
        check(
            "split.theme.bg",
            tuple(round(value, 3) for value in heading_layout.get("facecolor", (1, 1, 1, 1))[:3])
            == (0, 0, 0),
            str(heading_layout.get("facecolor")),
        )
        check(
            "split.theme.axes_bg",
            tuple(
                round(value, 3)
                for value in heading_layout.get("axes_facecolor", (1, 1, 1, 1))[:3]
            )
            == (0, 0, 0),
            str(heading_layout.get("axes_facecolor")),
        )
        check("split.theme.no_white", "#ffffff" not in heading_split_text.lower())
        for panel in ("pwm", "pose"):
            layout = split_layout_state.get("split", {}).get(panel)
            check(
                f"split.legend.geometry.{panel}",
                bool(layout) and _legend_geometry_ok(layout),
            )
            check(
                f"split.legend.frame.{panel}",
                bool(layout) and layout["frame_on"] is False,
            )
        pwm_layout = split_layout_state.get("split", {}).get("pwm")
        check(
            "split.legend.pwm_entries",
            bool(pwm_layout) and pwm_layout["entries"] == 3,
            str(pwm_layout.get("entries") if pwm_layout else None),
        )
        pose_layout = split_layout_state.get("split", {}).get("pose")
        pose_labels = "\n".join(pose_layout["labels"]) if pose_layout else ""
        check(
            "split.legend.pose_icons",
            "● inicio" in pose_labels and "■ fin" in pose_labels,
        )
        check("split.full_res", int(_attribute(split_dir / "heading.svg", "data-points") or 0) == 399)

        # 7) PNG combinado sin split.
        png_dashboard = base / "png-dashboard.svg"
        combined_progress: list[str] = []
        png_result = build_dashboard(
            log,
            png_dashboard,
            png=True,
            title=title,
            label="exotic",
            progress=combined_progress.append,
        )
        check("png.path", png_result.png == png_dashboard.with_suffix(".png"))
        check(
            "png.progress",
            combined_progress
            == ["# dashboard,stage=combined", "# dashboard,stage=done"],
            str(combined_progress),
        )
        check(
            "png.header",
            png_result.png is not None
            and png_result.png.read_bytes()[:8] == b"\x89PNG\r\n\x1a\n",
        )
        check(
            "png.opaque",
            png_result.png is not None and _png_color_type(png_result.png) == 2,
            str(_png_color_type(png_result.png)) if png_result.png else "-",
        )
        check("png.no_split", not (base / "png-panels").exists())

        # 8) Sin paneles -> ValueError.
        empty = debug_log.parse_stream(["t,foo,bar", "0,1,2", "1,3,4"])
        try:
            build_dashboard(empty, base / "empty.svg")
            check("empty.raises", False)
        except ValueError:
            check("empty.raises", True)

        # 9) Hueco de 5 s: varios tramos, render partido y sin nan.
        print("H10 layout")
        gap_log = debug_log.parse_stream(
            [
                "t,pos_x,pos_y,angle,linear_speed,angular_speed,line_offset,slip",
                "0,0,0,0,1,0.1,0,0",
                "20,1,1,1,1,0.1,0,0",
                "5020,2,2,2,1,0.1,0,0",
                "5040,3,3,3,1,0.1,0,0",
            ]
        )
        gap_points = [(value / 1000.0, y) for value, y in zip([0, 20, 5020, 5040], [0, 1, 2, 3])]
        check("gap.segments", len(_segments(gap_points)) == 2, str(_segments(gap_points)))
        normal_points = [(value / 1000.0, y) for value, y in zip([0, 20, 40], [0, 1, 2])]
        check("gap.normal", len(_segments(normal_points)) == 1, str(_segments(normal_points)))
        # 9b) Barómetro a 20 Hz con jitter 45–65 ms: una sola línea.
        jitter_points: list[tuple[float, float]] = []
        elapsed = 0.0
        for index, dt_ms in enumerate((65, 45, 50, 60, 55) * 8):
            jitter_points.append((elapsed, 101000.0 + index))
            elapsed += dt_ms / 1000.0
        check(
            "gap.jitter_barometer",
            len(_segments(jitter_points)) == 1,
            str(len(_segments(jitter_points))),
        )
        # 9c) Hueco real de 1,5 s entre muestras regulares: sí parte.
        real_gap = [
            (0.0, 0.0),
            (0.05, 1.0),
            (0.10, 2.0),
            (1.60, 3.0),
            (1.65, 4.0),
        ]
        check(
            "gap.real_gap",
            len(_segments(real_gap)) == 2,
            str(len(_segments(real_gap))),
        )
        gap_dashboard = base / "gap-dashboard.svg"
        gap_result = build_dashboard(
            gap_log, gap_dashboard, title=title, label="gap"
        )
        gap_text = gap_dashboard.read_text(encoding="utf-8", errors="replace")
        check("gap.no_nan", not _has_nan(gap_text))
        check("gap.panels", gap_result.panels == ("pose", "linear-speed", "angular-speed", "line-offset", "heading"), str(gap_result.panels))
        gap_split = base / "gap-panels"
        build_dashboard(
            gap_log,
            None,
            split=True,
            split_dir=gap_split,
            title=title,
            label="gap",
        )
        gap_heading = (gap_split / "heading.svg").read_text(encoding="utf-8")
        check(
            "gap.render_split",
            gap_heading.count(f"stroke: {COLORS['ekf']}") >= 3,
            str(gap_heading.count(f"stroke: {COLORS['ekf']}")),
        )
        normal_log = debug_log.parse_stream(
            [
                "t,pos_x,pos_y,angle,linear_speed,angular_speed,line_offset,slip",
                "0,0,0,0,1,0.1,0,0",
                "20,1,1,1,1,0.1,0,0",
                "40,2,2,2,1,0.1,0,0",
                "60,3,3,3,1,0.1,0,0",
            ]
        )
        normal_split = base / "normal-panels"
        build_dashboard(
            normal_log,
            None,
            split=True,
            split_dir=normal_split,
            title=title,
            label="normal",
        )
        normal_heading = (normal_split / "heading.svg").read_text(encoding="utf-8")
        check(
            "gap.render_normal",
            normal_heading.count(f"stroke: {COLORS['ekf']}") == 2,
            str(normal_heading.count(f"stroke: {COLORS['ekf']}")),
        )
        check("layout.no_distance", "distancia (m)" not in text)
        check("layout.split_no_distance", "distancia (m)" not in normal_heading)

        # 10) Determinismo y sin `Date:`.
        first = base / "repeat-a.svg"
        second = base / "repeat-b.svg"
        build_dashboard(log, first, title="repeat", label="exotic")
        build_dashboard(log, second, title="repeat", label="exotic")
        check(
            "repeat.panels",
            _attribute(first, "data-panels") == _attribute(second, "data-panels"),
        )
        check("repeat.no_date", "Date:" not in first.read_text(encoding="utf-8"))

        # 11) Barómetro: paneles propios sin tocar los del fixture.
        barometer_log = debug_log.parse_stream(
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
        barometer_dashboard = base / "barometer-dashboard.svg"
        barometer_result = build_dashboard(
            barometer_log,
            barometer_dashboard,
            title="barometro",
            label="barometro",
        )
        check(
            "barometer.panels",
            list(barometer_result.panels) == list(BAROMETER_PANELS),
            str(barometer_result.panels),
        )
        check(
            "barometer.selected",
            _attribute(barometer_dashboard, "data-selected") == "barometer_debug",
            str(_attribute(barometer_dashboard, "data-selected")),
        )
        barometer_text = barometer_dashboard.read_text(
            encoding="utf-8", errors="replace"
        )
        for panel in barometer_result.panels:
            check(f"barometer.title.{panel}", PANEL_TITLES[panel] in barometer_text)
        check(
            "barometer.blocks",
            _attribute(barometer_dashboard, "data-blocks")
            == "barometer,barometer_debug",
        )

        # RTMAP: fixture valido, split, decimacion, cap 64, fallback y valid=0.
        check("rtmap.absent", _attribute(dashboard, "data-rtmap") == "absent")
        if debug_log.RTMAP_FIXTURE.exists():
            rtlog = debug_log.parse_file(debug_log.RTMAP_FIXTURE)
            rt_layout: dict = {}
            rt_dashboard = base / "rtmap-dashboard.svg"
            rt_result = build_dashboard(
                rtlog,
                rt_dashboard,
                title=title,
                label="exotic",
                layout_state=rt_layout,
            )
            expected_rt = expected + list(RTMAP_PANELS)
            check(
                "rtmap.panels_order",
                list(rt_result.panels) == expected_rt,
                str(rt_result.panels),
            )
            check("rtmap.attr", _attribute(rt_dashboard, "data-rtmap") == "valid")
            check(
                "rtmap.attrs_counts",
                _attribute(rt_dashboard, "data-rtmap-points") == "120"
                and _attribute(rt_dashboard, "data-rtmap-sectors") == "6"
                and _attribute(rt_dashboard, "data-rtmap-table-rows") == "6"
                and _attribute(rt_dashboard, "data-rtmap-warnings") == "-"
                and _attribute(rt_dashboard, "data-rtmap-panels")
                == ",".join(RTMAP_PANELS),
            )
            rt_text = rt_dashboard.read_text(encoding="utf-8", errors="replace")
            check("rtmap.section_title", RTMAP_SECTION_TITLE in rt_text)
            check("rtmap.summary_text", "RTMAP: valid=1" in rt_text and "wheel_scale/sep=" in rt_text)
            check(
                "rtmap.header_lines",
                int(rt_layout.get("header_lines", 99)) <= 3,
                str(rt_layout.get("header_lines")),
            )
            for panel in RTMAP_PANELS:
                check(f"rtmap.title.{panel}", PANEL_TITLES[panel] in rt_text)
            check(
                "rtmap.map_labels",
                "x (mm)" in rt_text and "y (mm)" in rt_text and "inicio" in rt_text and "fin" in rt_text,
            )
            check(
                "rtmap.profile_labels",
                "distancia (m)" in rt_text and "omega (rad/s)" in rt_text and "theta (deg)" in rt_text,
            )
            check(
                "rtmap.table_headers",
                all(token in rt_text for token in ("Tipo", "Entrada (m)", "L (mm)", "R (mm)", "Δθ (°)", "ω̄ (rad/s)", "Slip", "Muestras")),
            )
            check("rtmap.no_nan", not _has_nan(rt_text))
            check("rtmap.no_white", "#ffffff" not in rt_text.lower())
            check("rtmap.size", rt_dashboard.stat().st_size <= DASHBOARD_MAX_BYTES)

            rt_split = base / "rtmap-panels"
            rt_split_result = build_dashboard(
                rtlog,
                None,
                split=True,
                png=True,
                split_dir=rt_split,
                title=title,
                label="exotic",
            )
            rt_svgs = sorted(path.name for path in rt_split.glob("*.svg"))
            rt_pngs = sorted(path.name for path in rt_split.glob("*.png"))
            check(
                "rtmap.split_files",
                rt_svgs == sorted(f"{panel}.svg" for panel in expected_rt)
                and rt_pngs == []
                and rt_split_result.split_dir == rt_split,
                str(rt_svgs),
            )
            for panel in RTMAP_PANELS:
                check(
                    f"rtmap.split_panel.{panel}",
                    _attribute(rt_split / f"{panel}.svg", "data-panel") == panel,
                )

            dec_dashboard = base / "rtmap-dec.svg"
            dec_split = base / "rtmap-dec-panels"
            build_dashboard(
                rtlog,
                dec_dashboard,
                max_points=50,
                split=True,
                split_dir=dec_split,
                title=title,
                label="exotic",
            )
            check(
                "rtmap.decimation",
                _attribute(dec_dashboard, "data-decimation") == "50"
                and _attribute(dec_dashboard, "data-points") == "50",
                f"{_attribute(dec_dashboard, 'data-decimation')}/{_attribute(dec_dashboard, 'data-points')}",
            )
            check(
                "rtmap.split_full_res",
                _attribute(dec_split / "rtmap-map.svg", "data-points") == "120"
                and _attribute(dec_split / "rtmap-profile.svg", "data-points") == "120",
            )

        sector_header = (
            "# RT_SECTOR,idx,entry_mm,length_mm,entry_x_cm,entry_y_cm,"
            "entry_theta_ddeg,exit_x_cm,exit_y_cm,exit_theta_ddeg,heading_ddeg,"
            "radius_mm,chord_mm,samples,slip_count,flags,mean_omega_crads"
        )
        no_points_log = debug_log.parse_stream(
            [
                "# RTMAP valid=1 gen=1 interval_mm=10 samples=0 sectors=1 "
                "length_mm=100 heading_mrad=1745 wheel_scale_x100=1 "
                "wheel_sep_x100=1 flags=0x0001",
                sector_header,
                "RT_SECTOR,0,0,100,0,0,0,10,0,0,1000,0,100,10,0,0x0003,0",
            ]
        )
        no_points_dash = base / "rtmap-no-points.svg"
        no_points_result = build_dashboard(
            no_points_log, no_points_dash, title=title, label="exotic"
        )
        no_points_text = no_points_dash.read_text(encoding="utf-8", errors="replace")
        check(
            "rtmap.fallback_no_points",
            list(no_points_result.panels) == list(RTMAP_PANELS)
            and "theta (deg)" in no_points_text
            and "omega (rad/s)" in no_points_text
            and "↓" in no_points_text
            and "↑" in no_points_text
            and "inicio" in no_points_text
            and "fin" in no_points_text,
        )
        points_only_log = debug_log.parse_stream(
            [
                "# RTMAP valid=1 gen=1 interval_mm=10 samples=2 sectors=0 "
                "length_mm=0 heading_mrad=0 wheel_scale_x100=1 wheel_sep_x100=1 "
                "flags=0x0001",
                "# RT_POINT,idx,x_mm,y_mm,theta_deg,omega_rads",
                "RT_POINT,0,0,0,0,0",
                "RT_POINT,1,10,5,10,0.2",
            ]
        )
        points_only_dash = base / "rtmap-points-only.svg"
        points_only_split = base / "rtmap-points-only-panels"
        points_only_result = build_dashboard(
            points_only_log,
            points_only_dash,
            split=True,
            png=True,
            png_split=True,
            split_dir=points_only_split,
            title=title,
            label="exotic",
        )
        points_only_text = points_only_dash.read_text(encoding="utf-8", errors="replace")
        check(
            "rtmap.points_only_panels",
            list(points_only_result.panels) == ["rtmap-map", "rtmap-profile"]
            and _attribute(points_only_dash, "data-rtmap") == "valid"
            and _attribute(points_only_dash, "data-rtmap-panels")
            == "rtmap-map,rtmap-profile"
            and _attribute(points_only_dash, "data-rtmap-table-rows") == "0"
            and "theta (deg)" in points_only_text
            and "omega (rad/s)" in points_only_text,
            str(points_only_result.panels),
        )
        check(
            "rtmap.points_only_split",
            sorted(path.name for path in points_only_split.glob("*.svg"))
            == ["rtmap-map.svg", "rtmap-profile.svg"],
        )
        check(
            "rtmap.points_only_png_split",
            points_only_result.png is not None
            and points_only_result.png.exists()
            and sorted(path.name for path in points_only_split.glob("*.png"))
            == ["rtmap-map.png", "rtmap-profile.png"]
            and (points_only_split / "rtmap-map.png").read_bytes()[:8]
            == b"\x89PNG\r\n\x1a\n",
        )
        corrupt_log = debug_log.parse_stream(
            [
                "# RTMAP valid=1 gen=1 interval_mm=abc samples=1 sectors=0 "
                "length_mm=abc heading_mrad=abc wheel_scale_x100=1 "
                "wheel_sep_x100=1 flags=0x0001",
                "# RT_POINT,idx,x_mm,y_mm,theta_deg,omega_rads",
                "RT_POINT,0,0,0,0,0",
            ]
        )
        corrupt_dash = base / "rtmap-corrupt-header.svg"
        corrupt_result = build_dashboard(
            corrupt_log, corrupt_dash, title=title, label="exotic"
        )
        corrupt_text = corrupt_dash.read_text(encoding="utf-8", errors="replace")
        check(
            "rtmap.corrupt_header_safe",
            bool(corrupt_result.panels)
            and _attribute(corrupt_dash, "data-rtmap") == "valid"
            and "invalid_header" in (_attribute(corrupt_dash, "data-rtmap-warnings") or "")
            and "Avisos:" in corrupt_text,
            str(_attribute(corrupt_dash, "data-rtmap-warnings")),
        )
        if debug_log.RTMAP_FIXTURE.exists():
            rt_fixture_lines = debug_log.RTMAP_FIXTURE.read_text(encoding="utf-8").splitlines()
            rt_index = next(
                (
                    index
                    for index, line in enumerate(rt_fixture_lines)
                    if line.startswith("# RTMAP")
                ),
                len(rt_fixture_lines),
            )
            barometer_lines = [
                "t,adc_p,adc_t,temperature_c,pressure_pa,ambient_pa,delta_pa,suction_grams,fan_speed,flags",
                "0,1000,2000,25.0,101325.0,101325.0,0.0,0.0,0,3",
                "50,1001,2001,25.0,101320.0,101325.0,5.0,1.9,20,3",
            ]
            bar_log = debug_log.parse_stream(
                rt_fixture_lines[:rt_index] + barometer_lines + rt_fixture_lines[rt_index:]
            )
            bar_dash = base / "rtmap-barometer.svg"
            bar_result = build_dashboard(
                bar_log, bar_dash, title=title, label="exotic"
            )
            check(
                "rtmap.barometer_17_panels",
                list(bar_result.panels)
                == expected + list(BAROMETER_PANELS) + list(RTMAP_PANELS)
                and len(bar_result.panels) == 17,
                str(bar_result.panels),
            )

        invalid_lines = debug_log.FIXTURE.read_text(encoding="utf-8").splitlines() + [
            "# RTMAP valid=0"
        ]
        invalid_log = debug_log.parse_stream(invalid_lines)
        invalid_dash = base / "rtmap-invalid.svg"
        invalid_result = build_dashboard(
            invalid_log, invalid_dash, title=title, label="exotic"
        )
        check(
            "rtmap.invalid_no_panels",
            list(invalid_result.panels) == expected
            and _attribute(invalid_dash, "data-rtmap") == "invalid",
            str(invalid_result.panels),
        )

        big_lines = [
            "# RTMAP valid=1 gen=1 interval_mm=10 samples=0 sectors=70 "
            "length_mm=700 heading_mrad=0 wheel_scale_x100=1 wheel_sep_x100=1 "
            "flags=0x0001",
            sector_header,
        ]
        for index in range(70):
            big_lines.append(
                f"RT_SECTOR,{index},{index * 10},10,0,0,0,0,0,0,0,0,10,0,0,0x0000,0"
            )
        big_log = debug_log.parse_stream(big_lines)
        big_dash = base / "rtmap-big.svg"
        big_split = base / "rtmap-big-panels"
        big_result = build_dashboard(
            big_log,
            big_dash,
            split=True,
            split_dir=big_split,
            title=title,
            label="exotic",
        )
        big_text = big_dash.read_text(encoding="utf-8", errors="replace")
        check(
            "rtmap.table_cap",
            _attribute(big_dash, "data-rtmap-table-rows") == "64"
            and "… 6 más" in big_text,
            big_text[big_text.find("…") : big_text.find("…") + 20] if "…" in big_text else "",
        )
        check(
            "rtmap.table_cap_split",
            _attribute(big_split / "rtmap-sectors-table.svg", "data-points") == "70"
            and list(big_result.panels) == list(RTMAP_PANELS),
        )

    if failures:
        print(f"plot_debug_dashboard self-test: FAIL ({cases - len(failures)}/{cases})")
        for failure in failures:
            print(f"  - {failure}")
        return 1
    print(f"plot_debug_dashboard self-test: PASS ({cases}/{cases})")
    return 0


def main(argv: Optional[list[str]] = None) -> int:
    import argparse

    parser = argparse.ArgumentParser(description="Genera el dashboard de debug.")
    parser.add_argument("path", nargs="?", type=Path)
    parser.add_argument("--out", type=Path)
    parser.add_argument("--png", action="store_true")
    parser.add_argument("--png-split", action="store_true")
    parser.add_argument("--split", action="store_true")
    parser.add_argument("--split-dir", type=Path)
    parser.add_argument("--max-points", type=int, default=DEFAULT_MAX_POINTS)
    parser.add_argument("--label", default="")
    parser.add_argument("--title", default="")
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args(argv)

    if args.self_test:
        return _selftest()
    if args.path is None or (args.out is None and not args.split):
        parser.error("faltan el volcado y --out (o --split)")
    if args.png_split and not args.split:
        parser.error("--png-split requiere --split")
    try:
        log = debug_log.parse_file(args.path)
        result = build_dashboard(
            log,
            args.out,
            max_points=args.max_points,
            png=args.png,
            png_split=args.png_split,
            split=args.split,
            split_dir=args.split_dir,
            title=args.title,
            label=args.label,
            progress=lambda message: print(message, file=sys.stderr, flush=True),
        )
    except (DashboardUnavailable, ValueError, OSError) as error:
        print(f"# dashboard,status=error,reason={error}", file=sys.stderr)
        return 1
    print(
        f"# dashboard,status=ok,panels={','.join(result.panels)},"
        f"bytes={result.size},path={result.path or '-'},"
        f"png={result.png or '-'},split={result.split_dir or '-'}"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())

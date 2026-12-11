#!/usr/bin/env python3
"""Dashboard de debug del volcado completo (F1).

Genera un SVG (y PNG/split optativos) con un panel por familia de datos del
volcado de ``main``: pose, velocidades, sensor de línea, batería, PWM, slip/gyro,
rumbo y barómetro (presión, succión, ventilador, temperatura y ambiente). Usa
matplotlib Agg de forma **lazy**: si falta, lanza
``DashboardUnavailable`` y el entrypoint conserva ``.txt``/overlay con código 4.

Uso:
    python3 tools/plot_debug_dashboard.py <volcado> --out <dashboard.svg>
        [--png] [--split] [--split-dir DIR] [--max-points N]
    python3 tools/plot_debug_dashboard.py --self-test

API:
    build_dashboard(log, out, *, max_points, png, split, split_dir, title, label)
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
from typing import Iterable, Optional, Sequence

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

PANEL_ORDER = debug_log.PANEL_ORDER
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
}

KIND_LABELS = {
    "control": "Control",
    "control_debug": "Control debug",
    "odometry": "Odometría",
    "odometry_debug": "Odometría debug",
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
    if log.looks_filtered():
        lines.append("Aviso: entrada filtrada (solo odometría)")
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
    split: bool = False,
    split_dir: Optional[Path | str] = None,
    title: str = "",
    label: str = "",
    layout_state: Optional[dict] = None,
) -> DashboardResult:
    panels = tuple(log.panels())
    if not panels:
        raise ValueError("sin paneles representables")
    if out is None and not split:
        raise ValueError("sin salida: out=None exige split=True")

    plt = _pyplot()
    t0 = _t0(log)
    state = {"decimated": False, "points": 0, "events": False}
    blocks = _unique_kinds(log)
    selected = _selected_kinds(log)
    display_title = _display_title(title, label)

    path: Optional[Path] = None
    png_path: Optional[Path] = None
    size = 0
    warning: Optional[str] = None
    decimation: Optional[int] = None

    if out is not None:
        path = Path(out)
        pose = "pose" in panels
        temporal = [panel for panel in panels if panel != "pose"]
        rows = (1 if pose else 0) + len(temporal)
        heights = ([4.6] if pose else []) + [2.2] * len(temporal)
        height = sum(heights) + 1.6
        fig = plt.figure(figsize=(16, height))
        fig.patch.set_facecolor(DARK_BG)
        grid = fig.add_gridspec(rows, 1, height_ratios=heights)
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
        for panel in panels:
            split_state = {"decimated": False, "points": 0, "events": False}
            fig = _panel_figure(log, panel, t0, 0, split_state, title, label)
            if layout_state is not None:
                layout_state.setdefault("split", {})[panel] = _legend_layout(
                    fig.axes[0]
                )
            panel_path = split_path / f"{panel}.svg"
            _save_svg(fig, panel_path)
            if png:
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
        expected = [panel for panel in PANEL_ORDER if panel not in BAROMETER_PANELS]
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
        )
        svgs = sorted(path.name for path in split_dir.glob("*.svg"))
        pngs = sorted(path.name for path in split_dir.glob("*.png"))
        check("split.files", svgs == sorted(f"{panel}.svg" for panel in expected), str(svgs))
        check("split.pngs", pngs == sorted(f"{panel}.png" for panel in expected), str(pngs))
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
            data = (split_dir / f"{panel}.png").read_bytes()
            check(f"split.png.{panel}", data[:8] == b"\x89PNG\r\n\x1a\n")
            check(f"split.png_opaque.{panel}", _png_color_type(split_dir / f"{panel}.png") == 2)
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
        png_result = build_dashboard(
            log, png_dashboard, png=True, title=title, label="exotic"
        )
        check("png.path", png_result.png == png_dashboard.with_suffix(".png"))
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
    try:
        log = debug_log.parse_file(args.path)
        result = build_dashboard(
            log,
            args.out,
            max_points=args.max_points,
            png=args.png,
            split=args.split,
            split_dir=args.split_dir,
            title=args.title,
            label=args.label,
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

#!/usr/bin/env python3
"""Harness de banco de presión de succión (BMP280).

Tres modos, sin dependencias externas:

  --self-test : vector de la datasheet + parser + asserts P1/P2 (no abre puerto).
  --capture   : abre el puerto, imprime READY y guarda la captura/run.
  --analyze   : analiza una captura (P1) o dos pasadas (P2) y escribe evidencia.

Los umbrales salen del contrato (ROADMAP §5.8), no de lo observado. Un fallo
sale con código 1; un error de uso/IO con código 2.
"""

from __future__ import annotations

import argparse
import hashlib
import os
import re
import select
import statistics
import subprocess
import sys
import time
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Callable, Iterable, Optional, Sequence

TOOL_VERSION = "2.0"

# Umbrales del contrato (ROADMAP §5.8). No se escalan con el setpoint.
SPI_MAX_US = 25.0
UPDATE_MAX_US = 60.0
DIFF_MIN_SIGMA = 5.0
DIFF_MIN_COUNTS = 20.0
P2_OFF_DELTA_MAX_PA = 2.0
P2_OFF_SIGMA_MAX_PA = 1.0
P2_ON_DELTA_MIN_PA = 5.0
P2_PA_MATCH_MAX_PA = 0.5
# Baseline de arranque: 500 ms + 8 muestras a 20 Hz (ROADMAP §5.6).
P2_BOOT_BASELINE_MS = 900
P2_TEMP_MATCH_MAX_C = 0.02
P2_UNITS_REL_MAX = 0.01
P3_LEVELS = (0, 5, 10, 15, 20)
P3_STABLE_DELAY_MS = 2000
P3_MONO_TOL_PA = 1.0
P3_OFF_DELTA_MAX_PA = 2.0
P3_OFF_SIGMA_MAX_PA = 1.0
P3_UNITS_REL_MAX = 0.01
P3_UNITS_ABS_PA = 5.0
MIN_SAMPLES = 20  # 1 s a 20 Hz; cordura de ventana, no umbral de medida.
ON_STABLE_DELAY_MS = 2000  # rampa del ventilador que no entra en la media ON.
BMP280_READ_DIVIDER = 50
BMP280_READ_HZ = 20
PA_PER_MMH2O = 9.80665
GRAVITY_M_S2 = 9.80665
SUCTION_AREA_NOMINAL_CM2 = 38.25
SUCTION_AREA_EFFECTIVE_CM2 = 37.3296
# D15: la conversión a gramos usa A_eff.
SUCTION_AREA_CM2 = SUCTION_AREA_EFFECTIVE_CM2

DEFAULT_PORT = "/dev/ttyACM0"
DEFAULT_BAUD = 115200
DEFAULT_TIMEOUT = 60.0
DEFAULT_IDLE_TIMEOUT = 10.0
DEFAULT_OUTPUT = "evidence/pressure/F1/P1"

PROJECT_ROOT = Path(__file__).resolve().parent.parent.parent
FIXTURE = PROJECT_ROOT / "tools" / "fixtures" / "pressure_capture.txt"

INIT_RE = re.compile(r"^BMP INIT id=0x([0-9A-Fa-f]{2}) chip=(\S+)$")
CAL_RE = re.compile(r"^BMP CAL (.+)$")
CFG_RE = re.compile(r"^BMP CFG (.+)$")
DEMO_RE = re.compile(r"^BMP DEMO t=(\d+) fan=(\d+)$")
STEP_RE = re.compile(r"^BMP STEP fan=(\d+)$")
ZERO_RE = re.compile(
    r"^BMP ZERO(?: src=(\w+))? t=(\d+) p_pa=(-?\d+(?:\.\d+)?) base=(\d+)$"
)
F2_SAMPLE_RE = re.compile(
    r"^BMP t=(\d+) id=0x([0-9A-Fa-f]{2}) t_c=(-?\d+(?:\.\d+)?) "
    r"p_pa=(-?\d+(?:\.\d+)?) p_hpa=(-?\d+(?:\.\d+)?) dp_pa=(-?\d+(?:\.\d+)?) "
    r"mmh2o=(-?\d+(?:\.\d+)?) g=(-?\d+(?:\.\d+)?) base=(\d+) "
    r"adc_t=(-?\d+) adc_p=(-?\d+) fan=(\d+) spi_us=([0-9]+(?:\.[0-9]+)?) "
    r"upd_us=([0-9]+(?:\.[0-9]+)?)$"
)
F1_SAMPLE_RE = re.compile(
    r"^BMP t=(\d+) id=0x([0-9A-Fa-f]{2}) adc_t=(-?\d+) adc_p=(-?\d+) "
    r"fan=(\d+) spi_us=([0-9]+(?:\.[0-9]+)?) upd_us=([0-9]+(?:\.[0-9]+)?)$"
)
KV_RE = re.compile(r"([A-Za-z_][A-Za-z0-9_]*)=(\S+)")


# ── Parser ─────────────────────────────────────────────────────────────────


def _parse_kv(text: str) -> dict:
    return {key: value for key, value in KV_RE.findall(text)}


def _as_int(value, default: Optional[int] = None) -> Optional[int]:
    if isinstance(value, bool):
        return int(value)
    if isinstance(value, int):
        return value
    try:
        return int(value, 10)
    except (TypeError, ValueError):
        return default


def _as_float(value, default: Optional[float] = None) -> Optional[float]:
    if isinstance(value, (int, float)):
        return float(value)
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


@dataclass
class Capture:
    init: Optional[dict] = None
    cal: Optional[dict] = None
    cfg: Optional[dict] = None
    samples: list = field(default_factory=list)
    demo: list = field(default_factory=list)
    steps: list = field(default_factory=list)
    step_end: bool = False
    zero: list = field(default_factory=list)
    events: list = field(default_factory=list)
    bmp_off: bool = False
    malformed: list = field(default_factory=list)

    def off_samples(self) -> list:
        return [sample for sample in self.samples if sample["fan"] == 0]

    def on_samples(self, fan: int = 20) -> list:
        return [sample for sample in self.samples if sample["fan"] == fan]

    def step_ms(self, fan: int = 20) -> Optional[int]:
        for event in self.demo:
            if event["fan"] == fan:
                return event["t"]
        samples = self.on_samples(fan)
        return samples[0]["t"] if samples else None

    def on_stable_samples(self, fan: int = 20) -> list:
        """Muestras ON tras descartar la rampa inicial (ROADMAP §5.8)."""
        samples = self.on_samples(fan)
        step = self.step_ms(fan)
        if step is None:
            return samples
        return [sample for sample in samples if sample["t"] > step + ON_STABLE_DELAY_MS]


def parse_capture(text: str) -> Capture:
    capture = Capture()
    for raw_line in text.splitlines():
        line = raw_line.strip()
        if not line.startswith("BMP"):
            continue
        if line == "BMP OFF":
            capture.bmp_off = True
            continue

        match = INIT_RE.match(line)
        if match:
            capture.init = {"id": int(match.group(1), 16), "chip": match.group(2)}
            continue

        match = CAL_RE.match(line)
        if match:
            capture.cal = _parse_kv(match.group(1))
            continue

        match = CFG_RE.match(line)
        if match:
            values = _parse_kv(match.group(1))
            for key in ("osrs_t", "osrs_p", "iir", "read_hz", "divider"):
                if key in values:
                    values[key] = _as_int(values[key])
            for key in ("area_cm2", "area_nom_cm2", "area_eff_cm2"):
                if key in values:
                    values[key] = _as_float(values[key])
            capture.cfg = values
            continue

        match = DEMO_RE.match(line)
        if match:
            capture.demo.append({"t": int(match.group(1)), "fan": int(match.group(2))})
            continue

        if line == "BMP STEP END":
            capture.step_end = True
            continue

        match = STEP_RE.match(line)
        if match:
            capture.steps.append({"fan": int(match.group(1))})
            continue

        match = ZERO_RE.match(line)
        if match:
            capture.zero.append(
                {
                    "src": match.group(1) or "unknown",
                    "t": int(match.group(2)),
                    "p_pa": float(match.group(3)),
                    "base": int(match.group(4)),
                }
            )
            continue

        match = F2_SAMPLE_RE.match(line)
        if match:
            capture.samples.append(
                {
                    "t": int(match.group(1)),
                    "id": int(match.group(2), 16),
                    "t_c": float(match.group(3)),
                    "p_pa": float(match.group(4)),
                    "p_hpa": float(match.group(5)),
                    "dp_pa": float(match.group(6)),
                    "mmh2o": float(match.group(7)),
                    "g": float(match.group(8)),
                    "base": int(match.group(9)),
                    "adc_t": int(match.group(10)),
                    "adc_p": int(match.group(11)),
                    "fan": int(match.group(12)),
                    "spi_us": float(match.group(13)),
                    "upd_us": float(match.group(14)),
                }
            )
            continue

        match = F1_SAMPLE_RE.match(line)
        if match:
            capture.samples.append(
                {
                    "t": int(match.group(1)),
                    "id": int(match.group(2), 16),
                    "t_c": None,
                    "p_pa": None,
                    "p_hpa": None,
                    "dp_pa": None,
                    "mmh2o": None,
                    "g": None,
                    "base": None,
                    "adc_t": int(match.group(3)),
                    "adc_p": int(match.group(4)),
                    "fan": int(match.group(5)),
                    "spi_us": float(match.group(6)),
                    "upd_us": float(match.group(7)),
                }
            )
            continue

        if line in ("BMP WAIT", "BMP ZERO WAIT") or line.startswith("BMP WAIT ") or line.startswith("BMP ZERO WAIT ") or line.startswith("BMP WARN "):
            capture.events.append(line)
            continue

        if line == "BMP" or line.startswith("BMP "):
            capture.malformed.append(line)

    return capture


# ── Compensación Bosch (referencia Python) ─────────────────────────────────


def _c_div(numerator: int, denominator: int) -> int:
    """División entera con truncamiento hacia cero, como C."""
    if denominator == 0:
        raise ZeroDivisionError
    quotient = abs(numerator) // abs(denominator)
    return quotient if (numerator < 0) == (denominator < 0) else -quotient


def compensate(cal: dict, adc_t: int, adc_p: int) -> tuple:
    """Fórmulas integer Bosch §3.11.3: (0,01 °C, Q24.8)."""
    t1 = _as_int(cal["t1"])
    t2 = _as_int(cal["t2"])
    t3 = _as_int(cal["t3"])
    p1 = _as_int(cal["p1"])
    p2 = _as_int(cal["p2"])
    p3 = _as_int(cal["p3"])
    p4 = _as_int(cal["p4"])
    p5 = _as_int(cal["p5"])
    p6 = _as_int(cal["p6"])
    p7 = _as_int(cal["p7"])
    p8 = _as_int(cal["p8"])
    p9 = _as_int(cal["p9"])

    var1 = (((adc_t >> 3) - (t1 << 1)) * t2) >> 11
    var2 = ((((adc_t >> 4) - t1) * ((adc_t >> 4) - t1)) >> 12) * t3 >> 14
    t_fine = var1 + var2
    t_centi = (t_fine * 5 + 128) >> 8

    var1 = t_fine - 128000
    var2 = var1 * var1 * p6
    var2 = var2 + ((var1 * p5) << 17)
    var2 = var2 + (p4 << 35)
    var1 = ((var1 * var1 * p3) >> 8) + ((var1 * p2) << 12)
    var1 = (((1 << 47) + var1) * p1) >> 33
    if var1 == 0:
        return t_centi, 0
    p = 1048576 - adc_p
    p = _c_div(((p << 31) - var2) * 3125, var1)
    var1 = (p9 * (p >> 13) * (p >> 13)) >> 25
    var2 = (p8 * p) >> 19
    p = ((p + var1 + var2) >> 8) + (p7 << 4)
    return t_centi, p


def _pressure_pa(cal: dict, adc_t: int, adc_p: int) -> float:
    _, p_q24 = compensate(cal, adc_t, adc_p)
    return p_q24 / 256.0


# ── Análisis ───────────────────────────────────────────────────────────────


@dataclass
class Check:
    name: str
    ok: bool
    detail: str


@dataclass
class Analysis:
    test: str
    checks: list = field(default_factory=list)
    stats: dict = field(default_factory=dict)

    @property
    def ok(self) -> bool:
        return all(check.ok for check in self.checks)

    @property
    def result(self) -> str:
        return "PASS" if self.ok else "FAIL"

    def failures(self) -> list:
        return [f"{check.name}: {check.detail}" for check in self.checks if not check.ok]


def _mean(values: Sequence[float]) -> float:
    return statistics.fmean(values) if values else 0.0


def _sigma(values: Sequence[float]) -> float:
    return statistics.pstdev(values) if len(values) > 1 else 0.0


def _linear_slope_pa_s(samples: Sequence[dict]) -> float:
    """Pendiente de p_pa (Pa/s) por mínimos cuadrados; informativa P3."""
    points = [(sample["t"] / 1000.0, sample["p_pa"]) for sample in samples if sample.get("p_pa") is not None]
    if len(points) < 2:
        return float("nan")
    mean_t = _mean([point[0] for point in points])
    mean_p = _mean([point[1] for point in points])
    denominator = sum((point[0] - mean_t) ** 2 for point in points)
    if denominator == 0:
        return float("nan")
    numerator = sum((point[0] - mean_t) * (point[1] - mean_p) for point in points)
    return numerator / denominator


def _max(values: Iterable[float]) -> float:
    values = list(values)
    return max(values) if values else float("nan")


def _has_calibration(cal: Optional[dict]) -> bool:
    if not cal:
        return False
    keys = ["t1", "t2", "t3"] + [f"p{index}" for index in range(1, 10)]
    return all(key in cal and _as_int(cal[key]) is not None for key in keys)


def _cfg_ok(cfg: Optional[dict]) -> bool:
    if not cfg:
        return False
    return (
        cfg.get("mode") == "normal"
        and cfg.get("osrs_t") == 2
        and cfg.get("osrs_p") == 16
        and cfg.get("iir") == 4
        and cfg.get("read_hz") == BMP280_READ_HZ
        and cfg.get("divider") == BMP280_READ_DIVIDER
    )


def _cfg_detail(cfg: Optional[dict]) -> str:
    if not cfg:
        return "sin BMP CFG"
    return (
        f"mode={cfg.get('mode')} osrs_t={cfg.get('osrs_t')} osrs_p={cfg.get('osrs_p')} "
        f"iir={cfg.get('iir')} read_hz={cfg.get('read_hz')} divider={cfg.get('divider')}"
    )


def _add_common_checks(capture: Capture, analysis: Analysis, prefix: str = "") -> None:
    """Init/CFG/ventanas/timing/BMP OFF comunes a P1 y P2."""
    p = f"{prefix}." if prefix else ""
    checks = analysis.checks
    checks.append(
        Check(
            f"{p}init",
            bool(capture.init) and capture.init["id"] in (0x58, 0x60),
            f"id=0x{capture.init['id']:02X}" if capture.init else "sin BMP INIT",
        )
    )
    checks.append(
        Check(f"{p}cal", _has_calibration(capture.cal), "12 coeficientes" if _has_calibration(capture.cal) else "sin BMP CAL completo")
    )
    cfg = capture.cfg or {}
    checks.append(Check(f"{p}cfg", _cfg_ok(cfg), _cfg_detail(cfg)))
    checks.append(Check(f"{p}bmp_off", capture.bmp_off, "BMP OFF presente" if capture.bmp_off else "sin BMP OFF"))
    fan_values = {sample["fan"] for sample in capture.samples}
    checks.append(
        Check(f"{p}fan_levels", 0 in fan_values and 20 in fan_values, f"niveles={sorted(fan_values)}")
    )
    max_spi = _max(sample["spi_us"] for sample in capture.samples)
    max_upd = _max(sample["upd_us"] for sample in capture.samples)
    analysis.stats[f"{prefix}_max_spi_us" if prefix else "max_spi_us"] = max_spi
    analysis.stats[f"{prefix}_max_upd_us" if prefix else "max_upd_us"] = max_upd
    checks.append(
        Check(
            f"{p}spi_budget",
            bool(capture.samples) and max_spi <= SPI_MAX_US + 1e-9,
            f"máx={max_spi:.1f} µs (límite {SPI_MAX_US:.0f})" if capture.samples else "sin muestras",
        )
    )
    checks.append(
        Check(
            f"{p}update_budget",
            bool(capture.samples) and max_upd <= UPDATE_MAX_US + 1e-9,
            f"máx={max_upd:.1f} µs (límite {UPDATE_MAX_US:.0f})" if capture.samples else "sin muestras",
        )
    )


def analyze(capture: Capture, test: str) -> Analysis:
    if test == "P1":
        return analyze_p1(capture)
    raise ValueError(f"analyze() solo analiza una captura para P1; P2 usa analyze_p2()")


def analyze_p1(capture: Capture) -> Analysis:
    analysis = Analysis(test="P1")
    _add_common_checks(capture, analysis)

    off = capture.off_samples()
    on = capture.on_stable_samples()
    step = capture.step_ms()
    analysis.checks.append(
        Check(
            "windows",
            len(off) >= MIN_SAMPLES and len(on) >= MIN_SAMPLES,
            f"off={len(off)} on_estable={len(on)} de {len(capture.on_samples())} "
            f"(mínimo {MIN_SAMPLES}; rampa {ON_STABLE_DELAY_MS} ms descartada)",
        )
    )

    stats = analysis.stats
    stats["samples"] = len(capture.samples)
    stats["off_samples"] = len(off)
    stats["on_samples"] = len(on)
    stats["on_raw_samples"] = len(capture.on_samples())
    stats["step_t_ms"] = step if step is not None else -1
    stats["stable_start_t_ms"] = on[0]["t"] if on else -1
    stats["malformed"] = len(capture.malformed)

    adc_off = [sample["adc_p"] for sample in off]
    adc_on = [sample["adc_p"] for sample in on]
    mean_off = _mean(adc_off)
    mean_on = _mean(adc_on)
    sigma_off = _sigma(adc_off)
    sigma_on = _sigma(adc_on)
    diff = mean_on - mean_off
    abs_diff = abs(diff)
    stats.update(
        {
            "mean_adc_p_off": mean_off,
            "sigma_adc_p_off": sigma_off,
            "mean_adc_p_on": mean_on,
            "sigma_adc_p_on": sigma_on,
            "delta_adc_p": diff,
            "abs_delta_adc_p": abs_diff,
        }
    )
    analysis.checks.append(
        Check(
            "delta_counts",
            bool(off) and bool(on) and abs_diff >= DIFF_MIN_COUNTS,
            f"|Δ|={abs_diff:.1f} counts (mínimo {DIFF_MIN_COUNTS:.0f})",
        )
    )
    analysis.checks.append(
        Check(
            "delta_sigma",
            bool(off) and bool(on) and abs_diff >= DIFF_MIN_SIGMA * sigma_off,
            f"|Δ|={abs_diff:.1f} >= {DIFF_MIN_SIGMA:.0f}σ_off={DIFF_MIN_SIGMA * sigma_off:.1f}",
        )
    )
    if capture.malformed:
        stats["malformed_first"] = capture.malformed[0]
    return analysis


def analyze_p2_pass(capture: Capture, pass_name: str) -> Analysis:
    """Analiza una pasada de P2: cero de demo (A) y cero manual + demo (B)."""
    analysis = Analysis(test=f"P2-{pass_name}")
    prefix = pass_name
    _add_common_checks(capture, analysis, prefix)

    off = capture.off_samples()
    on = capture.on_stable_samples()
    step = capture.step_ms()
    analysis.checks.append(
        Check(
            f"{prefix}.windows",
            len(off) >= MIN_SAMPLES and len(on) >= MIN_SAMPLES,
            f"off={len(off)} on_estable={len(on)} de {len(capture.on_samples())} "
            f"(mínimo {MIN_SAMPLES}; rampa {ON_STABLE_DELAY_MS} ms descartada)",
        )
    )

    samples = capture.samples
    stats = analysis.stats
    stats["samples"] = len(samples)
    stats["off_samples"] = len(off)
    stats["on_samples"] = len(on)
    stats["on_raw_samples"] = len(capture.on_samples())
    stats["step_t_ms"] = step if step is not None else -1
    stats["stable_start_t_ms"] = on[0]["t"] if on else -1
    stats["malformed"] = len(capture.malformed)
    stats["zero_events"] = len(capture.zero)
    stats["max_spi_us"] = stats.get(f"{prefix}_max_spi_us", float("nan"))
    stats["max_upd_us"] = stats.get(f"{prefix}_max_upd_us", float("nan"))

    # Cero de demo y, en B, cero manual previo.
    demo_zero = next((event for event in capture.zero if event["src"] == "demo"), None)
    manual_zero = next((event for event in capture.zero if event["src"] == "manual"), None)
    p_demo0 = demo_zero["p_pa"] if demo_zero else None

    base_values = [sample["base"] for sample in samples if sample["base"] is not None]
    base_all = bool(samples) and all(value == 1 for value in base_values)
    zero_base_ok = bool(capture.zero) and all(event["base"] == 1 for event in capture.zero)
    zero_base_values = [event["base"] for event in capture.zero]
    if pass_name == "A":
        base_ok = bool(demo_zero) and manual_zero is None and base_all and zero_base_ok
        base_detail = (
            f"demo={'sí' if demo_zero else 'no'} manual={'sí' if manual_zero else 'no'} "
            f"base={sorted(set(base_values))} zero_base={zero_base_values} "
            "(A exige cero de demo, ningún manual y base=1 en el cero)"
        )
    else:
        base_ok = (
            bool(demo_zero)
            and bool(manual_zero)
            and base_all
            and zero_base_ok
            and manual_zero["t"] <= demo_zero["t"]
        )
        base_detail = (
            f"manual t={manual_zero['t'] if manual_zero else -1} "
            f"p={manual_zero['p_pa'] if manual_zero else float('nan'):.2f} "
            f"demo t={demo_zero['t'] if demo_zero else -1} "
            f"p={demo_zero['p_pa'] if demo_zero else float('nan'):.2f} "
            f"base={sorted(set(base_values))} zero_base={zero_base_values}"
        )
    analysis.checks.append(Check(f"{prefix}.base", base_ok, base_detail))

    # Referencia Python de la compensación.
    cal = capture.cal
    if _has_calibration(cal) and samples:
        p_errors = []
        t_errors = []
        for sample in samples:
            t_centi, _ = compensate(cal, sample["adc_t"], sample["adc_p"])
            p_ref = _pressure_pa(cal, sample["adc_t"], sample["adc_p"])
            if sample["p_pa"] is not None:
                p_errors.append(abs(sample["p_pa"] - p_ref))
            if sample["t_c"] is not None:
                t_errors.append(abs(sample["t_c"] - t_centi / 100.0))
        max_p_error = max(p_errors) if p_errors else float("nan")
        max_t_error = max(t_errors) if t_errors else float("nan")
        stats["max_p_pa_error"] = max_p_error
        stats["max_t_c_error"] = max_t_error
        analysis.checks.append(
            Check(
                f"{prefix}.p_ref",
                bool(p_errors) and max_p_error <= P2_PA_MATCH_MAX_PA + 1e-9,
                f"máx |p_fw − p_py|={max_p_error:.3f} Pa (límite {P2_PA_MATCH_MAX_PA:.1f})",
            )
        )
        analysis.checks.append(
            Check(
                f"{prefix}.t_ref",
                bool(t_errors) and max_t_error <= P2_TEMP_MATCH_MAX_C + 1e-9,
                f"máx |t_fw − t_py|={max_t_error:.3f} °C (límite {P2_TEMP_MATCH_MAX_C:.2f})",
            )
        )
    else:
        analysis.checks.append(Check(f"{prefix}.p_ref", False, "sin calibración/muestras"))

    if p_demo0 is None:
        # Sin marcador de cero de demo; la comprobación base ya falla. Se usa
        # la última muestra OFF solo para reportar.
        p_demo0 = off[-1]["p_pa"] if off and off[-1]["p_pa"] is not None else float("nan")

    dp_off = [p_demo0 - sample["p_pa"] for sample in off if sample["p_pa"] is not None]
    dp_on = [p_demo0 - sample["p_pa"] for sample in on if sample["p_pa"] is not None]
    mean_off = _mean(dp_off)
    sigma_off = _sigma(dp_off)
    mean_on = _mean(dp_on)
    stats.update(
        {
            "p_demo0": p_demo0,
            "mean_dp_off": mean_off,
            "sigma_dp_off": sigma_off,
            "mean_dp_on": mean_on,
            "mean_p_on": _mean([sample["p_pa"] for sample in on if sample["p_pa"] is not None]),
            "mean_p_off": _mean([sample["p_pa"] for sample in off if sample["p_pa"] is not None]),
            "mean_t_on": _mean([sample["t_c"] for sample in on if sample["t_c"] is not None]),
        }
    )

    # Deriva informativa baseline/manual -> cero de demo (no es assert).
    if off and off[-1]["dp_pa"] is not None and demo_zero:
        p_prev = off[-1]["p_pa"] + off[-1]["dp_pa"]
        if pass_name == "A":
            # Baseline de boot: 500 ms + 8 muestras a 20 Hz. El capture no
            # imprime la hora del baseline; se usa el modelo del contrato.
            t_ref = P2_BOOT_BASELINE_MS
            drift_ref = "boot_baseline_900ms"
        else:
            t_ref = manual_zero["t"] if manual_zero else off[0]["t"]
            drift_ref = "manual_zero"
        drift_pa = p_demo0 - p_prev
        drift_s = (demo_zero["t"] - t_ref) / 1000.0
        drift_pa_s = drift_pa / drift_s if drift_s > 0 else float("nan")
        stats.update(
            {
                "p_prev": p_prev,
                "drift_pa": drift_pa,
                "drift_s": drift_s,
                "drift_pa_s": drift_pa_s,
                "drift_ref": drift_ref,
                "drift_ref_ms": t_ref,
            }
        )
    analysis.checks.append(
        Check(
            f"{prefix}.off_delta",
            bool(dp_off) and abs(mean_off) <= P2_OFF_DELTA_MAX_PA + 1e-9,
            f"|ΔP_off|={abs(mean_off):.2f} Pa (límite {P2_OFF_DELTA_MAX_PA:.0f})",
        )
    )
    analysis.checks.append(
        Check(
            f"{prefix}.off_sigma",
            bool(dp_off) and sigma_off <= P2_OFF_SIGMA_MAX_PA + 1e-9,
            f"σ_off={sigma_off:.2f} Pa (límite {P2_OFF_SIGMA_MAX_PA:.0f})",
        )
    )
    above_noise = mean_on > DIFF_MIN_SIGMA * sigma_off
    analysis.checks.append(
        Check(
            f"{prefix}.on_delta",
            bool(dp_on) and mean_on >= P2_ON_DELTA_MIN_PA + 1e-9,
            f"ΔP_on={mean_on:.2f} Pa (mínimo {P2_ON_DELTA_MIN_PA:.0f})",
        )
    )
    analysis.checks.append(
        Check(
            f"{prefix}.on_sigma",
            bool(dp_on) and above_noise,
            f"ΔP_on={mean_on:.2f} > 5σ_off={DIFF_MIN_SIGMA * sigma_off:.2f}",
        )
    )

    # Coherencia de unidades sobre la media ON (evita el ruido de redondeo).
    # D15: el g esperado se calcula desde ΔP y A_eff; el g emitido se toma de
    # la captura (D15 directo o pre-D15 escalado A_eff/A_nom).
    cfg = capture.cfg or {}
    d15_capture = cfg.get("area_eff_cm2") is not None
    area = SUCTION_AREA_EFFECTIVE_CM2
    if on:
        mean_p = _mean([sample["p_pa"] for sample in on])
        mean_hpa = _mean([sample["p_hpa"] for sample in on])
        mean_mm = _mean([sample["mmh2o"] for sample in on])
        mean_g_fw = _mean([sample["g"] for sample in on])
        mean_g_pre_d15 = mean_g_fw
        g_emitida = (
            mean_g_fw
            if d15_capture
            else mean_g_fw * (SUCTION_AREA_EFFECTIVE_CM2 / SUCTION_AREA_NOMINAL_CM2)
        )
        expect_hpa = mean_p / 100.0
        expect_mm = mean_on / PA_PER_MMH2O
        expect_g = mean_on * (area * 1e-4) / GRAVITY_M_S2 * 1000.0
        mean_g = expect_g
        rel_hpa = abs(mean_hpa - expect_hpa) / abs(expect_hpa) if expect_hpa else float("inf")
        rel_mm = abs(mean_mm - expect_mm) / abs(expect_mm) if expect_mm else float("inf")
        rel_g = abs(g_emitida - expect_g) / abs(expect_g) if expect_g else float("inf")
        stats.update(
            {
                "mean_p_hpa": mean_hpa,
                "mean_mmh2o": mean_mm,
                "mean_g": mean_g,
                "mean_g_pre_d15": mean_g_pre_d15,
                "mean_g_emitida": g_emitida,
                "expect_mmh2o": expect_mm,
                "expect_g": expect_g,
                "rel_hpa": rel_hpa,
                "rel_mmh2o": rel_mm,
                "rel_g": rel_g,
            }
        )
        units_ok = max(rel_hpa, rel_mm, rel_g) <= P2_UNITS_REL_MAX + 1e-9
        analysis.checks.append(
            Check(
                f"{prefix}.units",
                units_ok,
                f"rel hPa={rel_hpa * 100:.3f}% mmH2O={rel_mm * 100:.3f}% g={rel_g * 100:.3f}% "
                f"(límite {P2_UNITS_REL_MAX * 100:.0f}%)",
            )
        )
    else:
        analysis.checks.append(Check(f"{prefix}.units", False, "sin muestras ON"))

    if capture.malformed:
        stats["malformed_first"] = capture.malformed[0]
    return analysis


def analyze_p2(auto: Capture, zero: Capture) -> Analysis:
    combined = Analysis(test="P2")
    a = analyze_p2_pass(auto, "A")
    b = analyze_p2_pass(zero, "B")
    combined.checks = a.checks + b.checks
    combined.stats = {"A": a.stats, "B": b.stats}
    return combined


def analyze_p3(capture: Capture) -> Analysis:
    """Analiza el barrido F3 0/5/10/15/20 % con cero de barrido."""
    analysis = Analysis(test="P3")
    _add_common_checks(capture, analysis)

    fans = [step["fan"] for step in capture.steps]
    steps_ok = fans == list(P3_LEVELS)
    analysis.checks.append(
        Check("steps", steps_ok, f"niveles={fans} (esperado {list(P3_LEVELS)})")
    )
    analysis.checks.append(
        Check("step_end", capture.step_end, "BMP STEP END presente" if capture.step_end else "sin BMP STEP END")
    )

    sweep_zero = next((event for event in capture.zero if event["src"] == "sweep"), None)
    zero_ok = bool(sweep_zero) and sweep_zero["base"] == 1
    p_demo0 = sweep_zero["p_pa"] if sweep_zero else None
    analysis.checks.append(
        Check(
            "zero",
            zero_ok,
            f"src=sweep t={sweep_zero['t']} p={sweep_zero['p_pa']:.2f} base={sweep_zero['base']}"
            if sweep_zero
            else "sin BMP ZERO src=sweep",
        )
    )

    stats = analysis.stats
    stats["samples"] = len(capture.samples)
    stats["p_demo0"] = p_demo0 if p_demo0 is not None else float("nan")
    stats["steps"] = fans
    stats["malformed"] = len(capture.malformed)

    levels = []
    if p_demo0 is not None:
        for fan in P3_LEVELS:
            samples = [sample for sample in capture.samples if sample["fan"] == fan]
            if not samples:
                levels.append({"fan": fan, "mean_dp": float("nan"), "sigma": float("nan"), "n": 0})
                continue
            t_start = min(sample["t"] for sample in samples)
            stable = [sample for sample in samples if sample["t"] >= t_start + P3_STABLE_DELAY_MS]
            dp = [p_demo0 - sample["p_pa"] for sample in stable]
            mm = [sample["mmh2o"] for sample in stable if sample["mmh2o"] is not None]
            grams = [sample["g"] for sample in stable if sample["g"] is not None]
            mean_dp = _mean(dp)
            sigma_8s = _sigma(dp)
            level = {
                "fan": fan,
                "t_start": t_start,
                "stable_start": stable[0]["t"] if stable else -1,
                "n": len(dp),
                "mean_dp": mean_dp,
                "mean_dp_fw": _mean(
                    [sample["dp_pa"] for sample in stable if sample["dp_pa"] is not None]
                ),
                "sigma": sigma_8s,
                "sigma_8s": sigma_8s,
                "mmh2o": mean_dp / PA_PER_MMH2O,
                "g": mean_dp * (SUCTION_AREA_CM2 * 1e-4) / GRAVITY_M_S2 * 1000.0,
                "mean_mmh2o_fw": _mean(mm),
                "mean_g_fw": _mean(grams),
            }
            if fan == 0 and sweep_zero is not None:
                # σ(0 %) sobre los 2 s previos a P_demo0 (contrato §5.9).
                sigma2_samples = [
                    sample for sample in stable if sample["t"] >= sweep_zero["t"] - 2000
                ]
                sigma2 = _sigma([p_demo0 - sample["p_pa"] for sample in sigma2_samples])
                level["sigma"] = sigma2
                level["sigma_2s"] = sigma2
                level["n_sigma2"] = len(sigma2_samples)
                level["drift0_pa_s"] = _linear_slope_pa_s(stable)
            levels.append(level)
    stats["levels"] = levels
    if levels and "drift0_pa_s" in levels[0]:
        stats["drift0_pa_s"] = levels[0]["drift0_pa_s"]

    windows_ok = len(levels) == len(P3_LEVELS) and all(level["n"] >= MIN_SAMPLES for level in levels)
    analysis.checks.append(
        Check(
            "windows",
            windows_ok,
            " ".join(f"{level['fan']}%:{level['n']}" for level in levels)
            + f" (mínimo {MIN_SAMPLES}; rampa {P3_STABLE_DELAY_MS} ms descartada)",
        )
    )

    if len(levels) == len(P3_LEVELS):
        off0 = levels[0]
        analysis.checks.append(
            Check(
                "off0",
                abs(off0["mean_dp"]) <= P3_OFF_DELTA_MAX_PA + 1e-9,
                f"|mean ΔP(0, 8 s)|={abs(off0['mean_dp']):.2f} Pa (límite {P3_OFF_DELTA_MAX_PA:.0f})",
            )
        )
        analysis.checks.append(
            Check(
                "off0_sigma",
                off0["sigma"] <= P3_OFF_SIGMA_MAX_PA + 1e-9,
                f"σ(0, 2 s)={off0['sigma']:.2f} Pa (límite {P3_OFF_SIGMA_MAX_PA:.0f}; "
                f"8 s={off0.get('sigma_8s', float('nan')):.2f})",
            )
        )
        mono_ok = True
        mono_detail = []
        for index in range(len(levels) - 1):
            tol = max(P3_MONO_TOL_PA, 2.0 * levels[index]["sigma"])
            ok = levels[index + 1]["mean_dp"] >= levels[index]["mean_dp"] - tol
            mono_ok = mono_ok and ok
            mono_detail.append(
                f"{levels[index]['fan']}->{levels[index + 1]['fan']}:"
                f"{levels[index + 1]['mean_dp']:.1f}>= {levels[index]['mean_dp']:.1f}-{tol:.1f} {'ok' if ok else 'FAIL'}"
            )
        analysis.checks.append(Check("monotonic", mono_ok, "; ".join(mono_detail)))
        analysis.checks.append(
            Check(
                "20_ge_5",
                levels[4]["mean_dp"] >= levels[1]["mean_dp"],
                f"ΔP(20)={levels[4]['mean_dp']:.1f} Pa >= ΔP(5)={levels[1]['mean_dp']:.1f} Pa",
            )
        )

        rel_units = []
        abs_units = []
        units_ok = True
        g_per_pa = (SUCTION_AREA_CM2 * 1e-4) / GRAVITY_M_S2 * 1000.0
        cfg = capture.cfg or {}
        d15_capture = cfg.get("area_eff_cm2") is not None
        for level in levels:
            if level["n"] == 0:
                continue
            mean_g_fw = level["mean_g_fw"]
            g_emitida = (
                mean_g_fw
                if d15_capture
                else mean_g_fw * (SUCTION_AREA_EFFECTIVE_CM2 / SUCTION_AREA_NOMINAL_CM2)
            )
            level["mean_g_pre_d15"] = mean_g_fw
            level["mean_g_emitida"] = g_emitida
            if level["fan"] == 0:
                # 0 %: el firmware usa el baseline de boot; mmH2O y g se
                # comparan contra su dp con tolerancia absoluta. El g de una
                # captura pre-D15 se escala A_eff/A_nom para proyectar D15.
                dp_fw = level["mean_dp_fw"]
                expect_mm = dp_fw / PA_PER_MMH2O
                expect_g = dp_fw * g_per_pa
                abs_mm_pa = abs(level["mean_mmh2o_fw"] - expect_mm) * PA_PER_MMH2O
                abs_g_pa = abs(g_emitida - expect_g) / g_per_pa if g_per_pa else float("inf")
                level["mean_g"] = level["mean_dp"] * g_per_pa
                level["expect_mmh2o"] = expect_mm
                level["expect_g"] = expect_g
                level["units_abs_pa"] = max(abs_mm_pa, abs_g_pa)
                level["baseline_delta_pa"] = dp_fw - level["mean_dp"]
                abs_units.append(level["units_abs_pa"])
                units_ok = units_ok and level["units_abs_pa"] <= P3_UNITS_ABS_PA + 1e-9
            else:
                expect_mm = level["mean_dp"] / PA_PER_MMH2O
                expect_g = level["mean_dp"] * g_per_pa
                rel_mm = abs(level["mean_mmh2o_fw"] - expect_mm) / abs(expect_mm) if expect_mm else float("inf")
                rel_g = abs(g_emitida - expect_g) / abs(expect_g) if expect_g else float("inf")
                level["mean_g"] = expect_g
                level["expect_mmh2o"] = expect_mm
                level["expect_g"] = expect_g
                level["rel_mmh2o"] = rel_mm
                level["rel_g"] = rel_g
                rel_units.append(max(rel_mm, rel_g))
                units_ok = units_ok and max(rel_mm, rel_g) <= P3_UNITS_REL_MAX + 1e-9
        max_rel = max(rel_units) if rel_units else float("nan")
        max_abs = max(abs_units) if abs_units else float("nan")
        stats["max_units_rel"] = max_rel
        stats["max_units_abs_pa"] = max_abs
        analysis.checks.append(
            Check(
                "units",
                bool(rel_units) and bool(abs_units) and units_ok,
                f"0% abs máx={max_abs:.2f} Pa (límite {P3_UNITS_ABS_PA:.0f}); "
                f"5-20% rel máx={max_rel * 100:.3f}% (límite {P3_UNITS_REL_MAX * 100:.0f}%)",
            )
        )

    stats["max_spi_us"] = stats.get("max_spi_us", float("nan"))
    stats["max_upd_us"] = stats.get("max_upd_us", float("nan"))
    if capture.malformed:
        stats["malformed_first"] = capture.malformed[0]
    return analysis


# ── Serial ─────────────────────────────────────────────────────────────────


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
    attrs[3] &= ~(termios.ECHO | termios.ECHONL | termios.ICANON | termios.ISIG | termios.IEXTEN)
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    attrs[4] = attrs[5] = speed
    termios.tcsetattr(fd, termios.TCSANOW, attrs)


def capture_serial(
    port: str,
    baud: int,
    timeout: float,
    idle_timeout: float,
    output: Path,
    capture_name: str = "capture.txt",
) -> int:
    output.mkdir(parents=True, exist_ok=True)
    capture_path = output / capture_name
    stem = Path(capture_name).stem
    run_suffix = {"capture": "", "capture_auto": "auto", "capture_zero": "zero"}.get(stem, stem)
    run_path = output / (f"run_{run_suffix}.txt" if run_suffix else "run.txt")
    started = datetime.now(timezone.utc)
    clock_start = time.monotonic()

    try:
        fd = os.open(port, os.O_RDONLY | os.O_NOCTTY)
    except OSError as error:
        print(f"error: no se puede abrir {port}: {error}", file=sys.stderr)
        return 2

    lines: list = []
    buffer = ""
    total_bytes = 0
    stop_reason = "timeout"
    seen_demo = False
    seen_sweep = False
    try:
        _configure_serial(fd, baud)
        print(
            f"READY: power cycle del robot ahora; capturando en {port} @ {baud} 8N1 "
            f"(timeout {timeout:.0f}s, idle {idle_timeout:.0f}s, fichero {capture_name}).",
            flush=True,
        )
        first_bmp = None
        last_data = clock_start
        while True:
            now = time.monotonic()
            if now - clock_start >= timeout:
                stop_reason = "timeout"
                break
            if first_bmp is not None and now - last_data >= idle_timeout:
                stop_reason = "idle"
                break

            wait = min(timeout - (now - clock_start), 0.25)
            if first_bmp is not None:
                wait = min(wait, max(idle_timeout - (now - last_data), 0.0))
            if not select.select([fd], [], [], wait)[0]:
                continue

            chunk = os.read(fd, 4096)
            if not chunk:
                stop_reason = "disconnect"
                break
            total_bytes += len(chunk)
            last_data = time.monotonic()
            buffer += chunk.decode("utf-8", "replace")

            while "\n" in buffer:
                line, buffer = buffer.split("\n", 1)
                line = line.rstrip("\r")
                if not line.strip():
                    continue
                lines.append(line)
                if "BMP " in line and first_bmp is None:
                    first_bmp = time.monotonic()
                if line.strip().startswith("BMP DEMO"):
                    seen_demo = True
                if line.strip().startswith("BMP STEP"):
                    seen_sweep = True
                # En la pasada B el BMP OFF del modo cero no debe cerrar la
                # captura: se espera al BMP OFF de la demo/barrido.
                if line.strip() == "BMP OFF" and (seen_demo or seen_sweep):
                    stop_reason = "bmp_off"
                    break
            if stop_reason == "bmp_off":
                break
    finally:
        os.close(fd)

    if buffer.strip():
        lines.append(buffer.strip())

    capture_path.write_text("\n".join(lines) + ("\n" if lines else ""), encoding="utf-8")
    duration = time.monotonic() - clock_start
    run_path.write_text(
        "\n".join(
            [
                f"tool={Path(__file__).name} version={TOOL_VERSION}",
                f"command={' '.join(sys.argv)}",
                f"started_utc={started.isoformat(timespec='seconds')}",
                f"port={port}",
                f"baud={baud}",
                f"timeout_s={timeout:.0f}",
                f"idle_timeout_s={idle_timeout:.0f}",
                f"stop_reason={stop_reason}",
                f"duration_s={duration:.1f}",
                f"bytes={total_bytes}",
                f"lines={len(lines)}",
                f"capture={capture_path}",
            ]
        )
        + "\n",
        encoding="utf-8",
    )
    print(f"capture: {stop_reason} lines={len(lines)} bytes={total_bytes} -> {capture_path}")
    return 0


# ── Evidencia ──────────────────────────────────────────────────────────────


def _run_git(args: Sequence[str]) -> str:
    try:
        result = subprocess.run(
            ["git", *args],
            cwd=PROJECT_ROOT,
            check=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
        )
        return result.stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return "desconocido"


def _md5(path: Path) -> str:
    digest = hashlib.md5()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(65536), b""):
            digest.update(block)
    return digest.hexdigest()


def _format_number(value: float) -> str:
    if value != value:  # NaN
        return "nan"
    return f"{value:.2f}"


def _check_ok(analysis: Analysis, name: str) -> bool:
    for check in analysis.checks:
        if check.name == name:
            return check.ok
    return False


P1_SUMMARY_KEYS = (
    "samples",
    "off_samples",
    "on_samples",
    "on_raw_samples",
    "step_t_ms",
    "stable_start_t_ms",
    "mean_adc_p_off",
    "sigma_adc_p_off",
    "mean_adc_p_on",
    "sigma_adc_p_on",
    "delta_adc_p",
    "abs_delta_adc_p",
    "max_spi_us",
    "max_upd_us",
    "malformed",
)


def write_evidence_p1(analysis: Analysis, capture_path: Path, output: Path, command: str) -> None:
    output.mkdir(parents=True, exist_ok=True)
    summary_path = output / "summary.txt"
    manifest_path = output / "MANIFEST.md"

    commit = _run_git(["rev-parse", "--short", "HEAD"])
    dirty = bool(_run_git(["status", "--porcelain"]))
    tree = "sucio" if dirty else "limpio"
    capture_md5 = _md5(capture_path)
    stats = analysis.stats
    summary_lines = [f"test={analysis.test}", f"result={analysis.result}"]
    for key in P1_SUMMARY_KEYS:
        if key in stats:
            value = stats[key]
            summary_lines.append(
                f"{key}={value if isinstance(value, int) else _format_number(float(value))}"
            )
    summary_lines.append(f"spi_limit_us={SPI_MAX_US:.0f}")
    summary_lines.append(f"update_limit_us={UPDATE_MAX_US:.0f}")
    summary_lines.append(f"delta_min_counts={DIFF_MIN_COUNTS:.0f}")
    summary_lines.append(f"delta_min_sigma={DIFF_MIN_SIGMA:.0f}")
    summary_lines.append(f"bmp_off={1 if _check_ok(analysis, 'bmp_off') else 0}")
    for check in analysis.checks:
        summary_lines.append(f"check.{check.name}={'PASS' if check.ok else 'FAIL'} ({check.detail})")
    if analysis.failures():
        summary_lines.append("failures=" + " | ".join(analysis.failures()))
    summary_path.write_text("\n".join(summary_lines) + "\n", encoding="utf-8")

    rows = [
        "# MANIFEST — pressure — P1 (BMP280 raw y timing)",
        "",
        f"> Generado por `{Path(__file__).name}` v{TOOL_VERSION}. Captura: "
        f"`{capture_path.name}` · árbol `{tree}`.",
        "",
        "| Test | Comando | Commit | MD5 | Resultado | Ficheros |",
        "|---|---|---|---|---|---|",
        f"| P1 | `{command}` | `{commit}` ({tree}) | `{capture_md5}` | "
        f"**{analysis.result}** — "
        f"|Δ|={_format_number(stats.get('abs_delta_adc_p', float('nan')))} counts "
        f"(signed {_format_number(stats.get('delta_adc_p', float('nan')))}), "
        f"{_format_number(stats.get('sigma_adc_p_off', float('nan')))}σ OFF, "
        f"ON estable {stats.get('on_samples', 0)}/{stats.get('on_raw_samples', 0)}, "
        f"SPI≤{_format_number(stats.get('max_spi_us', float('nan')))} µs, "
        f"update≤{_format_number(stats.get('max_upd_us', float('nan')))} µs | "
        f"`capture.txt`, `summary.txt`, `run.txt` |",
        "",
        "## Checks",
        "",
        "| Check | Resultado | Detalle |",
        "|---|---|---|",
    ]
    for check in analysis.checks:
        rows.append(f"| `{check.name}` | {'PASS' if check.ok else 'FAIL'} | {check.detail} |")
    rows.extend(
        [
            "",
            "## Umbrales (ROADMAP §5.8)",
            "",
            f"- `|Δadc_p|` = |media ON estable − media OFF| ≥ {DIFF_MIN_SIGMA:.0f}σ OFF y ≥ {DIFF_MIN_COUNTS:.0f} counts; sin dirección.",
            f"- Ventana ON: se descartan los primeros {ON_STABLE_DELAY_MS} ms tras el escalón (`BMP DEMO ... fan=20`).",
            f"- SPI ≤ {SPI_MAX_US:.0f} µs y update ≤ {UPDATE_MAX_US:.0f} µs.",
            "- `BMP OFF` presente y ventilador a 0 al salir.",
            "",
            "## Notas",
            "",
            "- Convención raw del BMP280: `adc_p`↑ = P↓ (Bosch usa `1048576 − adc_P`).",
            "- σ calculada como desviación poblacional sobre el tramo `fan=0`.",
            f"- Ventana mínima de cordura: {MIN_SAMPLES} muestras por tramo.",
            "- Esta evidencia solo es válida con robot físico; el self-test host no",
            "  sustituye a P1.",
        ]
    )
    manifest_path.write_text("\n".join(rows) + "\n", encoding="utf-8")
    print(f"evidence: {manifest_path} ({analysis.result})")


def write_evidence_p2(
    analysis: Analysis,
    capture_auto: Path,
    capture_zero: Path,
    output: Path,
    command: str,
) -> None:
    output.mkdir(parents=True, exist_ok=True)
    summary_path = output / "summary.txt"
    manifest_path = output / "MANIFEST.md"

    commit = _run_git(["rev-parse", "--short", "HEAD"])
    dirty = bool(_run_git(["status", "--porcelain"]))
    tree = "sucio" if dirty else "limpio"
    md5_auto = _md5(capture_auto)
    md5_zero = _md5(capture_zero)
    stats = analysis.stats

    summary_lines = [f"test={analysis.test}", f"result={analysis.result}"]
    for pass_name in ("A", "B"):
        pass_stats = stats.get(pass_name, {})
        summary_lines.append(f"pass={pass_name}")
        for key in (
            "samples",
            "off_samples",
            "on_samples",
            "on_raw_samples",
            "step_t_ms",
            "stable_start_t_ms",
            "zero_events",
            "p_demo0",
            "p_prev",
            "drift_pa",
            "drift_s",
            "drift_pa_s",
            "drift_ref_ms",
            "mean_dp_off",
            "sigma_dp_off",
            "mean_dp_on",
            "mean_p_on",
            "mean_p_off",
            "mean_t_on",
            "max_p_pa_error",
            "max_t_c_error",
            "mean_p_hpa",
            "mean_mmh2o",
            "mean_g",
            "mean_g_pre_d15",
            "mean_g_emitida",
            "expect_mmh2o",
            "expect_g",
            "rel_hpa",
            "rel_mmh2o",
            "rel_g",
            "max_spi_us",
            "max_upd_us",
            "malformed",
        ):
            if key in pass_stats:
                value = pass_stats[key]
                summary_lines.append(
                    f"{pass_name}.{key}={value if isinstance(value, int) else _format_number(float(value))}"
                )
        if "drift_ref" in pass_stats:
            summary_lines.append(f"{pass_name}.drift_ref={pass_stats['drift_ref']}")
    summary_lines.append(f"p2_off_delta_max_pa={P2_OFF_DELTA_MAX_PA:.0f}")
    summary_lines.append(f"p2_off_sigma_max_pa={P2_OFF_SIGMA_MAX_PA:.0f}")
    summary_lines.append(f"p2_on_delta_min_pa={P2_ON_DELTA_MIN_PA:.0f}")
    summary_lines.append(f"p2_pa_match_max_pa={P2_PA_MATCH_MAX_PA:.1f}")
    summary_lines.append(f"p2_units_rel_max={P2_UNITS_REL_MAX:.2f}")
    summary_lines.append(f"spi_limit_us={SPI_MAX_US:.0f}")
    summary_lines.append(f"update_limit_us={UPDATE_MAX_US:.0f}")
    for check in analysis.checks:
        summary_lines.append(f"check.{check.name}={'PASS' if check.ok else 'FAIL'} ({check.detail})")
    if analysis.failures():
        summary_lines.append("failures=" + " | ".join(analysis.failures()))
    summary_path.write_text("\n".join(summary_lines) + "\n", encoding="utf-8")

    a = stats.get("A", {})
    b = stats.get("B", {})
    rows = [
        "# MANIFEST — pressure — P2 (cero de demo, ΔP y unidades)",
        "",
        f"> Generado por `{Path(__file__).name}` v{TOOL_VERSION}. Capturas: "
        f"`{capture_auto.name}` (A) y `{capture_zero.name}` (B) · árbol `{tree}`.",
        "",
        "| Test | Comando | Commit | MD5 | Resultado | Ficheros |",
        "|---|---|---|---|---|---|",
        f"| P2 | `{command}` | `{commit}` ({tree}) | auto `{md5_auto}` · zero `{md5_zero}` | "
        f"**{analysis.result}** — A: `BMP ZERO src=demo`, P_demo0={_format_number(a.get('p_demo0', float('nan')))} Pa, "
        f"ΔP_off={_format_number(a.get('mean_dp_off', float('nan')))} Pa, "
        f"ΔP_on={_format_number(a.get('mean_dp_on', float('nan')))} Pa; "
        f"B: manual+demo, P_demo0={_format_number(b.get('p_demo0', float('nan')))} Pa, "
        f"ΔP_off={_format_number(b.get('mean_dp_off', float('nan')))} Pa, "
        f"ΔP_on={_format_number(b.get('mean_dp_on', float('nan')))} Pa; "
        f"drift A/B={_format_number(a.get('drift_pa', float('nan')))}/"
        f"{_format_number(b.get('drift_pa', float('nan')))} Pa "
        f"({_format_number(a.get('drift_pa_s', float('nan')))}/"
        f"{_format_number(b.get('drift_pa_s', float('nan')))} Pa/s; "
        f"A ref {a.get('drift_ref', '-')}, B ref {b.get('drift_ref', '-')}); "
        f"SPI≤{_format_number(a.get('max_spi_us', float('nan')))} µs, "
        f"update≤{_format_number(a.get('max_upd_us', float('nan')))} µs | "
        f"`{capture_auto.name}`, `{capture_zero.name}`, `summary.txt`, `run_auto.txt`, `run_zero.txt` |",
        "",
        "## Checks",
        "",
        "| Check | Resultado | Detalle |",
        "|---|---|---|",
    ]
    for check in analysis.checks:
        rows.append(f"| `{check.name}` | {'PASS' if check.ok else 'FAIL'} | {check.detail} |")
    rows.extend(
        [
            "",
            "## Umbrales (ROADMAP §5.8)",
            "",
            f"- Pasada A: `BMP ZERO src=demo` (sin cero manual).",
            f"- Pasada B: `BMP ZERO src=manual` antes de la demo + `BMP ZERO src=demo`.",
            f"- `P_demo0` = última `p_pa` de los 2 s a `fan=0`; OFF/ON se miden contra él.",
            f"- |ΔP| OFF ≤ {P2_OFF_DELTA_MAX_PA:.0f} Pa y σ OFF ≤ {P2_OFF_SIGMA_MAX_PA:.0f} Pa.",
            f"- ΔP ON estable ≥ {P2_ON_DELTA_MIN_PA:.0f} Pa y > {DIFF_MIN_SIGMA:.0f}σ OFF.",
            f"- Deriva baseline/manual→demo informativa (`drift_pa`, `drift_s`, `drift_pa_s`, `drift_ref`); no es assert.",
            f"- A usa el baseline de boot modelado ({P2_BOOT_BASELINE_MS} ms = 500 ms + 8/20 Hz); B, el `BMP ZERO src=manual`.",
            f"- Coherencia de unidades ≤ {P2_UNITS_REL_MAX * 100:.0f} % en la media ON.",
            f"- `p_pa` firmware vs referencia Python ±{P2_PA_MATCH_MAX_PA:.1f} Pa; `t_c` ±{P2_TEMP_MATCH_MAX_C:.2f} °C.",
            f"- Ventana ON sin rampa: {ON_STABLE_DELAY_MS} ms tras `BMP DEMO ... fan=20`.",
            f"- SPI ≤ {SPI_MAX_US:.0f} µs y update ≤ {UPDATE_MAX_US:.0f} µs.",
            "",
            "## Notas",
            "",
            "- `ΔP = P_demo0 − p_pa`; positivo con succión. El harness recalcula desde `p_pa`.",
            "- Unidades: `p_hpa = p_pa/100`, `mmh2o = ΔP/9,80665`, `g = ΔP·A_eff/9,80665·1000` con A_eff=37,3296 cm² (D15; A_nom=38,25 referencia).",
            "- `mean_g` es el g esperado con A_eff; `mean_g_pre_d15` es el g de la captura (A_nom); `mean_g_emitida` es la proyección D15 (pre-D15 escalada o captura D15 directa).",
            "- La referencia Python replica la compensación integer Bosch sobre `BMP CAL` + `adc_*`.",
            "- Esta evidencia solo es válida con robot físico; el self-test host no sustituye a P2.",
        ]
    )
    manifest_path.write_text("\n".join(rows) + "\n", encoding="utf-8")
    print(f"evidence: {manifest_path} ({analysis.result})")


def write_evidence_p3(analysis: Analysis, capture_path: Path, output: Path, command: str) -> None:
    output.mkdir(parents=True, exist_ok=True)
    summary_path = output / "summary.txt"
    manifest_path = output / "MANIFEST.md"

    commit = _run_git(["rev-parse", "--short", "HEAD"])
    dirty = bool(_run_git(["status", "--porcelain"]))
    tree = "sucio" if dirty else "limpio"
    capture_md5 = _md5(capture_path)
    stats = analysis.stats
    levels = stats.get("levels", [])

    summary_lines = [f"test={analysis.test}", f"result={analysis.result}"]
    if "p_demo0" in stats:
        summary_lines.append(f"p_demo0={_format_number(float(stats['p_demo0']))}")
    if "drift0_pa_s" in stats:
        summary_lines.append(f"drift0_pa_s={_format_number(float(stats['drift0_pa_s']))} (informativa)")
    for level in levels:
        fan = level["fan"]
        summary_lines.append(f"level={fan}")
        for key in (
            "t_start",
            "stable_start",
            "n",
            "mean_dp",
            "mean_dp_fw",
            "baseline_delta_pa",
            "sigma",
            "sigma_8s",
            "sigma_2s",
            "n_sigma2",
            "drift0_pa_s",
            "mmh2o",
            "g",
            "mean_g",
            "mean_g_pre_d15",
            "mean_g_emitida",
            "rel_mmh2o",
            "rel_g",
            "mean_mmh2o_fw",
            "mean_g_fw",
            "units_abs_pa",
        ):
            if key in level:
                value = level[key]
                summary_lines.append(
                    f"L{fan}.{key}={value if isinstance(value, int) else _format_number(float(value))}"
                )
    summary_lines.append(f"p3_stable_delay_ms={P3_STABLE_DELAY_MS}")
    summary_lines.append(f"p3_mono_tol_pa={P3_MONO_TOL_PA:.0f}")
    summary_lines.append(f"p3_off_delta_max_pa={P3_OFF_DELTA_MAX_PA:.0f}")
    summary_lines.append(f"p3_off_sigma_max_pa={P3_OFF_SIGMA_MAX_PA:.0f}")
    summary_lines.append(f"p3_units_rel_max={P3_UNITS_REL_MAX:.2f}")
    summary_lines.append(f"p3_units_abs_max_pa={P3_UNITS_ABS_PA:.0f}")
    summary_lines.append(f"spi_limit_us={SPI_MAX_US:.0f}")
    summary_lines.append(f"update_limit_us={UPDATE_MAX_US:.0f}")
    for check in analysis.checks:
        summary_lines.append(f"check.{check.name}={'PASS' if check.ok else 'FAIL'} ({check.detail})")
    if analysis.failures():
        summary_lines.append("failures=" + " | ".join(analysis.failures()))
    summary_path.write_text("\n".join(summary_lines) + "\n", encoding="utf-8")

    level_rows = [
        "| Nivel % | ΔP Pa | σ Pa | mmH2O | g | n |",
        "|---|---|---|---|---|---|",
    ]
    for level in levels:
        level_rows.append(
            f"| {level['fan']} | {_format_number(level.get('mean_dp', float('nan')))} | "
            f"{_format_number(level.get('sigma', float('nan')))} | "
            f"{_format_number(level.get('mmh2o', float('nan')))} | "
            f"{_format_number(level.get('g', float('nan')))} | {level.get('n', 0)} |"
        )

    rows = [
        "# MANIFEST — pressure — P3 (barrido 0–20 % y curvas)",
        "",
        f"> Generado por `{Path(__file__).name}` v{TOOL_VERSION}. Captura: "
        f"`{capture_path.name}` · árbol `{tree}`.",
        "",
        "| Test | Comando | Commit | MD5 | Resultado | Ficheros |",
        "|---|---|---|---|---|---|",
        f"| P3 | `{command}` | `{commit}` ({tree}) | `{capture_md5}` | "
        f"**{analysis.result}** — niveles {stats.get('steps', [])}; "
        f"ΔP(20)={_format_number(levels[4].get('mean_dp', float('nan')) if len(levels) > 4 else float('nan'))} Pa; "
        f"ΔP(0)={_format_number(levels[0].get('mean_dp', float('nan')) if levels else float('nan'))} Pa; "
        f"unidades≤{_format_number(stats.get('max_units_rel', float('nan')) * 100)} %; "
        f"SPI≤{_format_number(stats.get('max_spi_us', float('nan')))} µs, "
        f"update≤{_format_number(stats.get('max_upd_us', float('nan')))} µs | "
        f"`capture.txt`, `summary.txt`, `suction_curve.png`, `suction_curve.csv`, `run.txt` |",
        "",
        "## Niveles",
        "",
        *level_rows,
        "",
        "## Checks",
        "",
        "| Check | Resultado | Detalle |",
        "|---|---|---|",
    ]
    for check in analysis.checks:
        rows.append(f"| `{check.name}` | {'PASS' if check.ok else 'FAIL'} | {check.detail} |")
    rows.extend(
        [
            "",
            "## Umbrales (ROADMAP §5.9)",
            "",
            "- Niveles 0/5/10/15/20 %; 10 s por nivel, 2 s de rampa descartados.",
            f"- `P_demo0` = `BMP ZERO src=sweep`; ΔP_i = P_demo0 − p_pa_i.",
            f"- Monotonía: ΔP_(i+1) ≥ ΔP_i − max({P3_MONO_TOL_PA:.0f} Pa, 2σ_i); ΔP(20) ≥ ΔP(5).",
            f"- |mean ΔP(0)| ≤ {P3_OFF_DELTA_MAX_PA:.0f} Pa y σ(0) ≤ {P3_OFF_SIGMA_MAX_PA:.0f} Pa.",
            f"- Coherencia mmH2O/g: 0 % absoluta ≤{P3_UNITS_ABS_PA:.0f} Pa; 5–20 % relativa ≤{P3_UNITS_REL_MAX * 100:.0f} %.",
            f"- SPI ≤ {SPI_MAX_US:.0f} µs y update ≤ {UPDATE_MAX_US:.0f} µs; `BMP STEP END`/`BMP OFF`.",
            "",
            "## Notas",
            "",
            "- `g = ΔP·A_eff·0,01019716` con A_eff=37,3296 cm² (D15; A_nom=38,25 referencia).",
            "- En capturas previas a D15, `mean_g_fw` es el g pre-D15 (A_nom); el `g`/`mean_g` de la tabla es A_eff.",
            "- `mean_g_emitida` es la proyección D15 (pre-D15 escalada A_eff/A_nom o captura D15 directa); `rel_g` la compara con el esperado A_eff.",
            "- 0 %: `mean ΔP` sobre 8 s; `σ` sobre los 2 s previos a `P_demo0`; `drift0_pa_s` informativa (pendiente de `p_pa` en 8 s).",
            "- `suction_curve.png`/`.csv` los genera `tools/plot_suction_curve.py` desde la captura.",
            "- P3-scale (báscula) queda pendiente y no se ejecuta en esta fase.",
        ]
    )
    manifest_path.write_text("\n".join(rows) + "\n", encoding="utf-8")
    print(f"evidence: {manifest_path} ({analysis.result})")


# ── Self-test ──────────────────────────────────────────────────────────────


def _mutate(text: str, func: Callable[[list], list]) -> str:
    return "\n".join(func(text.splitlines())) + "\n"


def _without(prefix: str) -> Callable[[list], list]:
    return lambda lines: [line for line in lines if not line.startswith(prefix)]


def _rewrite_on_pressure(lines: list, rewrite: Callable[[int, int, bool], int]) -> list:
    """Reescribe adc_p de las muestras fan=20; rewrite(t, adc_p, estable)."""
    step = None
    for line in lines:
        match = DEMO_RE.match(line.strip())
        if match and int(match.group(2)) == 20:
            step = int(match.group(1))
    if step is None:
        for line in lines:
            match = F1_SAMPLE_RE.match(line.strip()) or F2_SAMPLE_RE.match(line.strip())
            if match and int(match.group(5) if F1_SAMPLE_RE.match(line.strip()) else match.group(12)) == 20:
                step = int(match.group(1))
                break
    result = []
    for line in lines:
        match = F1_SAMPLE_RE.match(line.strip())
        if match and int(match.group(5)) == 20:
            t = int(match.group(1))
            stable = step is not None and t > step + ON_STABLE_DELAY_MS
            new_pressure = rewrite(t, int(match.group(4)), stable)
            line = (
                f"BMP t={match.group(1)} id=0x{match.group(2)} "
                f"adc_t={match.group(3)} adc_p={new_pressure} "
                f"fan={match.group(5)} spi_us={match.group(6)} upd_us={match.group(7)}"
            )
        result.append(line)
    return result


# Calibración de la captura F1 real, usada por los fixtures sintéticos de P2.
F2_FIXTURE_CAL = {
    "t1": 28301,
    "t2": 26327,
    "t3": 50,
    "p1": 37460,
    "p2": -10548,
    "p3": 3024,
    "p4": 7674,
    "p5": -240,
    "p6": -7,
    "p7": 15500,
    "p8": -14600,
    "p9": 6000,
}
F2_ADC_T = 562888
F2_ADC_P_OFF = 323032
F2_ADC_P_ON = 326450


def _f2_sample_line(t: int, adc_t: int, adc_p: int, fan: int, ambient: float, base: int = 1) -> str:
    t_centi, p_q24 = compensate(F2_FIXTURE_CAL, adc_t, adc_p)
    p_pa = p_q24 / 256.0
    p_hpa = p_pa / 100.0
    dp = ambient - p_pa
    mm = dp / PA_PER_MMH2O
    g = dp * (SUCTION_AREA_CM2 * 1e-4) / GRAVITY_M_S2 * 1000.0
    return (
        f"BMP t={t} id=0x58 t_c={t_centi / 100.0:.2f} p_pa={p_pa:.2f} "
        f"p_hpa={p_hpa:.3f} dp_pa={dp:.2f} mmh2o={mm:.3f} g={g:.2f} "
        f"base={base} adc_t={adc_t} adc_p={adc_p} fan={fan} spi_us=14.8 upd_us=15.2"
    )


def _build_f2_fixture(pass_name: str) -> str:
    last_off_adc = F2_ADC_P_OFF + (38 % 5) - 2
    p_demo0 = _pressure_pa(F2_FIXTURE_CAL, F2_ADC_T, last_off_adc)
    # Baseline de arranque (A) o cero manual (B), solo para la deriva informativa.
    p_prev = p_demo0 + (5.0 if pass_name == "A" else 2.0)
    lines = [
        "BMP INIT id=0x58 chip=BMP280",
        "BMP CAL " + " ".join(f"{key}={value}" for key, value in F2_FIXTURE_CAL.items()),
        "BMP CFG mode=normal osrs_t=2 osrs_p=16 iir=4 read_hz=20 divider=50 area_cm2=37.33 area_nom_cm2=38.25 area_eff_cm2=37.3296",
    ]
    if pass_name == "B":
        lines.append(f"BMP ZERO src=manual t=1200 p_pa={p_prev:.2f} base=1")
    lines.append("BMP DEMO t=5000 fan=0")
    for index in range(39):
        t = 5050 + index * 50
        adc_p = F2_ADC_P_OFF + (index % 5) - 2
        lines.append(_f2_sample_line(t, F2_ADC_T, adc_p, 0, p_prev))
    lines.append(f"BMP ZERO src=demo t=7000 p_pa={p_demo0:.2f} base=1")
    lines.append("BMP DEMO t=7000 fan=20")
    for index in range(159):
        t = 7050 + index * 50
        adc_p = F2_ADC_P_ON + (index % 7) - 3
        lines.append(_f2_sample_line(t, F2_ADC_T - 40, adc_p, 20, p_demo0))
    lines.append("BMP OFF")
    return "\n".join(lines) + "\n"


def _f2_replace(line: str, key: str, value: str) -> str:
    pattern = re.compile(rf"(\b{key}=)(-?\d+(?:\.\d+)?)")
    return pattern.sub(lambda match: match.group(1) + value, line, count=1)


def _f2_is_sample(line: str) -> bool:
    return bool(F2_SAMPLE_RE.match(line.strip()))


def _f2_fan(line: str) -> Optional[int]:
    match = F2_SAMPLE_RE.match(line.strip())
    return int(match.group(12)) if match else None


def _f2_dp(line: str) -> Optional[float]:
    match = F2_SAMPLE_RE.match(line.strip())
    return float(match.group(6)) if match else None


def _f2_t(line: str) -> Optional[int]:
    match = F2_SAMPLE_RE.match(line.strip())
    return int(match.group(1)) if match else None


def _f2_sample_pa(line: str) -> Optional[float]:
    match = F2_SAMPLE_RE.match(line.strip())
    return float(match.group(4)) if match else None


def _f2_demo_zero_pa(lines: list) -> Optional[float]:
    pattern = re.compile(r"^BMP ZERO src=demo t=\d+ p_pa=(-?\d+(?:\.\d+)?) base=\d+$")
    for line in lines:
        match = pattern.match(line.strip())
        if match:
            return float(match.group(1))
    return None


def _p2_off_delta(lines: list) -> list:
    out = []
    for line in lines:
        if _f2_fan(line) == 0 and _f2_sample_pa(line) is not None:
            line = _f2_replace(line, "p_pa", f"{_f2_sample_pa(line) - 3.0:.2f}")
        out.append(line)
    return out


def _p2_off_sigma(lines: list) -> list:
    out = []
    for line in lines:
        if _f2_fan(line) == 0 and _f2_sample_pa(line) is not None:
            value = 2.0 if (_f2_t(line) or 0) % 100 < 50 else -2.0
            line = _f2_replace(line, "p_pa", f"{_f2_sample_pa(line) + value:.2f}")
        out.append(line)
    return out


def _p2_on_delta(lines: list) -> list:
    p_demo0 = _f2_demo_zero_pa(lines)
    if p_demo0 is None:
        return lines
    return [
        _f2_replace(line, "p_pa", f"{p_demo0:.2f}") if _f2_fan(line) == 20 else line
        for line in lines
    ]


def _p2_on_sigma(lines: list) -> list:
    p_demo0 = _f2_demo_zero_pa(lines)
    if p_demo0 is None:
        return lines
    out = []
    for line in lines:
        if _f2_fan(line) == 20:
            line = _f2_replace(line, "p_pa", f"{p_demo0 - 10.0:.2f}")
        elif _f2_fan(line) == 0 and _f2_sample_pa(line) is not None:
            value = 3.0 if (_f2_t(line) or 0) % 100 < 50 else -3.0
            line = _f2_replace(line, "p_pa", f"{_f2_sample_pa(line) + value:.2f}")
        out.append(line)
    return out


def _p2_p_ref(lines: list) -> list:
    out = []
    for line in lines:
        if _f2_is_sample(line) and _f2_sample_pa(line) is not None:
            line = _f2_replace(line, "p_pa", f"{_f2_sample_pa(line) + 1.0:.2f}")
        out.append(line)
    return out


def _p2_base(lines: list) -> list:
    return [_f2_replace(line, "base", "0") if _f2_is_sample(line) else line for line in lines]


def _p2_zero_base(lines: list) -> list:
    return [
        _f2_replace(line, "base", "0") if line.strip().startswith("BMP ZERO") else line
        for line in lines
    ]


def _p2_units(lines: list) -> list:
    out = []
    for line in lines:
        if _f2_fan(line) == 20:
            match = re.search(r"\bmmh2o=(-?\d+(?:\.\d+)?)", line)
            if match:
                line = _f2_replace(line, "mmh2o", f"{float(match.group(1)) * 2.0:.3f}")
        out.append(line)
    return out


def _p2_g_anom(lines: list) -> list:
    factor = SUCTION_AREA_NOMINAL_CM2 / SUCTION_AREA_EFFECTIVE_CM2
    out = []
    for line in lines:
        if _f2_fan(line) == 20:
            match = re.search(r"\bg=(-?\d+(?:\.\d+)?)", line)
            if match:
                line = _f2_replace(line, "g", f"{float(match.group(1)) * factor:.2f}")
        out.append(line)
    return out


def _p2_inverted(lines: list) -> list:
    p_demo0 = _f2_demo_zero_pa(lines)
    if p_demo0 is None:
        return lines
    return [
        _f2_replace(line, "p_pa", f"{p_demo0 + 100.0:.2f}") if _f2_fan(line) == 20 else line
        for line in lines
    ]


def _p3_sample_line(t: int, p_pa: float, dp: float, fan: int, spi: float = 14.8, upd: float = 19.9) -> str:
    mm = dp / PA_PER_MMH2O
    grams = dp * (SUCTION_AREA_CM2 * 1e-4) / GRAVITY_M_S2 * 1000.0
    return (
        f"BMP t={t} id=0x58 t_c=35.00 p_pa={p_pa:.2f} p_hpa={p_pa / 100.0:.3f} "
        f"dp_pa={dp:.2f} mmh2o={mm:.3f} g={grams:.2f} base=1 "
        f"adc_t=562888 adc_p=323032 fan={fan} spi_us={spi:.1f} upd_us={upd:.1f}"
    )


def _build_p3_fixture() -> str:
    p0 = 102200.0
    startup = p0 + 2.0
    lines = [
        "BMP INIT id=0x58 chip=BMP280",
        "BMP CAL " + " ".join(f"{key}={value}" for key, value in F2_FIXTURE_CAL.items()),
        "BMP CFG mode=normal osrs_t=2 osrs_p=16 iir=4 read_hz=20 divider=50 area_cm2=37.33 area_nom_cm2=38.25 area_eff_cm2=37.3296",
        "BMP STEP fan=0",
    ]
    for index in range(199):
        t = 50 + index * 50
        p_pa = p0 + ((index % 5) - 2) * 0.2
        lines.append(_p3_sample_line(t, p_pa, startup - p_pa, 0))
    lines.append(f"BMP ZERO src=sweep t=10000 p_pa={p0:.2f} base=1")
    t0 = 10000
    for fan, target in ((5, 150.0), (10, 350.0), (15, 500.0), (20, 650.0)):
        lines.append(f"BMP STEP fan={fan}")
        for index in range(199):
            t = t0 + 50 + index * 50
            p_pa = p0 - target + ((index % 5) - 2) * 0.2
            lines.append(_p3_sample_line(t, p_pa, target, fan))
        t0 += 10000
    lines.extend(["BMP STEP END", "BMP OFF"])
    return "\n".join(lines) + "\n"


def _p3_shift_level(lines: list, fan: int, delta: float) -> list:
    out = []
    for line in lines:
        if _f2_fan(line) == fan and _f2_sample_pa(line) is not None:
            line = _f2_replace(line, "p_pa", f"{_f2_sample_pa(line) + delta:.2f}")
        out.append(line)
    return out


def _p3_off0_sigma(lines: list) -> list:
    out = []
    for line in lines:
        if _f2_fan(line) == 0 and _f2_sample_pa(line) is not None:
            value = 2.0 if (_f2_t(line) or 0) % 100 < 50 else -2.0
            line = _f2_replace(line, "p_pa", f"{_f2_sample_pa(line) + value:.2f}")
        out.append(line)
    return out


def _p3_level0_drift(lines: list) -> list:
    """Deriva lineal de 5 Pa en el tramo 0 %: σ(8 s)>1, σ(2 s)≤1, media 2 Pa."""
    pattern = re.compile(r"^BMP ZERO src=sweep t=\d+ p_pa=(-?\d+(?:\.\d+)?) base=\d+$")
    p_demo0 = None
    for line in lines:
        match = pattern.match(line.strip())
        if match:
            p_demo0 = float(match.group(1))
            break
    if p_demo0 is None:
        return lines
    out = []
    for line in lines:
        if _f2_fan(line) == 0 and _f2_sample_pa(line) is not None:
            t = _f2_t(line) or 0
            new_pa = p_demo0 + 5.0 * (1.0 - t / 10000.0)
            line = _f2_replace(line, "p_pa", f"{new_pa:.2f}")
        out.append(line)
    return out


def _p3_units(lines: list) -> list:
    out = []
    for line in lines:
        if _f2_fan(line) == 10:
            match = re.search(r"\bmmh2o=(-?\d+(?:\.\d+)?)", line)
            if match:
                line = _f2_replace(line, "mmh2o", f"{float(match.group(1)) * 2.0:.3f}")
        out.append(line)
    return out


def _p3_units0(lines: list) -> list:
    out = []
    for line in lines:
        if _f2_fan(line) == 0:
            match = re.search(r"\bmmh2o=(-?\d+(?:\.\d+)?)", line)
            if match:
                line = _f2_replace(line, "mmh2o", f"{float(match.group(1)) * 10.0:.3f}")
        out.append(line)
    return out


def _p3_g_anom(lines: list) -> list:
    factor = SUCTION_AREA_NOMINAL_CM2 / SUCTION_AREA_EFFECTIVE_CM2
    out = []
    for line in lines:
        if _f2_fan(line) == 20:
            match = re.search(r"\bg=(-?\d+(?:\.\d+)?)", line)
            if match:
                line = _f2_replace(line, "g", f"{float(match.group(1)) * factor:.2f}")
        out.append(line)
    return out


def _p3_cases() -> list:
    text = _build_p3_fixture()
    return [
        ("off0", _mutate(text, lambda lines: _p3_shift_level(lines, 0, -3.0)), "off0"),
        ("off0_sigma", _mutate(text, _p3_off0_sigma), "off0_sigma"),
        ("monotonic", _mutate(text, lambda lines: _p3_shift_level(lines, 10, 250.0)), "monotonic"),
        ("20_ge_5", _mutate(text, lambda lines: _p3_shift_level(lines, 20, 550.0)), "20_ge_5"),
        ("units", _mutate(text, _p3_units), "units"),
        ("units0", _mutate(text, _p3_units0), "units"),
        ("g_anom", _mutate(text, _p3_g_anom), "units"),
        ("steps", _mutate(text, _without("BMP STEP fan=10")), "steps"),
        ("step_end", _mutate(text, _without("BMP STEP END")), "step_end"),
        ("zero", _mutate(text, _without("BMP ZERO src=sweep")), "zero"),
        ("bmp_off", _mutate(text, _without("BMP OFF")), "bmp_off"),
        ("timing", _mutate(text, lambda lines: [line.replace("spi_us=14.8", "spi_us=30.0", 1) for line in lines]), "spi_budget"),
    ]


def _build_p2_cases() -> list:
    auto = _build_f2_fixture("A")
    zero = _build_f2_fixture("B")
    auto_with_manual = auto.replace(
        "BMP DEMO t=5000 fan=0",
        "BMP ZERO src=manual t=4500 p_pa=102100.00 base=1\nBMP DEMO t=5000 fan=0",
    )
    return [
        ("A.off_delta", _mutate(auto, _p2_off_delta), zero, "A.off_delta"),
        ("A.off_sigma", _mutate(auto, _p2_off_sigma), zero, "A.off_sigma"),
        ("A.on_delta", _mutate(auto, _p2_on_delta), zero, "A.on_delta"),
        ("A.on_sigma", _mutate(auto, _p2_on_sigma), zero, "A.on_sigma"),
        ("A.p_ref", _mutate(auto, _p2_p_ref), zero, "A.p_ref"),
        ("A.base", _mutate(auto, _p2_base), zero, "A.base"),
        ("A.units", _mutate(auto, _p2_units), zero, "A.units"),
        ("A.g_anom", _mutate(auto, _p2_g_anom), zero, "A.units"),
        ("A.demo_missing", _mutate(auto, _without("BMP ZERO src=demo")), zero, "A.base"),
        ("A.manual_present", auto_with_manual, zero, "A.base"),
        ("A.zero_base", _mutate(auto, _p2_zero_base), zero, "A.base"),
        ("B.manual_missing", auto, _mutate(zero, _without("BMP ZERO src=manual")), "B.base"),
        ("B.demo_missing", auto, _mutate(zero, _without("BMP ZERO src=demo")), "B.base"),
        ("B.zero_base", auto, _mutate(zero, _p2_zero_base), "B.base"),
        ("B.base", auto, _mutate(zero, _p2_base), "B.base"),
    ]


def run_self_test() -> int:
    assert SPI_MAX_US == 25.0
    assert UPDATE_MAX_US == 60.0
    assert DIFF_MIN_SIGMA == 5.0
    assert DIFF_MIN_COUNTS == 20.0
    assert P2_OFF_DELTA_MAX_PA == 2.0
    assert P2_OFF_SIGMA_MAX_PA == 1.0
    assert P2_ON_DELTA_MIN_PA == 5.0

    if not FIXTURE.is_file():
        print(f"error: falta el fixture {FIXTURE}", file=sys.stderr)
        return 2

    fixture_text = FIXTURE.read_text(encoding="utf-8")
    total = 0
    passed = 0
    failures: list = []

    def expect(name: str, condition: bool, detail: str = "") -> None:
        nonlocal total, passed
        total += 1
        if condition:
            passed += 1
        else:
            failures.append(f"{name}: {detail}")

    # Vector de la datasheet (BST-BMP280-DS001-26 §3.11.3).
    ds_cal = {
        "t1": 27504,
        "t2": 26435,
        "t3": -1000,
        "p1": 36477,
        "p2": -10685,
        "p3": 3024,
        "p4": 2855,
        "p5": 140,
        "p6": -7,
        "p7": 15500,
        "p8": -14600,
        "p9": 6000,
    }
    t_centi, p_q24 = compensate(ds_cal, 519888, 415148)
    p_pa = p_q24 / 256.0
    expect("datasheet.temp", t_centi == 2508, f"t_centi={t_centi}")
    expect("datasheet.p_pa", abs(p_pa - 100653.25) <= 0.01, f"p_pa={p_pa:.5f}")
    expect("datasheet.p_trunc", int(p_pa) == 100653, f"int={int(p_pa)}")
    expect("datasheet.p_q24", p_q24 == 25767233, f"q24={p_q24}")

    # P1: fixture y casos existentes.
    parsed = parse_capture(fixture_text)
    expect("fixture.parse.init", parsed.init is not None and parsed.init["id"] == 0x58, "id")
    expect("fixture.parse.cal", _has_calibration(parsed.cal), "calibración")
    expect("fixture.parse.cfg", parsed.cfg is not None and parsed.cfg.get("divider") == 50, "cfg")
    expect("fixture.parse.off", len(parsed.off_samples()) == 40, f"{len(parsed.off_samples())}")
    expect("fixture.parse.on", len(parsed.on_samples()) == 160, f"{len(parsed.on_samples())}")
    expect("fixture.parse.stable", len(parsed.on_stable_samples()) == 120, f"{len(parsed.on_stable_samples())}")
    expect("fixture.parse.off_marker", parsed.bmp_off, "BMP OFF")
    expect("fixture.parse.no_malformed", not parsed.malformed, str(parsed.malformed[:1]))

    base = analyze(parsed, "P1")
    expect("fixture.analyze.pass", base.ok, " | ".join(base.failures()))
    expect("fixture.analyze.abs_delta", abs(base.stats.get("delta_adc_p", 0)) >= 20, "|Δ|")
    expect("fixture.analyze.spi", base.stats.get("max_spi_us", 999) <= SPI_MAX_US, "spi")
    expect("fixture.analyze.update", base.stats.get("max_upd_us", 999) <= UPDATE_MAX_US, "update")

    noisy = "ruido de arranque\nBMP280 no es una línea\n\n" + fixture_text
    expect("parser.garbage", analyze(parse_capture(noisy), "P1").ok, "basura tolerada")

    p1_cases: list = []

    def add_p1_case(name: str, text: str, failed_check: str) -> None:
        p1_cases.append((name, text, failed_check))

    add_p1_case("no_off", _mutate(fixture_text, _without("BMP OFF")), "bmp_off")
    add_p1_case(
        "flat_pressure",
        _mutate(fixture_text, lambda lines: _rewrite_on_pressure(lines, lambda t, p, stable: 415148 if stable else p)),
        "delta_counts",
    )
    add_p1_case("spi_over", _mutate(fixture_text, lambda lines: [line.replace("spi_us=8.4", "spi_us=30.0", 1) for line in lines]), "spi_budget")
    add_p1_case("update_over", _mutate(fixture_text, lambda lines: [line.replace("upd_us=17.5", "upd_us=70.0", 1) for line in lines]), "update_budget")
    add_p1_case("no_cfg", _mutate(fixture_text, _without("BMP CFG")), "cfg")
    add_p1_case("no_init", _mutate(fixture_text, _without("BMP INIT")), "init")
    add_p1_case("no_cal", _mutate(fixture_text, _without("BMP CAL")), "cal")
    add_p1_case(
        "few_on",
        _mutate(
            fixture_text,
            lambda lines: [line for line in lines if " fan=20 " not in line][:]
            + [line for line in lines if " fan=20 " in line][:5],
        ),
        "windows",
    )
    for name, text, failed_check in p1_cases:
        candidate = analyze(parse_capture(text), "P1")
        expect(f"case.{name}.fails", not candidate.ok, "debía fallar")
        expect(f"case.{name}.check", _check_ok(candidate, failed_check) is False, f"check {failed_check}")

    negative = _mutate(
        fixture_text,
        lambda lines: _rewrite_on_pressure(lines, lambda t, p, stable: p + 300 if stable else p),
    )
    expect("case.negative_direction.passes", analyze(parse_capture(negative), "P1").ok, "dirección")

    ramp_ignored = _mutate(
        fixture_text,
        lambda lines: _rewrite_on_pressure(lines, lambda t, p, stable: p if stable else 400000),
    )
    expect("case.ramp_ignored.passes", analyze(parse_capture(ramp_ignored), "P1").ok, "rampa ignorada")

    ramp_only = _mutate(
        fixture_text,
        lambda lines: _rewrite_on_pressure(lines, lambda t, p, stable: 415148 if stable else 400000),
    )
    ramp_only_analysis = analyze(parse_capture(ramp_only), "P1")
    expect("case.ramp_only.fails", not ramp_only_analysis.ok, "debía fallar por ventana estable plana")
    expect("case.ramp_only.check", _check_ok(ramp_only_analysis, "delta_counts") is False, "check delta_counts")

    # P2: fixture sintético A/B y casos PASS/FAIL.
    auto_text = _build_f2_fixture("A")
    zero_text = _build_f2_fixture("B")
    auto_capture = parse_capture(auto_text)
    zero_capture = parse_capture(zero_text)
    expect("p2.fix.auto_samples", len(auto_capture.samples) == 198, f"{len(auto_capture.samples)}")
    expect(
        "p2.fix.auto_zero",
        len(auto_capture.zero) == 1 and auto_capture.zero[0]["src"] == "demo",
        f"{auto_capture.zero}",
    )
    expect("p2.fix.zero_events", len(zero_capture.zero) == 2, f"{len(zero_capture.zero)}")
    expect("p2.fix.no_malformed", not auto_capture.malformed and not zero_capture.malformed, "malformed")
    p2 = analyze_p2(auto_capture, zero_capture)
    expect("p2.pass", p2.ok, " | ".join(p2.failures()))
    expect("p2.a_off", abs(p2.stats["A"]["mean_dp_off"]) <= P2_OFF_DELTA_MAX_PA, "A off")
    expect("p2.a_on", p2.stats["A"]["mean_dp_on"] >= P2_ON_DELTA_MIN_PA, "A on")
    expect("p2.b_off", abs(p2.stats["B"]["mean_dp_off"]) <= P2_OFF_DELTA_MAX_PA, "B off")
    expect("p2.b_on", p2.stats["B"]["mean_dp_on"] >= P2_ON_DELTA_MIN_PA, "B on")
    expect("p2.p_ref", p2.stats["A"]["max_p_pa_error"] <= P2_PA_MATCH_MAX_PA, "A p_ref")
    expect("p2.drift_info", "drift_pa" in p2.stats["A"] and "drift_pa" in p2.stats["B"], "drift")

    for name, auto_text_case, zero_text_case, failed_check in _build_p2_cases():
        candidate = analyze_p2(parse_capture(auto_text_case), parse_capture(zero_text_case))
        expect(f"p2case.{name}.fails", not candidate.ok, "debía fallar")
        expect(f"p2case.{name}.check", _check_ok(candidate, failed_check) is False, f"check {failed_check}")

    # ΔP ON negativo (dirección invertida) debe fallar on_delta.
    inverted = _mutate(zero_text, _p2_inverted)
    inverted_analysis = analyze_p2(parse_capture(auto_text), parse_capture(inverted))
    expect("p2case.inverted.fails", not inverted_analysis.ok, "debía fallar")
    expect("p2case.inverted.check", _check_ok(inverted_analysis, "B.on_delta") is False, "check B.on_delta")

    # P3: barrido sintético 0/5/10/15/20 %.
    p3_text = _build_p3_fixture()
    p3_capture = parse_capture(p3_text)
    expect("p3.fix.steps", [step["fan"] for step in p3_capture.steps] == [0, 5, 10, 15, 20], f"{p3_capture.steps}")
    expect("p3.fix.step_end", p3_capture.step_end, "STEP END")
    expect("p3.fix.zero", len(p3_capture.zero) == 1 and p3_capture.zero[0]["src"] == "sweep", f"{p3_capture.zero}")
    p3 = analyze_p3(p3_capture)
    expect("p3.pass", p3.ok, " | ".join(p3.failures()))
    expect("p3.levels", len(p3.stats.get("levels", [])) == 5, f"{p3.stats.get('levels')}")
    expect("p3.dp20", p3.stats["levels"][4]["mean_dp"] >= 600, f"{p3.stats['levels'][4]['mean_dp']}")
    expect("p3.off0", abs(p3.stats["levels"][0]["mean_dp"]) <= 1.0, "off0")

    # Deriva de 0 %: σ(8 s)>1 pero σ(2 s)≤1 → debe PASS con la ventana de 2 s.
    drift_text = _mutate(p3_text, _p3_level0_drift)
    drift_analysis = analyze_p3(parse_capture(drift_text))
    drift_level0 = drift_analysis.stats["levels"][0]
    expect("p3.drift2s.passes", drift_analysis.ok, " | ".join(drift_analysis.failures()))
    expect("p3.drift2s.sigma8s", drift_level0["sigma_8s"] > 1.0, f"{drift_level0['sigma_8s']:.2f}")
    expect("p3.drift2s.sigma2s", drift_level0["sigma"] <= 1.0, f"{drift_level0['sigma']:.2f}")
    expect("p3.drift2s.drift", abs(drift_analysis.stats["drift0_pa_s"]) > 0.1, f"{drift_analysis.stats['drift0_pa_s']:.2f}")

    for name, mutated, failed_check in _p3_cases():
        candidate = analyze_p3(parse_capture(mutated))
        expect(f"p3case.{name}.fails", not candidate.ok, "debía fallar")
        expect(f"p3case.{name}.check", _check_ok(candidate, failed_check) is False, f"check {failed_check}")

    if failures:
        for failure in failures:
            print(f"FAIL {failure}")
        print(f"_pressure_bench self-test: FAIL ({passed}/{total})")
        return 1

    print(f"_pressure_bench self-test: PASS ({passed}/{total})")
    return 0


# ── CLI ────────────────────────────────────────────────────────────────────


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Banco de presión de succión (BMP280): self-test, captura y análisis."
    )
    parser.add_argument("--self-test", action="store_true", help="valida compensación/parser/asserts P1 y P2")
    parser.add_argument(
        "--capture",
        nargs="?",
        const="",
        default=None,
        metavar="FILE",
        help="sin valor: abre el puerto y captura; con FILE: captura a analizar (P1)",
    )
    parser.add_argument("--analyze", action="store_true", help="analiza capturas y escribe evidencia")
    parser.add_argument("--port", default=DEFAULT_PORT, help=f"puerto serie (defecto: {DEFAULT_PORT})")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD, help=f"baudios (defecto: {DEFAULT_BAUD})")
    parser.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT, help="timeout total en s")
    parser.add_argument("--idle-timeout", type=float, default=DEFAULT_IDLE_TIMEOUT, help="parada por inactividad en s")
    parser.add_argument("--output", default=DEFAULT_OUTPUT, help=f"directorio de evidencia (defecto: {DEFAULT_OUTPUT})")
    parser.add_argument("--capture-name", default="capture.txt", help="nombre del fichero de captura")
    parser.add_argument("--test", choices=["P1", "P2", "P3"], default="P1", help="test a analizar")
    parser.add_argument("--capture-file", help="captura a analizar para P1 (defecto: <output>/capture.txt)")
    parser.add_argument("--capture-auto", help="captura de la pasada A para P2")
    parser.add_argument("--capture-zero", help="captura de la pasada B para P2")
    parser.add_argument("--command", default="tools/bench/P1.sh", help="comando canónico para el manifiesto")
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    capture_mode = args.capture == ""
    capture_arg = args.capture if args.capture not in (None, "") else None
    analyze_mode = bool(args.analyze) or capture_arg is not None or bool(args.capture_auto) or bool(args.capture_zero)
    modes = [args.self_test, capture_mode, analyze_mode]
    if sum(bool(mode) for mode in modes) != 1:
        parser.error("elige exactamente uno: --self-test, --capture o --analyze")

    if args.self_test:
        return run_self_test()

    output = Path(args.output)

    if capture_mode:
        try:
            return capture_serial(
                args.port, args.baud, args.timeout, args.idle_timeout, output, args.capture_name
            )
        except ValueError as error:
            print(f"error: {error}", file=sys.stderr)
            return 2
        except OSError as error:
            print(f"error: {error}", file=sys.stderr)
            return 1

    if args.test == "P3":
        capture_path = Path(capture_arg or args.capture_file or output / "capture.txt")
        if not capture_path.is_file():
            print(f"error: no existe la captura {capture_path}", file=sys.stderr)
            return 2
        analysis = analyze_p3(parse_capture(capture_path.read_text(encoding="utf-8")))
        write_evidence_p3(analysis, capture_path, output, args.command)
        for failure in analysis.failures():
            print(f"FAIL {failure}")
        print(f"{args.test}: {analysis.result}")
        return 0 if analysis.ok else 1

    if args.test == "P2":
        auto_path = Path(args.capture_auto or output / "capture_auto.txt")
        zero_path = Path(args.capture_zero or output / "capture_zero.txt")
        missing = [path for path in (auto_path, zero_path) if not path.is_file()]
        if missing:
            print(f"error: no existe la captura {missing[0]}", file=sys.stderr)
            return 2
        analysis = analyze_p2(
            parse_capture(auto_path.read_text(encoding="utf-8")),
            parse_capture(zero_path.read_text(encoding="utf-8")),
        )
        write_evidence_p2(analysis, auto_path, zero_path, output, args.command)
        for failure in analysis.failures():
            print(f"FAIL {failure}")
        print(f"{args.test}: {analysis.result}")
        return 0 if analysis.ok else 1

    if args.test != "P1":
        print(f"error: el test {args.test} se implementa en su fase", file=sys.stderr)
        return 2

    capture_path = Path(capture_arg or args.capture_file or output / "capture.txt")
    if not capture_path.is_file():
        print(f"error: no existe la captura {capture_path}", file=sys.stderr)
        return 2
    analysis = analyze(parse_capture(capture_path.read_text(encoding="utf-8")), args.test)
    write_evidence_p1(analysis, capture_path, output, args.command)
    for failure in analysis.failures():
        print(f"FAIL {failure}")
    print(f"{args.test}: {analysis.result}")
    return 0 if analysis.ok else 1


if __name__ == "__main__":
    sys.exit(main())

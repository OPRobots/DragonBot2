#!/usr/bin/env python3
"""Curva de succión F3 a partir de la captura del barrido 0–20 %.

Parsea la captura (`BMP STEP`, `BMP ZERO src=sweep`, muestras `BMP t=...`),
descarta los 2 s de rampa de cada nivel, calcula media/σ de ΔP y escribe:

  - suction_curve.csv: level_pct,delta_pa,sigma_pa,mmh2o,g,n
  - suction_curve.png: 4 paneles (ΔP Pa, hPa, mmH2O, g) con barras de error.

Sin dependencias nuevas: reutiliza el parser y el análisis de
`tools/bench/_pressure_bench.py`; matplotlib/numpy ya están instalados.

Uso:
  python3 tools/plot_suction_curve.py --capture evidence/pressure/F3/P3/capture.txt \
      --output-dir evidence/pressure/F3/P3
  python3 tools/plot_suction_curve.py --self-test
"""

from __future__ import annotations

import argparse
import csv
import sys
import tempfile
from pathlib import Path
from typing import Optional, Sequence

TOOL_VERSION = "1.0"
DEFAULT_AREA_CM2 = 37.3296

PROJECT_ROOT = Path(__file__).resolve().parent.parent
BENCH_DIR = Path(__file__).resolve().parent / "bench"
sys.path.insert(0, str(BENCH_DIR))

import _pressure_bench as bench  # noqa: E402


def _levels_from_capture(capture_path: Path, area_cm2: float) -> list:
    text = capture_path.read_text(encoding="utf-8")
    analysis = bench.analyze_p3(bench.parse_capture(text))
    levels = analysis.stats.get("levels", [])
    for level in levels:
        level["g"] = level["mean_dp"] * (area_cm2 * 1e-4) / bench.GRAVITY_M_S2 * 1000.0
    return levels


def write_csv(levels: list, output_dir: Path) -> Path:
    path = output_dir / "suction_curve.csv"
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(["level_pct", "delta_pa", "sigma_pa", "mmh2o", "g", "n"])
        for level in levels:
            writer.writerow(
                [
                    level["fan"],
                    f"{level['mean_dp']:.6f}",
                    f"{level['sigma']:.6f}",
                    f"{level['mmh2o']:.6f}",
                    f"{level['g']:.6f}",
                    level["n"],
                ]
            )
    return path


def write_png(levels: list, output_dir: Path, area_cm2: float = DEFAULT_AREA_CM2) -> Path:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    path = output_dir / "suction_curve.png"
    x = [level["fan"] for level in levels]
    dp = [level["mean_dp"] for level in levels]
    sigma = [level["sigma"] for level in levels]
    g_per_pa = (area_cm2 * 1e-4) / bench.GRAVITY_M_S2 * 1000.0

    fig, axes = plt.subplots(2, 2, figsize=(11, 8), sharex=True)
    panels = (
        (axes[0][0], dp, sigma, "ΔP (Pa)", "tab:blue", "ΔP"),
        (axes[0][1], [value / 100.0 for value in dp], [value / 100.0 for value in sigma], "ΔP (hPa)", "tab:orange", "ΔP"),
        (axes[1][0], [level["mmh2o"] for level in levels], [value / bench.PA_PER_MMH2O for value in sigma], "mmH2O", "tab:green", "mmH2O"),
        (axes[1][1], [level["g"] for level in levels], [value * g_per_pa for value in sigma], "gramos (nominal)", "tab:red", "g"),
    )
    for axis, values, errors, ylabel, color, label in panels:
        axis.errorbar(
            x,
            values,
            yerr=errors,
            marker="o",
            color=color,
            capsize=4,
            label=label,
        )
        axis.set_ylabel(ylabel)
        axis.grid(True, alpha=0.3)
        axis.legend(loc="best")
    for axis in axes[1]:
        axis.set_xlabel("% PWM")
    for axis in axes[0]:
        axis.set_xlabel("% PWM")
    fig.suptitle(
        f"Curva de succión F3 — {TOOL_VERSION} · A={area_cm2:.2f} cm²",
        fontsize=12,
    )
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)
    return path


def run_self_test() -> int:
    total = 0
    passed = 0
    failures = []

    def expect(name: str, condition: bool, detail: str = "") -> None:
        nonlocal total, passed
        total += 1
        if condition:
            passed += 1
        else:
            failures.append(f"{name}: {detail}")

    text = bench._build_p3_fixture()
    with tempfile.TemporaryDirectory() as temp_dir:
        capture_path = Path(temp_dir) / "capture.txt"
        capture_path.write_text(text, encoding="utf-8")
        levels = _levels_from_capture(capture_path, DEFAULT_AREA_CM2)
        expect("levels.count", len(levels) == 5, f"{len(levels)}")
        expect("levels.fans", [level["fan"] for level in levels] == [0, 5, 10, 15, 20], "fans")
        expect("levels.monotonic", all(levels[i + 1]["mean_dp"] >= levels[i]["mean_dp"] for i in range(4)), "monotonic")
        expect("levels.off0", abs(levels[0]["mean_dp"]) <= 2.0, f"{levels[0]['mean_dp']}")
        expect("levels.n", all(level["n"] >= 100 for level in levels), "n")
        csv_path = write_csv(levels, Path(temp_dir))
        png_path = write_png(levels, Path(temp_dir), DEFAULT_AREA_CM2)
        expect("csv.exists", csv_path.is_file() and csv_path.stat().st_size > 0, "csv")
        expect("png.exists", png_path.is_file() and png_path.stat().st_size > 0, "png")
        with csv_path.open(encoding="utf-8") as handle:
            rows = list(csv.reader(handle))
        expect("csv.header", rows[0] == ["level_pct", "delta_pa", "sigma_pa", "mmh2o", "g", "n"], str(rows[0]))
        expect("csv.rows", len(rows) == 6, f"{len(rows)}")

    if failures:
        for failure in failures:
            print(f"FAIL {failure}")
        print(f"plot_suction_curve self-test: FAIL ({passed}/{total})")
        return 1
    print(f"plot_suction_curve self-test: PASS ({passed}/{total})")
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Curva de succión F3 (barrido 0–20 %).")
    parser.add_argument("--capture", help="captura del barrido (BMP STEP + muestras)")
    parser.add_argument(
        "--output-dir",
        default="evidence/pressure/F3/P3",
        help="directorio de salida (defecto: evidence/pressure/F3/P3)",
    )
    parser.add_argument("--area-cm2", type=float, default=DEFAULT_AREA_CM2, help="área nominal en cm²")
    parser.add_argument("--self-test", action="store_true", help="valida parser/cálculo/CSV/PNG con un fixture")
    args = parser.parse_args(argv)

    if args.self_test:
        return run_self_test()
    if not args.capture:
        parser.error("--capture es obligatorio salvo con --self-test")

    capture_path = Path(args.capture)
    if not capture_path.is_file():
        print(f"error: no existe la captura {capture_path}", file=sys.stderr)
        return 2

    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    levels = _levels_from_capture(capture_path, args.area_cm2)
    if not levels:
        print("error: no hay niveles en la captura (sin BMP STEP o sin muestras)", file=sys.stderr)
        return 1

    csv_path = write_csv(levels, output_dir)
    png_path = write_png(levels, output_dir, args.area_cm2)
    print(f"curve: {len(levels)} niveles -> {csv_path} y {png_path}")
    for level in levels:
        print(
            f"  {level['fan']:>2}%: ΔP={level['mean_dp']:.2f} Pa "
            f"σ={level['sigma']:.2f} Pa mmH2O={level['mmh2o']:.2f} g={level['g']:.1f} n={level['n']}"
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())

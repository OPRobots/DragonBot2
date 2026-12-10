#!/usr/bin/env python3
"""Cálculo de la calibración P3-scale (área efectiva con báscula).

No toca hardware ni firmware: lee `g` (o `delta_pa`) del nivel 20 % del CSV de
P3 y calcula:

  m_succ = |m0 - m20|
  A_eff  = A_nom * m_succ / g_presion
  ratio  = A_eff / A_nom
  PASS   si |ratio - 1| <= 0,10

Uso principal (desde tools/bench/P3.sh --scale):
  tools/bench/P3.sh --scale --m0 1200 --m20 843 \
      --csv evidence/pressure/F3/P3/suction_curve.csv --write

También:
  python3 tools/bench/_pressure_scale.py --self-test
"""

from __future__ import annotations

import argparse
import contextlib
import csv
import io
import sys
import tempfile
from datetime import datetime, timezone
from pathlib import Path
from typing import Optional, Sequence

DEFAULT_A_NOM = 38.25
DEFAULT_CSV = "evidence/pressure/F3/P3/suction_curve.csv"
DEFAULT_OUT = "evidence/pressure/F3/P3/scale.txt"
RATIO_TOL = 0.10
GRAVITY = 9.80665


def read_csv_g(csv_path: Path, a_nom: float) -> float:
    """g de presión nominal al 20 %: delta_pa × A_nom (no el g D15 del CSV)."""
    with csv_path.open(encoding="utf-8", newline="") as handle:
        for row in csv.DictReader(handle):
            try:
                level = int(float(row.get("level_pct", "")))
            except (TypeError, ValueError):
                continue
            if level != 20:
                continue
            delta = (row.get("delta_pa") or "").strip()
            if delta:
                return float(delta) * (a_nom * 1e-4) / GRAVITY * 1000.0
    raise ValueError(f"no hay nivel 20 % con delta_pa en {csv_path}")


def calculate(
    m0: Optional[float],
    m20: Optional[float],
    g_pressure: float,
    a_nom: float,
    m_succ: Optional[float] = None,
    method: str = "scale",
) -> dict:
    if g_pressure <= 0:
        raise ValueError("g_presion debe ser > 0")
    if m_succ is not None:
        if m0 is not None or m20 is not None:
            raise ValueError("usa --m-succ o --m0/--m20, no ambos")
        m_succ_g = abs(m_succ)
    else:
        if m0 is None or m20 is None:
            raise ValueError("faltan m0/m20 o m_succ")
        m_succ_g = abs(m0 - m20)
    a_eff = a_nom * m_succ_g / g_pressure
    ratio = a_eff / a_nom if a_nom else float("nan")
    ok = abs(ratio - 1.0) <= RATIO_TOL
    return {
        "m0_g": m0,
        "m20_g": m20,
        "m_succ_g": m_succ_g,
        "g_presion_g": g_pressure,
        "a_nom_cm2": a_nom,
        "a_eff_cm2": a_eff,
        "ratio": ratio,
        "method": method,
        "result": "PASS" if ok else "FAIL",
        "ok": ok,
    }


def render(result: dict, note: str, command: str) -> str:
    date = datetime.now(timezone.utc).isoformat(timespec="seconds")
    lines = [
        "# P3-scale — calibración del área efectiva de la falda",
        f"date={date}",
        f"method={result['method']}",
    ]
    if result["m0_g"] is not None:
        lines.append(f"m0_g={result['m0_g']:.2f}")
        lines.append(f"m20_g={result['m20_g']:.2f}")
    lines.extend(
        [
            f"m_succ_g={result['m_succ_g']:.2f}",
            f"g_presion_g={result['g_presion_g']:.6f}",
            f"a_nom_cm2={result['a_nom_cm2']:.2f}",
            f"a_eff_cm2={result['a_eff_cm2']:.4f}",
            f"ratio={result['ratio']:.6f}",
            f"result={result['result']}",
            f"note={note}",
            f"command={command}",
        ]
    )
    return "\n".join(lines) + "\n"


def print_result(result: dict, source: str) -> None:
    print(f"g_source={source}")
    print(f"method={result['method']}")
    if result["m0_g"] is not None:
        print(f"m0_g={result['m0_g']:.2f}")
        print(f"m20_g={result['m20_g']:.2f}")
    print(f"m_succ_g={result['m_succ_g']:.2f}")
    print(f"g_presion_g={result['g_presion_g']:.6f}")
    print(f"a_nom_cm2={result['a_nom_cm2']:.2f}")
    print(f"a_eff_cm2={result['a_eff_cm2']:.4f}")
    print(f"ratio={result['ratio']:.6f}")
    print(f"result={result['result']}")


def run_self_test() -> int:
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

    good = calculate(1200.0, 843.0, 357.61, 38.25, method="scale")
    expect("pass.result", good["result"] == "PASS", good["result"])
    expect("pass.m_succ", abs(good["m_succ_g"] - 357.0) < 1e-9, good["m_succ_g"])
    expect("pass.a_eff", abs(good["a_eff_cm2"] - 38.1847) < 0.01, good["a_eff_cm2"])

    bad = calculate(1200.0, 700.0, 357.61, 38.25, method="scale")
    expect("fail.result", bad["result"] == "FAIL", bad["result"])
    expect("fail.ratio", abs(bad["ratio"] - 1.0) > RATIO_TOL, bad["ratio"])

    inverted = calculate(843.0, 1200.0, 357.61, 38.25, method="scale")
    expect("abs_sign", abs(inverted["m_succ_g"] - 357.0) < 1e-9, inverted["m_succ_g"])

    pull = calculate(None, None, 357.605254, 38.25, m_succ=349.0, method="pull")
    expect("pull.result", pull["result"] == "PASS", pull["result"])
    expect("pull.m_succ", abs(pull["m_succ_g"] - 349.0) < 1e-9, pull["m_succ_g"])
    expect("pull.a_eff", abs(pull["a_eff_cm2"] - 37.3296) < 0.01, pull["a_eff_cm2"])
    expect("pull.ratio", abs(pull["ratio"] - 0.975936) < 1e-5, pull["ratio"])

    pull_text = render(pull, "test", "test")
    expect("pull.render", "method=pull" in pull_text and "m0_g=" not in pull_text, pull_text)
    mutex_stderr = io.StringIO()
    try:
        with contextlib.redirect_stderr(mutex_stderr):
            main(["--m-succ", "349", "--m0", "1200", "--m20", "843", "--g-pressure", "357.61"])
        mutex_code = 0
    except SystemExit as exc:
        mutex_code = exc.code
    expect("mutex", mutex_code == 2, f"code={mutex_code}")

    with tempfile.TemporaryDirectory() as temp_dir:
        csv_path = Path(temp_dir) / "curve.csv"
        csv_path.write_text(
            "level_pct,delta_pa,sigma_pa,mmh2o,g,n\n20,916.84,23.50,93.49,357.61,156\n",
            encoding="utf-8",
        )
        g_value = read_csv_g(csv_path, 38.25)
        expect("csv.g", abs(g_value - 357.6056) < 0.001, g_value)
        out_path = Path(temp_dir) / "scale.txt"
        text = render(good, "test", "test")
        out_path.write_text(text, encoding="utf-8")
        lines = out_path.read_text(encoding="utf-8").splitlines()
        expect("write.result", "result=PASS" in lines, text)
        expect("write.a_eff", any(line.startswith("a_eff_cm2=38.18") for line in lines), text)

    if failures:
        for failure in failures:
            print(f"FAIL {failure}")
        print(f"scale self-test: FAIL ({passed}/{total})")
        return 1
    print(f"scale self-test: PASS ({passed}/{total})")
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Cálculo P3-scale (área efectiva con báscula).")
    parser.add_argument("--self-test", action="store_true", help="casos sintéticos PASS/FAIL y CSV")
    parser.add_argument("--m0", type=float, help="masa con fan 0 %% (g)")
    parser.add_argument("--m20", type=float, help="masa con fan 20 %% (g)")
    parser.add_argument("--m-succ", type=float, help="succión directa (g); alternativa a --m0/--m20")
    parser.add_argument("--method", choices=["pull", "scale"], help="método real: pull o scale")
    parser.add_argument("--g-pressure", type=float, help="g de presión al 20 %% (si no se lee del CSV)")
    parser.add_argument("--csv", default=DEFAULT_CSV, help=f"CSV de P3 (defecto: {DEFAULT_CSV})")
    parser.add_argument("--a-nom", type=float, default=DEFAULT_A_NOM, help="área nominal cm²")
    parser.add_argument("--write", action="store_true", help="escribe scale.txt")
    parser.add_argument("--out", default=DEFAULT_OUT, help=f"salida scale.txt (defecto: {DEFAULT_OUT})")
    args = parser.parse_args(argv)

    if args.self_test:
        return run_self_test()

    has_pull = args.m_succ is not None
    has_scale = args.m0 is not None or args.m20 is not None
    if has_pull == has_scale:
        parser.error("usa --m-succ o --m0/--m20 (mutuamente excluyentes), no ambos ni ninguno")
    if has_scale and (args.m0 is None or args.m20 is None):
        parser.error("--m0 y --m20 deben ir juntos")
    method = args.method or ("pull" if has_pull else "scale")
    if has_pull and method != "pull":
        parser.error("--m-succ requiere --method pull")
    if has_scale and method != "scale":
        parser.error("--m0/--m20 requieren --method scale")

    try:
        if args.g_pressure is not None:
            g_pressure = args.g_pressure
            source = "--g-pressure"
        else:
            g_pressure = read_csv_g(Path(args.csv), args.a_nom)
            source = str(args.csv)
    except (OSError, ValueError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 2

    try:
        result = calculate(
            args.m0,
            args.m20,
            g_pressure,
            args.a_nom,
            m_succ=args.m_succ,
            method=method,
        )
    except ValueError as error:
        print(f"error: {error}", file=sys.stderr)
        return 2

    if has_pull:
        command = (
            f"tools/bench/P3.sh --scale --m-succ {args.m_succ:g} --method pull "
            f"--csv {args.csv} --a-nom {args.a_nom:g}"
        )
        note = (
            "fuerza de despegue/pico con dinamómetro; no incluye el peso del robot; "
            "ventilador ≤20 %"
        )
    else:
        command = (
            f"tools/bench/P3.sh --scale --m0 {args.m0:g} --m20 {args.m20:g} "
            f"--method scale --csv {args.csv} --a-nom {args.a_nom:g}"
        )
        note = (
            "signo de la báscula tomado en valor absoluto (m_succ=|m0-m20|); "
            "ventilador ≤20 %"
        )
    if args.write:
        command += " --write"
    print_result(result, source)
    if args.write:
        out_path = Path(args.out)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(render(result, note, command), encoding="utf-8")
        print(f"scale: {out_path}")
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())

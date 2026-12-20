#!/usr/bin/env python3
"""Test host de selección de índice tras cruce con bias del EKF (F2-A).

Compila `src/sensors.c` + `src/odometry.c` reales en host con los stubs de
`tools/host_crossing/` y comprueba que la decisión izquierda/derecha de
`line_sensors_update_position()` usa `odometry_get_gyro_rate_corrected()`
(raw - X[S_BG]) y no el giro crudo. También compila la versión baseline
(26edea9) de `sensors.c` para demostrar que el caso con bias invierte el
hemisferio sin el fix de consumidores.

Uso: python3 tools/crossing_bias_test.py [--output FILE] [--baseline-ref REF]
"""
from __future__ import annotations

import argparse
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
HOST = ROOT / "tools" / "host_crossing"


def compile_binary(build: Path, name: str, sensors_src: Path) -> Path:
    obj_dir = build / name
    obj_dir.mkdir(parents=True, exist_ok=True)
    common = [
        "cc", "-std=c11", "-O2", "-I", str(HOST), "-I", str(ROOT / "include")
    ]
    commands = [
        common + ["-Dstatic=", "-c", str(sensors_src), "-o", str(obj_dir / "sensors.o")],
        common + ["-Dstatic=", "-c", str(ROOT / "src" / "odometry.c"), "-o", str(obj_dir / "odometry.o")],
        common + ["-c", str(HOST / "main.c"), "-o", str(obj_dir / "main.o")],
        [
            "cc", str(obj_dir / "main.o"), str(obj_dir / "sensors.o"),
            str(obj_dir / "odometry.o"), "-lm", "-o", str(obj_dir / "crossing"),
        ],
    ]
    for command in commands:
        result = subprocess.run(command, capture_output=True, text=True)
        if result.returncode != 0:
            raise SystemExit(
                "fallo compilando crossing_bias_test:\n"
                + "$ " + " ".join(command) + "\n"
                + result.stdout + result.stderr
            )
    return obj_dir / "crossing"


def run_binary(binary: Path) -> dict[str, dict[str, str]]:
    result = subprocess.run([str(binary)], capture_output=True, text=True)
    if result.returncode != 0:
        raise SystemExit(f"el harness salió {result.returncode}:\n{result.stderr}")
    cases: dict[str, dict[str, str]] = {}
    for line in result.stdout.splitlines():
        row = dict(item.split("=", 1) for item in line.split() if "=" in item)
        if "case" in row:
            cases[row["case"]] = row
    return cases


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, help="guarda la salida literal")
    parser.add_argument("--baseline-ref", default="26edea9")
    args = parser.parse_args()

    prefix = subprocess.check_output(
        ["git", "rev-parse", "--show-prefix"], cwd=ROOT, text=True
    ).strip()
    baseline_sensors = subprocess.check_output(
        ["git", "show", f"{args.baseline_ref}:{prefix}src/sensors.c"],
        cwd=ROOT, text=True,
    )

    lines: list[str] = []
    checks = 0

    def check(label: str, condition: bool, detail: str) -> None:
        nonlocal checks
        checks += 1
        lines.append(f"check {label}: {'PASS' if condition else 'FAIL'} ({detail})")
        if not condition:
            raise SystemExit("\n".join(lines))

    with tempfile.TemporaryDirectory(prefix="crossing-bias-") as folder:
        build = Path(folder)
        baseline_path = build / "sensors_baseline.c"
        baseline_path.write_text('#include "lsm6dsr.h"\n' + baseline_sensors, encoding="utf-8")
        fixed = compile_binary(build, "fixed", ROOT / "src" / "sensors.c")
        baseline = compile_binary(build, "baseline", baseline_path)
        fixed_cases = run_binary(fixed)
        baseline_cases = run_binary(baseline)

        lines.append(
            "# crossing_bias host: sensors.c real + odometry.c (X[S_BG]=bias, "
            "raw=lsm6dsr_get_gyro_z_radps) con sensores activos 7 (izq) y 17 (der)"
        )
        for name, row in fixed_cases.items():
            lines.append(
                f"fixed {name}: bias={row['bias']} raw={row['raw']} "
                f"corrected={row['corrected']} ref={row['ref']} pos={row['pos']}"
            )
        for name, row in baseline_cases.items():
            lines.append(
                f"baseline {name}: bias={row['bias']} raw={row['raw']} "
                f"corrected={row['corrected']} ref={row['ref']} pos={row['pos']}"
            )

        # raw=+0.05, bias=+0.0947 => corregido=-0.0447 (izquierda) => ref=6.
        row = fixed_cases["bias_flips_sign"]
        check(
            "fixed.bias_flips_sign.left",
            abs(float(row["corrected"]) + 0.04470) < 1e-4
            and int(row["ref"]) == 6
            and int(row["crossing"]) == 0,
            row,
        )
        # Sin bias el mismo raw es positivo => derecha => ref=16.
        row = fixed_cases["no_bias_right"]
        check(
            "fixed.no_bias_right.right",
            abs(float(row["corrected"]) - 0.05000) < 1e-4 and int(row["ref"]) == 16,
            row,
        )
        # Con bias pero raw mayor que el bias => corregido positivo => derecha.
        row = fixed_cases["bias_but_right"]
        check(
            "fixed.bias_but_right.right",
            abs(float(row["corrected"]) - 0.02530) < 1e-4 and int(row["ref"]) == 16,
            row,
        )
        row = fixed_cases["negative_corrected"]
        check(
            "fixed.negative_corrected.left",
            abs(float(row["corrected"]) + 0.07000) < 1e-4 and int(row["ref"]) == 6,
            row,
        )
        # Baseline usa el crudo: con bias +0.0947 y raw +0.05 elige derecha.
        row = baseline_cases["bias_flips_sign"]
        check(
            "baseline.raw_sign_bug_same_case",
            int(row["ref"]) == 16,
            row,
        )
        # En los casos sin inversión de signo baseline y fixed coinciden.
        row = baseline_cases["no_bias_right"]
        check("baseline.no_bias_right.same", int(row["ref"]) == 16, row)

    lines.append(f"crossing_bias_host: PASS ({checks}/{checks})")
    text = "\n".join(lines) + "\n"
    sys.stdout.write(text)
    if args.output is not None:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text, encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

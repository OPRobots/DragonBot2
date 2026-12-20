#!/usr/bin/env python3
"""Checks host deterministas de D21: API `odometry_set_pose` + frame/offset.

1. Compila `src/odometry.c` real con los stubs de `tools/host_ekf/` y ejecuta
   `tools/host_pose/pose_test.c` (pose exacta, bias/covarianza/filtros
   preservados, `odometry_reset()` generico intacto, secuencia reset+set_pose).
2. Compila `src/robotracer_map.c`/`src/utils.c` reales y ejecuta
   `tools/host_pose/rtmap_test.c` (primera muestra RTMAP en x=-47 mm y deltas
   posteriores sin duplicar offset).
3. Verifica en `src/robotracer.c` que `robotracer_start_map()` llama
   `odometry_reset()` seguido de `odometry_set_pose(-47,0,0)` antes de
   `rt_map_begin()`/`rt_map_add_sample()`, y que `# map,begin` declara
   `frame=start_mark`, `start_x_mm=-47.00`, `start_y_mm=0.00`,
   `start_theta_deg=0.00`.

Sin robot, sin EEPROM, sin tocar calibracion/geometria/Q/R/control/mapa.
"""
from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
HOST_EKF = ROOT / "tools" / "host_ekf"
HOST_POSE = ROOT / "tools" / "host_pose"


def run(cmd: list[str], cwd: Path | None = None) -> subprocess.CompletedProcess[str]:
    return subprocess.run(cmd, cwd=cwd, capture_output=True, text=True)


def compile_and_run(name: str, build: Path, sources: list[Path], harness: Path, include_dirs: list[Path]) -> tuple[bool, str]:
    cc = os.environ.get("CC", "cc")
    obj_dir = build / name
    obj_dir.mkdir(parents=True, exist_ok=True)
    common = [cc, "-std=c11", "-O2"]
    for include in include_dirs:
        common += ["-I", str(include)]
    objs: list[Path] = []
    outputs: list[str] = []
    for index, source in enumerate(sources):
        obj = obj_dir / f"src{index}.o"
        cmd = [*common, "-Dstatic=", "-c", str(source), "-o", str(obj)]
        result = run(cmd)
        if result.returncode != 0:
            return False, f"compile {source} rc={result.returncode}\n{result.stdout}{result.stderr}"
        objs.append(obj)
    harness_obj = obj_dir / "harness.o"
    result = run([*common, "-c", str(harness), "-o", str(harness_obj)])
    if result.returncode != 0:
        return False, f"compile {harness} rc={result.returncode}\n{result.stdout}{result.stderr}"
    objs.append(harness_obj)
    executable = obj_dir / "test"
    link = [cc, *[str(obj) for obj in objs], "-lm", "-o", str(executable)]
    result = run(link)
    if result.returncode != 0:
        return False, f"link {name} rc={result.returncode}\n{result.stdout}{result.stderr}"
    result = run([str(executable)])
    outputs.append(f"$ {executable}")
    outputs.append(result.stdout.rstrip())
    if result.stderr:
        outputs.append(result.stderr.rstrip())
    return result.returncode == 0, "\n".join(outputs)


def source_checks() -> tuple[bool, list[str]]:
    text = (ROOT / "src" / "robotracer.c").read_text(encoding="utf-8")
    lines: list[str] = []
    ok = True

    match = re.search(
        r"static void robotracer_start_map\(void\)\s*\{(.*?)\n\}",
        text,
        re.DOTALL,
    )
    body = match.group(1) if match else ""
    reset_pos = body.find("odometry_reset()")
    pose_call = "odometry_set_pose(ROBOTRACER_START_X_MM, ROBOTRACER_START_Y_MM, ROBOTRACER_START_THETA_RAD)"
    pose_pos = body.find(pose_call)
    begin_pos = body.find("rt_map_begin()")
    sample_pos = body.find("rt_map_add_sample(")
    order_ok = (
        reset_pos >= 0
        and pose_pos > reset_pos
        and begin_pos > pose_pos
        and sample_pos > begin_pos
    )
    lines.append(
        f"check robotracer.start_map_order: {'PASS' if order_ok else 'FAIL'} "
        f"(reset={reset_pos}, set_pose={pose_pos}, begin={begin_pos}, add_sample={sample_pos})"
    )
    ok = ok and order_ok

    macro_ok = all(
        macro in text
        for macro in (
            "#define ROBOTRACER_START_X_MM (-47.0f)",
            "#define ROBOTRACER_START_Y_MM (0.0f)",
            "#define ROBOTRACER_START_THETA_RAD (0.0f)",
        )
    )
    lines.append(
        f"check robotracer.start_pose_constants: {'PASS' if macro_ok else 'FAIL'} "
        "(x=-47 mm, y=0, theta=0)"
    )
    ok = ok and macro_ok

    meta_match = re.search(
        r"void robotracer_print_lap_metadata\(void\)\s*\{(.*?)\n\}",
        text,
        re.DOTALL,
    )
    meta_body = meta_match.group(1) if meta_match else ""
    meta_ok = all(
        token in meta_body
        for token in (
            "frame=start_mark",
            "start_x_mm=%.2f",
            "start_y_mm=%.2f",
            "start_theta_deg=%.2f",
            "ROBOTRACER_START_X_MM",
            "ROBOTRACER_START_Y_MM",
            "ROBOTRACER_START_THETA_RAD",
        )
    )
    lines.append(
        f"check robotracer.metadata_frame: {'PASS' if meta_ok else 'FAIL'} "
        "(# map,begin frame=start_mark/start_x_mm=-47/start_y_mm=0/start_theta_deg=0)"
    )
    ok = ok and meta_ok

    # Callers genericos de odometry_reset() siguen intactos (no se sustituyen).
    generic_callers = {
        "src/linefollower.c": "odometry_reset();",
        "src/dragrace.c": "odometry_reset();",
        "src/control.c": "odometry_reset();",
    }
    for rel, token in generic_callers.items():
        present = token in (ROOT / rel).read_text(encoding="utf-8")
        lines.append(
            f"check generic_reset.{Path(rel).stem}: {'PASS' if present else 'FAIL'} ({token})"
        )
        ok = ok and present

    # Solo robotracer_start_map usa odometry_set_pose; los dos reset() reales
    # (robotracer_start y robotracer_start_map) siguen presentes.
    pose_usages = re.findall(r"^\s*odometry_set_pose\s*\(", text, re.M)
    reset_calls = re.findall(r"^\s*odometry_reset\s*\(\s*\)\s*;", text, re.M)
    only_one = len(pose_usages) == 1 and len(reset_calls) == 2
    lines.append(
        f"check robotracer.call_sites: {'PASS' if only_one else 'FAIL'} "
        f"(set_pose={len(pose_usages)}, reset={len(reset_calls)})"
    )
    ok = ok and only_one

    return ok, lines


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args(argv)

    lines: list[str] = []
    failures = 0

    with tempfile.TemporaryDirectory(prefix="odometry-pose-") as folder:
        build = Path(folder)
        ok_pose, out_pose = compile_and_run(
            "pose",
            build,
            [ROOT / "src" / "odometry.c"],
            HOST_POSE / "pose_test.c",
            [HOST_EKF, ROOT / "include"],
        )
        lines.append(out_pose)
        if not ok_pose:
            failures += 1
        # `robotracer_map.h` incluye "config.h" con comillas desde include/;
        # se copian cabecera/fuente a un directorio temporal con el stub host
        # para que prevalezca el config.h de host y no el de fabrica.
        rtmap_src = build / "rtmap_src"
        rtmap_src.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(HOST_EKF / "config.h", rtmap_src / "config.h")
        with (rtmap_src / "config.h").open("a", encoding="utf-8") as handle:
            handle.write("\n#include <stdio.h>\n")
        shutil.copyfile(
            ROOT / "include" / "robotracer_map.h", rtmap_src / "robotracer_map.h"
        )
        shutil.copyfile(
            ROOT / "src" / "robotracer_map.c", rtmap_src / "robotracer_map.c"
        )
        ok_rtmap, out_rtmap = compile_and_run(
            "rtmap",
            build,
            [rtmap_src / "robotracer_map.c", ROOT / "src" / "utils.c"],
            HOST_POSE / "rtmap_test.c",
            [rtmap_src, HOST_POSE, HOST_EKF, ROOT / "include"],
        )
        lines.append(out_rtmap)
        if not ok_rtmap:
            failures += 1

    ok_src, src_lines = source_checks()
    lines.extend(src_lines)
    if not ok_src:
        failures += 1

    lines.append(
        "odometry_pose_test: "
        + ("PASS" if failures == 0 else f"FAIL ({failures})")
    )
    text = "\n".join(lines) + "\n"
    if args.output is not None:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text, encoding="utf-8")
    print(text, end="")
    return 0 if failures == 0 else 1


if __name__ == "__main__":
    sys.exit(main())

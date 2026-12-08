#!/usr/bin/env python3
"""Configuracion de pista (D6/D12): activa vs legada, sin `DEFAULT_SVG` fijo.

- **Pista activa (D6):** `robotracer-track-exotic-team.svg`. Es la que usan los
  scripts nuevos por defecto (`ROBOTRACER_TRACK_SVG` o `--svg`).
- **Pista legada (D6):** `robotracer-track-opr.svg` (antes `robotracer-track.svg`,
  la de lona de la evidencia F3/S5). Se conserva; el nombre viejo queda como
  enlace para que la evidencia historica siga resolviendo.
- **Perfil (D12):** el importador detecta `opr` (`Sketch_w…`) o `exotic`
  (`MODELSKETCH_VISIBLE`/`path54`); no se heredan 26 marcas ni la secuencia.

Uso:
    python3 tools/track_config.py --self-test
    python3 tools/track_config.py                 # imprime la pista activa
    python3 tools/track_config.py --svg <ruta>    # resuelve una ruta explicita
    python3 tools/track_config.py --json

Este instrumento no toca firmware ni el SVG: solo resuelve rutas y perfiles.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path
from typing import Optional

ROOT = Path(__file__).resolve().parents[1]
TRACK_DIR = ROOT / ".work" / "features" / "track_overlays" / "tracks"
ACTIVE_SVG = TRACK_DIR / "robotracer-track-exotic-team.svg"
LEGACY_SVG = TRACK_DIR / "robotracer-track-opr.svg"
ALIAS_SVG = TRACK_DIR / "robotracer-track.svg"
ENV_VAR = "ROBOTRACER_TRACK_SVG"

PROFILE_OPR = "opr"
PROFILE_EXOTIC = "exotic"
PROFILE_UNKNOWN = "unknown"


def resolve_default() -> Path:
    """Pista por defecto: `ROBOTRACER_TRACK_SVG` si existe, si no la activa."""
    override = os.environ.get(ENV_VAR)
    if override:
        return Path(override)
    return ACTIVE_SVG


def resolve(svg: Optional[Path] = None) -> Path:
    """Explicito > entorno > activa (D6)."""
    if svg is not None:
        return Path(svg)
    return resolve_default()


# Valor de importacion (el entorno se lee al cargar el modulo). Usar
# `resolve_default()` si se necesita releer `ROBOTRACER_TRACK_SVG` en caliente.
DEFAULT_SVG = resolve_default()


def _read(svg_path: Path) -> str:
    return Path(svg_path).read_text(encoding="utf-8", errors="replace")


def profile(svg_path: Path) -> str:
    """`opr` si es la pista de lona; `exotic` si es la nueva; si no, `unknown`."""
    text = _read(svg_path)
    if "Sketch_w0001" in text:
        return PROFILE_OPR
    if 'id="path54"' in text and "MODELSKETCH_VISIBLE" in text:
        return PROFILE_EXOTIC
    return PROFILE_UNKNOWN


def describe(svg_path: Optional[Path] = None) -> dict:
    path = resolve(svg_path)
    return {
        "path": str(path),
        "exists": path.exists(),
        "profile": profile(path) if path.exists() else PROFILE_UNKNOWN,
        "active": path.resolve() == ACTIVE_SVG.resolve() if path.exists() else False,
        "legacy": path.resolve() == LEGACY_SVG.resolve() if path.exists() else False,
        "env_var": ENV_VAR,
    }


def _selftest() -> int:
    cases = 0
    failures: list[str] = []

    def check(name: str, condition: bool, detail: str = "") -> None:
        nonlocal cases
        cases += 1
        if not condition:
            failures.append(f"{name}: {detail}")

    check("active.exists", ACTIVE_SVG.exists(), str(ACTIVE_SVG))
    check("legacy.exists", LEGACY_SVG.exists(), str(LEGACY_SVG))
    if ACTIVE_SVG.exists() and LEGACY_SVG.exists():
        check("active.profile", profile(ACTIVE_SVG) == PROFILE_EXOTIC, profile(ACTIVE_SVG))
        check("legacy.profile", profile(LEGACY_SVG) == PROFILE_OPR, profile(LEGACY_SVG))
        check(
            "legacy.not_exotic",
            profile(LEGACY_SVG) != PROFILE_EXOTIC,
            profile(LEGACY_SVG),
        )
        if ALIAS_SVG.exists():
            check(
                "alias.resolves_legacy",
                ALIAS_SVG.read_text(encoding="utf-8", errors="replace")
                == LEGACY_SVG.read_text(encoding="utf-8", errors="replace"),
                str(ALIAS_SVG),
            )

    # Resolucion explicita y por entorno (sin tocar el entorno global al salir).
    explicit = resolve(LEGACY_SVG)
    check("resolve.explicit", explicit == LEGACY_SVG, str(explicit))
    previous = os.environ.get(ENV_VAR)
    try:
        os.environ[ENV_VAR] = str(LEGACY_SVG)
        check("resolve.env", resolve_default() == LEGACY_SVG, str(resolve_default()))
    finally:
        if previous is None:
            os.environ.pop(ENV_VAR, None)
        else:
            os.environ[ENV_VAR] = previous
    check("resolve.default_active", resolve_default() == ACTIVE_SVG, str(resolve_default()))

    if failures:
        print(f"track_config self-test: FAIL ({cases - len(failures)}/{cases})")
        for failure in failures:
            print(f"  - {failure}")
        return 1
    print(f"track_config self-test: PASS ({cases}/{cases})")
    return 0


def _parse_args(argv: Optional[list[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Resuelve pista activa/legada (D6/D12).")
    parser.add_argument("--svg", type=Path, help="ruta explicita (tiene prioridad)")
    parser.add_argument("--json", action="store_true", help="salida JSON")
    parser.add_argument("--self-test", action="store_true", help="self-test de resolucion")
    return parser.parse_args(argv)


def main(argv: Optional[list[str]] = None) -> int:
    args = _parse_args(argv)
    if args.self_test:
        return _selftest()
    info = describe(args.svg)
    if args.json:
        print(json.dumps(info, indent=2, sort_keys=True))
    else:
        print(info["path"])
        print(f"perfil={info['profile']} activa={info['active']} legada={info['legacy']}")
    if not info["exists"]:
        print(f"track_config: no existe {info['path']}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())

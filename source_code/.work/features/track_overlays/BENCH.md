# BENCH — Overlays SVG de odometría sobre las pistas

> Rama: `feat/track-overlays` · Base: `main@5b2d9b20ec31` · F1d desde `93a1ceb` · Actualizado: 2026-12-08
> Tarjeta de pruebas vigentes: una fila por prueba y un comando por fila.
> El resultado vive en el `MANIFEST.md` de cada prueba, no aquí.
> La evidencia se guarda en `source_code/evidence/overlays/`, no en
> `.work/features/track_overlays/evidence/`.

## Host / offline

### F1d — cerrada (review pass `f0596d1`)

| ID | Criterio | Comando | Esperado | Evidencia | Estado |
|---|---|---|---|---|---|
| G9 | Self-test F1d | `python3 tools/robotracer_overlay.py --self-test` | `PASS`; CALIDAD 4 filas, caso PASS, mixto y sin opacidad | [host](../../../evidence/overlays/F1d/host.txt) | pass |
| G10 | Host suite | `tools/verify_overlays.sh host evidence/overlays/F1d` | `VERIFY: PASS (host)` | [host](../../../evidence/overlays/F1d/host.txt) | pass |
| G11 | E2E fixture, ambas pistas | `tools/verify_overlays.sh e2e evidence/overlays/F1d evidence/overlays/F1d/G11` | 2 `.txt` + 2 overlay; `--plot` temporal; `VERIFY: PASS (e2e)` | [e2e](../../../evidence/overlays/F1d/e2e.txt) | pass |
| G12 | Gate del proyecto | `./tools/gate.sh` | `SUCCESS` | [gate](../../../evidence/overlays/F1d/gate.txt) | pass |

El [`MANIFEST.md`](../../../evidence/overlays/F1d/MANIFEST.md) de F1d recoge
G9–G12; `pass` en la review F1d (`f0596d1`). Incluye los ajustes de layout,
legibilidad y anti-solape (`b13f2cd`, `9d63749`, `6e25879`). F2 pendiente.

### F1c — cerrada (review pass `d20ebbc`; docs `93a1ceb`)

G5–G8 en el [`MANIFEST.md`](../../../evidence/overlays/F1c/MANIFEST.md) de F1c:
[`host.txt`](../../../evidence/overlays/F1c/host.txt),
[`e2e.txt`](../../../evidence/overlays/F1c/e2e.txt) + `G7/` y
[`gate.txt`](../../../evidence/overlays/F1c/gate.txt). F1/F1b quedan en
`HISTORY.md` y `source_code/evidence/overlays/F1/`, `F1b/`; no se revalidan con HEAD.

`tools/verify_overlays.sh host` ejecuta, en este orden:

```bash
python3 tools/robotracer_overlay.py --self-test
python3 tools/track_config.py --self-test
python3 tools/track_import.py --self-test
python3 tools/reconstruct_track_line.py --self-test
python3 tools/plot_odometry_track.py --self-test
python3 tools/compare_track_svg.py --self-test
python3 tools/analyze_robotracer_map.py --self-test
python3 tools/parse_odometry_log.py tools/fixtures/overlay_stream.txt --no-plot
```

## Bench

| ID | Criterio | Comando | Esperado | Evidencia | Estado |
|---|---|---|---|---|---|
| S1 | Una vuelta real en la pista OPR | no aplica (waived) | no aplica (waived) | [README](../../../evidence/overlays/README.md) | waived (usuario, 2026-12-08) |
| S2 | Una vuelta real en la pista exotic | no aplica (waived) | no aplica (waived) | [README](../../../evidence/overlays/README.md) | waived (usuario, 2026-12-08) |

**Waiver F2 (usuario, 2026-12-08):** no se ejecutan S1/S2 ni se crean scripts
`tools/bench`. Motivo: captura/filtro/nombres no han cambiado desde F1 y la
captura real existente `exotic-20261208-020559.txt` (1043 filas) ya se validó
offline con el layout F1d (`--verify-artifacts` PASS). No hay nueva puesta en
pista: «si funciona con los txt de capturas anteriores tiene que funcionar con
las nuevas si no cambiamos nada de código».
Captura de apoyo: `exotic-20261208-020559.txt`, SHA256
`448e5c86059986a6d5fda0ba6a9d95bcbda7e995dbc08fb7b69a0ae3cc0bdd27`,
1045 líneas / 48551 bytes (1043 filas de odometría). Se **descarta del checkout**
por decisión del usuario; no se versiona.

## Procedimiento

### Host / offline — F1d

1. `tools/verify_overlays.sh all evidence/overlays/F1d evidence/overlays/F1d/G11`
   escribe `host.txt`, `e2e.txt` y los artefactos de G11; no toca F1/F1b/F1c.
2. `./tools/gate.sh | tee evidence/overlays/F1d/gate.txt` (cwd = `source_code`).
3. Rellenar `MANIFEST.md` con G9–G12 y `Test | Comando | Commit | MD5 |
   Resultado | Ficheros`; es manual, `workspace.py evidence` no cubre
   `source_code/evidence/` (DESIGN §10).
4. Revisar en cada overlay: `data-width <= 1000`, `data-height >= data-width`,
   secciones `TRAZAS`/`MÉTRICAS`/`CALIDAD`, 3 muestras (color real, discontinua,
   blanca atenuada), 4 filas de CALIDAD con tick/X, `data-d33` coherente con los
   ticks y `<style id="f43e-track-opacity">` con `opacity: 0.55`.
5. Confirmar que el fondo, su orden y las 2 polylines de `f43e-overlay` siguen
   intactos, y que el `-plot.svg` temporal mantiene 3 polylines y START/END.

### S1 / S2 — no aplica (waived, 2026-12-08)

S1/S2 no se ejecutan: waiver del usuario. No se crean `tools/bench/S1.sh` ni
`S2.sh`; la captura de apoyo está anotada arriba (SHA256/líneas/bytes) y se
descarta del checkout. No hay procedimiento de pista asociado.

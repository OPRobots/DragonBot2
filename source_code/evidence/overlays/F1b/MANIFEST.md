# MANIFEST — track_overlays F1b (panel y fondo del overlay)

> Evidencia de `feat/track-overlays` para F1b. `workspace.py evidence` no cubre
> `source_code/evidence/`, así que este manifiesto es manual.
> Captura sintética (`tools/fixtures/overlay_stream.txt`): valida el pipeline,
> no la fidelidad de una vuelta real (F2).

| Test | Comando | Commit | MD5 | Resultado | Ficheros |
|---|---|---|---|---|---|
| G1 | `python3 tools/robotracer_overlay.py --self-test` | `429f2bc` | `3f3ef3263445bfce87b4eb09779a98b7` | `robotracer_overlay self-test: PASS (40/40)` | `host.txt` |
| G2 | `tools/verify_overlays.sh host evidence/overlays/F1b` | `429f2bc` | `3f3ef3263445bfce87b4eb09779a98b7` | `VERIFY: PASS (host)`; 7 self-tests + parser; `plot_odometry_track` 50/50 | `host.txt` |
| G3 | `tools/verify_overlays.sh e2e evidence/overlays/F1b evidence/overlays/F1b/G3` | `429f2bc` | `5f6a0f0db4219f321efb5bf458bff041` | `VERIFY: PASS (e2e)`; 2 `.txt` + 4 `.svg`; `--verify-artifacts --min-rows 100` PASS (22 checks) en ambas pistas | `e2e.txt`, `G3/` |
| G4 | `./tools/gate.sh -t clean && ./tools/gate.sh` | `429f2bc` | `1f962209dbb9d667d315fb3891a3ff50` | `SUCCESS`; RAM 7220 B / Flash 58792 B; 2 warnings preexistentes de `main` | `gate.txt` |

## Artefactos G3 (fixture)

| Pista | `.txt` | `-overlay.svg` | `-plot.svg` |
|---|---|---|---|
| exotic (defecto) | `G3/exotic-20261208-011609.txt` | `G3/exotic-20261208-011609-overlay.svg` | `G3/exotic-20261208-011609-plot.svg` |
| opr (`--track opr`) | `G3/opr-20261208-011611.txt` | `G3/opr-20261208-011611-overlay.svg` | `G3/opr-20261208-011611-plot.svg` |

## Checks nuevos de `--verify-artifacts`

- `overlay.panel`, `overlay.panel_right`, `overlay.panel_margin`: grupo
  `f43e-panel` único, `data-x` a la derecha del `data-viewbox` original y
  `>= max(x1, max x de las 2 polylines) + 120 - 0.2`.
- `overlay.panel_key`: panel sin `<polyline>`, con `<line stroke-dasharray>` y
  textos "solida"/"discontinua".
- `overlay.background`, `overlay.background_covers`, `overlay.background_color`,
  `overlay.background_first`: un `rect.overlay-background` que cubre el `viewBox`
  final, con el color del primer `<rect>` de la pista (`#000000`) e insertado
  antes de `f43e-overlay`.
- Se conservan `overlay.group/base_svg/polylines` y `plot.*` (3 polylines,
  START/END). El plot no cambia.

## Notas

- `tools/verify_overlays.sh [host|e2e|all] [EVIDENCIA [ARTEFACTOS]]` reescribe
  `host.txt`, `e2e.txt` y `G3/`; esta tabla es un **snapshot** y sus MD5 hay que
  refrescarlos tras cada regeneración (ver `evidence/overlays/README.md`).
- MD5 de G1/G2 = `md5sum evidence/overlays/F1b/host.txt`.
- MD5 de G3 = `cat evidence/overlays/F1b/G3/* | md5sum`.
- MD5 de G4 = `md5sum evidence/overlays/F1b/gate.txt`.
- Los warnings del gate son de `main`; F1b no toca firmware.
- La evidencia F1 (`evidence/overlays/F1/`) no se ha regenerado ni tocado.

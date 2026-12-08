# MANIFEST — track_overlays F1d (calidad, trazas y panel)

> Evidencia de `feat/track-overlays` para F1d. `workspace.py evidence` no cubre
> `source_code/evidence/`, así que este manifiesto es manual.
> Captura sintética (`tools/fixtures/overlay_stream.txt`): valida el pipeline,
> no la fidelidad de una vuelta real (F2).

| Test | Comando | Commit | MD5 | Resultado | Ficheros |
|---|---|---|---|---|---|
| G9 | `python3 tools/robotracer_overlay.py --self-test` | `6e25879` | `3c66e1870178d5de8a56ecbde237a664` | `robotracer_overlay self-test: PASS (74/74)`; CALIDAD todo PASS, mixto, sin opacidad y opacidad 0.9 | `host.txt` |
| G10 | `tools/verify_overlays.sh host evidence/overlays/F1d` | `6e25879` | `3c66e1870178d5de8a56ecbde237a664` | `VERIFY: PASS (host)`; 7 self-tests + parser; `plot_odometry_track` 79/79 | `host.txt` |
| G11 | `tools/verify_overlays.sh e2e evidence/overlays/F1d evidence/overlays/F1d/G11` | `6e25879` | `e0cb0cbd922e42042adfb3ee56d68a94` | `VERIFY: PASS (e2e)`; 2 `.txt` + 2 overlay; verify sin plot 25 checks; `--plot` temporal 29 checks | `e2e.txt`, `G11/` |
| G12 | `./tools/gate.sh -t clean && ./tools/gate.sh` | `6e25879` | `f78657dd8db40aef151562766871b416` | `SUCCESS`; RAM 7220 B / Flash 58792 B; 2 warnings preexistentes de `main` | `gate.txt` |

## Artefactos G11 (fixture)

| Pista | `.txt` | `-overlay.svg` |
|---|---|---|
| exotic (defecto) | `G11/exotic-20261208-025537.txt` | `G11/exotic-20261208-025537-overlay.svg` |
| opr (`--track opr`) | `G11/opr-20261208-025539.txt` | `G11/opr-20261208-025539-overlay.svg` |

## Checks de `--verify-artifacts`

- `overlay.panel_sections`: `TRAZAS`, `METRICAS`, `CALIDAD` con `y` creciente
  dentro de `[data-y, data-y + data-height]`; sin `CIERRE D33`.
- `overlay.panel_labels`: incluye `Circuito original`,
  `fondo de la pista atenuado`, `d_theta`, `muestras`, `longitud` y `residual`.
- `overlay.panel_quality`: 4 ticks `f43e-quality-pass/fail`, textos `CALIDAD`,
  `escala`, `error END`, `marcas iniciales`, `ajuste linea/pose` y
  `L=residuo linea; P=residuo pose; debe ser L < P`; sin resumen visible.
- `overlay.panel_quality_verdict`: `data-d33=pass` solo con 4 ticks PASS;
  `fail` con 1+ FAIL; sin exigir texto visible.
- `overlay.track_opacity`: 1 `<style id="f43e-track-opacity">` con los 3
  selectores de trazo blanco y `opacity:0.55`.
- Se conservan `panel`, `panel_right`, `panel_margin`, `panel_narrow`,
  `panel_tall`, los 4 de fondo, `overlay.group/base_svg/polylines/one_dashed`
  y `plot.*` con plot.

## Notas

- `tools/verify_overlays.sh [host|e2e|all] [EVIDENCIA [ARTEFACTOS]]`: por
  defecto `evidence/overlays/F1d` y `$EVIDENCIA/G11`; reescribe `host.txt`,
  `e2e.txt` y `G11/`, así que esta tabla es un **snapshot** y sus MD5 hay que
  refrescarlos tras cada regeneración (ver `evidence/overlays/README.md`).
- MD5 de G9/G10 = `md5sum evidence/overlays/F1d/host.txt`.
- MD5 de G11 = `cat evidence/overlays/F1d/G11/* | md5sum`.
- MD5 de G12 = `md5sum evidence/overlays/F1d/gate.txt`.
- G11 no genera plot por defecto; el plot se valida una vez en un `mktemp -d`
  dentro de `e2e` y se borra.
- El resumen stdout añade `quality=pass|fail` derivado de `data-d33` del panel
  (4 criterios), para no contradecir panel y resumen.
- Los warnings del gate son de `main`; F1d no toca firmware.
- F1/F1b/F1c no se tocan.

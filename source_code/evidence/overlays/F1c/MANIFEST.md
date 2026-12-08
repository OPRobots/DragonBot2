# MANIFEST — track_overlays F1c (panel vertical, salida mínima y feedback)

> Evidencia de `feat/track-overlays` para F1c. `workspace.py evidence` no cubre
> `source_code/evidence/`, así que este manifiesto es manual.
> Captura sintética (`tools/fixtures/overlay_stream.txt`): valida el pipeline,
> no la fidelidad de una vuelta real (F2).

| Test | Comando | Commit | MD5 | Resultado | Ficheros |
|---|---|---|---|---|---|
| G5 | `python3 tools/robotracer_overlay.py --self-test` | `f04079f` | `dadc7653a7e30aa573b2ae41615bb2cb` | `robotracer_overlay self-test: PASS (65/65)`; panel estrecho/alto, textos, iconos, `plot=-`, `--plot`, `--quiet` | `host.txt` |
| G6 | `tools/verify_overlays.sh host evidence/overlays/F1c` | `f04079f` | `dadc7653a7e30aa573b2ae41615bb2cb` | `VERIFY: PASS (host)`; 7 self-tests + parser; `plot_odometry_track` 59/59 | `host.txt` |
| G7 | `tools/verify_overlays.sh e2e evidence/overlays/F1c evidence/overlays/F1c/G7` | `f04079f` | `4c3cfd36894e10a84c35898a1d6ceb81` | `VERIFY: PASS (e2e)`; 2 `.txt` + 2 overlay; verify sin plot 23 checks; `--plot` temporal 27 checks | `e2e.txt`, `G7/` |
| G8 | `./tools/gate.sh -t clean && ./tools/gate.sh` | `f04079f` | `57d1b97d02cc54fc51482b9216b123d9` | `SUCCESS`; RAM 7220 B / Flash 58792 B; 2 warnings preexistentes de `main` | `gate.txt` |

## Artefactos G7 (fixture)

| Pista | `.txt` | `-overlay.svg` |
|---|---|---|
| exotic (defecto) | `G7/exotic-20261208-015900.txt` | `G7/exotic-20261208-015900-overlay.svg` |
| opr (`--track opr`) | `G7/opr-20261208-015903.txt` | `G7/opr-20261208-015903-overlay.svg` |

## Checks nuevos de `--verify-artifacts`

- `overlay.panel_narrow`: `0 < data-width <= 1000` y todas las coordenadas del
  panel dentro de `data-x + data-width`.
- `overlay.panel_tall`: `data-height >= data-width`.
- `overlay.panel_sections`: `TRAZAS`, `METRICAS`, `CIERRE D33` con `y` creciente
  y dentro de `[data-y, data-y + data-height]`.
- `overlay.panel_labels`: textos descriptivos de trazas y las 6 métricas.
- `overlay.panel_icons`: muestras `f43e-key-*` e iconos `f43e-icon-*`; 0
  `<polyline>`.
- `overlay.panel_d33`: un único `f43e-d33-active` cuyo texto y clase
  (`f43e-d33-pass`/`f43e-d33-fail`) coinciden con `data-d33`.
- `overlay.panel_margin`: `data-x >= max(x1, max x de las 2 polylines) + 120 -
  0.2`.
- Se conservan `overlay.panel`, `panel_right`, los 4 de fondo y, con `--plot`,
  `plot.*` (4 checks).

## Notas

- `tools/verify_overlays.sh [host|e2e|all] [EVIDENCIA [ARTEFACTOS]]`: por
  defecto `evidence/overlays/F1c` y `$EVIDENCIA/G7`; reescribe `host.txt`,
  `e2e.txt` y `G7/`, así que esta tabla es un **snapshot** y sus MD5 hay que
  refrescarlos tras cada regeneración (ver `evidence/overlays/README.md`).
- MD5 de G5/G6 = `md5sum evidence/overlays/F1c/host.txt`.
- MD5 de G7 = `cat evidence/overlays/F1c/G7/* | md5sum`.
- MD5 de G8 = `md5sum evidence/overlays/F1c/gate.txt`.
- G7 no genera plot por defecto; el plot se valida una vez en un `mktemp -d`
  dentro de `e2e` y se borra.
- Los warnings del gate son de `main`; F1c no toca firmware.
- F1 (`evidence/overlays/F1/`) y F1b (`evidence/overlays/F1b/`) no se tocan.

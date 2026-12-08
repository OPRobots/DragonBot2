# MANIFEST — track_overlays F1 (host toolchain)

> Evidencia de `feat/track-overlays`. `workspace.py evidence` no cubre
> `source_code/evidence/`, así que este manifiesto es manual con el formato de
> `evidence/mark-detection/MANIFEST.md`.
> Captura sintética (`tools/fixtures/overlay_stream.txt`): valida el pipeline,
> no la fidelidad de una vuelta real (F2).

| Test | Comando | Commit | MD5 | Resultado | Ficheros |
|---|---|---|---|---|---|
| H1 | `python3 tools/robotracer_overlay.py --self-test` | `b0bc625` | `59642b8634308036374e6c4d4a655790` | `robotracer_overlay self-test: PASS (38/38)` | `host.txt` |
| H2 | `tools/verify_overlays.sh host` | `b0bc625` | `59642b8634308036374e6c4d4a655790` | `VERIFY: PASS (host)`; 7 self-tests + parser sobre el fixture | `host.txt` |
| H3 | `tools/verify_overlays.sh e2e` | `b0bc625` | `e456e9d1fe819ec03c648b3afed6c6d3` | `VERIFY: PASS (e2e)`; 2 `.txt` + 4 `.svg`; `--verify-artifacts --min-rows 100` PASS en ambas pistas | `e2e.txt`, `H3/` |
| H4 | incluido en `tools/verify_overlays.sh e2e` | `b0bc625` | `e456e9d1fe819ec03c648b3afed6c6d3` | defecto `exotic`; `--track`+`--svg` → 2; `--baud 12345` → 2 | `e2e.txt`, `H3/` |
| H5 | `./tools/gate.sh -t clean && ./tools/gate.sh` | `b0bc625` | `11680ea123c01ea4a532644882e28518` | `SUCCESS`; RAM 7220 B / Flash 58792 B; 2 warnings preexistentes de `main` (`bmp280_write_reg`, `robotracer_mark_left_rising`) | `gate.txt` |

## Artefactos H3 (fixture)

| Pista | `.txt` | `-overlay.svg` | `-plot.svg` |
|---|---|---|---|
| exotic (defecto) | `H3/exotic-20261208-003810.txt` | `H3/exotic-20261208-003810-overlay.svg` | `H3/exotic-20261208-003810-plot.svg` |
| opr (`--track opr`) | `H3/opr-20261208-003812.txt` | `H3/opr-20261208-003812-overlay.svg` | `H3/opr-20261208-003812-plot.svg` |

## Notas

- `tools/verify_overlays.sh host|e2e|all` reescribe `host.txt`, `e2e.txt` y
  `H3/`; esta tabla es un **snapshot** y sus MD5 hay que refrescarlos tras cada
  regeneración (ver `evidence/overlays/README.md`).
- MD5 de H1/H2 = `md5sum evidence/overlays/F1/host.txt`.
- MD5 de H3/H4 = `cat evidence/overlays/F1/H3/* | md5sum` (agregado de los 6
  artefactos, en orden alfabético de shell).
- MD5 de H5 = `md5sum evidence/overlays/F1/gate.txt`.
- El self-test (38/38) cubre EOF/`OSError` del bucle serie (`_serial_loop`, sin
  abrir puerto) y distingue base64 de un `nan`/`inf` numérico real.
- El `.txt` no contiene `t,target_linear_speed`; el overlay conserva el SVG
  base, el grupo `f43e-overlay` y dos polilíneas (una discontinua); el plot
  tiene START/END y tres polilíneas. Sin `nan` numérico (el chequeo no confunde
  el base64 del PNG del SVG con un NaN).
- Los warnings del gate son de `main`; F1 no toca firmware.

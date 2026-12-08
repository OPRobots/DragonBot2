# MANIFEST — debug_dashboard F1 (parser, dashboard e integración host)

> Evidencia de `feat/debug-dashboard` para F1. `workspace.py evidence` no cubre
> `source_code/evidence/`, así que este manifiesto es manual (mismo criterio que
> `source_code/evidence/overlays/F1d/MANIFEST.md`).
> Captura sintética (`tools/fixtures/debug_stream.txt`): valida el pipeline, no
> la fidelidad de una vuelta real (F2).

| Test | Comando | Commit | MD5 | Resultado | Ficheros |
|---|---|---|---|---|---|
| H1 | `python3 tools/debug_log.py --self-test` | `66e1ba9` | `f5855adbde59f3dbeff7be73d0b67c87` | `debug_log self-test: PASS (25/25)`; 5 bloques, debug>light, `line_offset` único, truncado y eventos | `host.txt` |
| H2 | `python3 tools/plot_debug_dashboard.py --self-test` | `66e1ba9` | `f5855adbde59f3dbeff7be73d0b67c87` | `plot_debug_dashboard self-test: PASS (71/71)`; 9 paneles, decimación corta/larga, hueco 5 s partido en render (≥2 `<path>`), split/PNG, ≤20 MiB | `host.txt` |
| H3 | `python3 tools/robotracer_overlay.py --self-test` | `66e1ba9` | `f5855adbde59f3dbeff7be73d0b67c87` | `robotracer_overlay self-test: PASS (117/117)`; raw, flags, nombres, resumen, código 4, verify y mutaciones | `host.txt` |
| H4 | `tools/verify_dashboard.sh e2e evidence/dashboard/F1 evidence/dashboard/F1/H4` | `66e1ba9` | `6e2b07b697052060ca2c04d2beebb7bd` (log) · `7862630eb60564c8ba6dd87c5e53069a` (H4) | `VERIFY: PASS (e2e)`; default `PASS (34 checks)`, split `PASS (38 checks)` con 9 SVG+9 PNG, nodash `PASS (25 checks)`; overlay suite intacta | `e2e.txt`, `H4/` |
| H5 | `tools/verify_dashboard.sh host evidence/dashboard/F1` | `66e1ba9` | `f5855adbde59f3dbeff7be73d0b67c87` (log) · `804a7d18a9f10564fd7cd2ed2c9adaad` (H5) | `VERIFY: PASS (host)`; `filtered_input` + 7 paneles de odometría; `other` inventariado; `--raw` conserva control; `--no-dashboard` sin dashboard | `host.txt`, `H5/` |
| H6 | `./tools/gate.sh` | `66e1ba9` | `46fd788b13f4907a1a3cfde23e8903a7` | `SUCCESS`; RAM 7220 B / Flash 58792 B; firmware sin cambios | `gate.txt` |

## Artefactos H4 (fixture)

| Caso | Artefactos |
|---|---|
| default | `H4/default/exotic-20261208-121206.{txt,-overlay.svg,-dashboard.svg}` |
| split+png | `H4/split/exotic-20261208-121210.{txt,-overlay.svg,-dashboard.svg,-dashboard.png}` + `-panels/` (9 `.svg` + 9 `.png`) |
| nodash | `H4/nodash/exotic-20261208-121218.{txt,-overlay.svg}` |

- `data-panels` exacto: `pose,linear-speed,wheel-speed,angular-speed,
  line-offset,battery,pwm,slip-gyro,heading`.
- Tamaño del combinado: 223 065 B (`-dashboard.svg`), muy por debajo de 20 MiB.
- `data-decimation="none"` para el fixture (≤6000 muestras/serie); la decimación
  larga se valida en H2 con 50 000 muestras generadas en memoria.
- El `.txt` filtrado de `H4/default` mantiene `9e3b000c4c8cc866775dd041c0e7488e`,
  el mismo ancla que usó la review F1.

## Checks nuevos de `--verify-artifacts`

- `dashboard.parse`, `dashboard.no_nan`, `dashboard.attrs`, `dashboard.inventory`,
  `dashboard.panels`, `dashboard.units`, `dashboard.decimation`,
  `dashboard.events`, `dashboard.size` y `dashboard.png` (con `--png`).
- `dashboard.units` se evalúa solo sobre etiquetas `<text>` y con coincidencia
  exacta (`V`, `mV`, `mm/s`, `rad/s`, `deg`, `PWM`, `x (mm)`,
  `line_offset (u; 80 u/sensor)`); ya no casa `V` con `viewBox` ni con
  "Velocidad".
- `split.dir`, `split.svg` y `split.png`; `--split-dir` exige `--dashboard` y
  `--png` exige dashboard o split (código 2 si faltan).
- Se conservan los 25 checks históricos del `.txt`/overlay/plot.

## Remediación review F1

- **Huecos:** `_segments` compara `MAX_GAP_S = 0.05` sobre X en segundos; H2
  renderiza un hueco de 5 s y exige ≥2 trazos (≥3 con la leyenda) y un panel
  normal con un solo trazo.
- **Runbook S1/S2:** orden power cycle → captura esperando → pista → MODE largo →
  LED verde (`src/debug.c:112`) → idle/timeout → verify; síntoma de dump perdido.
- **Eje de metros:** interpolación lineal (`_interp_linear`) en vez de muestra
  más cercana.
- **Fixture:** `control_debug` con el orden real de `src/sram.c:902`.
- **Unidades:** assert sobre `<text>`, no sobre todo el SVG.

## Notas

- `tools/verify_dashboard.sh host|e2e|all` reescribe `host.txt`/`e2e.txt` y
  `H4/`/`H5/`; esta tabla es un **snapshot** y sus MD5 hay que refrescarlos tras
  cada regeneración.
- MD5 de H1/H2/H3/H5-log = `md5sum evidence/dashboard/F1/host.txt`; H4-log =
  `md5sum evidence/dashboard/F1/e2e.txt`; H6 = `md5sum .../gate.txt`.
- MD5 de H4/H5 = `find evidence/dashboard/F1/H4|H5 -type f -print0 | sort -z |
  xargs -0 cat | md5sum`.
- `H4/` y `H5/` usan timestamps locales; no se reescribe la evidencia F1d de
  overlays. El gate se ejecutó con el firmware de `main` sin cambios.
- F2 (S1/S2) no se abre: requiere un raw real capturado con `--raw` y el perfil
  debug (`include/config.h:69=1`, cambio local y temporal).

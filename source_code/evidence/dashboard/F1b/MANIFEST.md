# MANIFEST — debug_dashboard F1b (presentación oscura y leyendas fuera)

> Evidencia de `feat/debug-dashboard` para F1b. `workspace.py evidence` no cubre
> `source_code/evidence/`, así que este manifiesto es manual (mismo criterio que
> `evidence/overlays/F1d/MANIFEST.md`).
> F1b es solo presentación: parser, paneles, decimación, `.txt`/overlay y
> firmware no cambian. La regresión host/e2e vive en `regression/` para no pisar
> la evidencia F1.

| Test | Comando | Commit | MD5 | Resultado | Ficheros |
|---|---|---|---|---|---|
| H7 | `python3 tools/plot_debug_dashboard.py --self-test` | `1bad1ae` | `374bcf6c4faab915afc3e12fbcbe95ba` | `PASS (153/153)`; grupo `H7 theme`; fondo/axes `#000000`, sin `#ffffff`, contraste series ≥3:1 y textos ≥4.5:1, PNG color type 2, split igual | `host.txt` |
| H8 | `python3 tools/plot_debug_dashboard.py --self-test` + `python3 tools/robotracer_overlay.py --self-test` | `1bad1ae` | `374bcf6c4faab915afc3e12fbcbe95ba` | `H8 header`; `Debug Dashboard: exotic · 2026-12-08 14:13:28`, `Bloques:`/`Muestras:`/`Rango:`/`Decimación:`, 2 líneas, `top≥0.93`, `hspace=0.32`, hueco ≤0.35 in | `host.txt` |
| H9 | `python3 tools/plot_debug_dashboard.py --self-test` | `1bad1ae` | `374bcf6c4faab915afc3e12fbcbe95ba` | `H9 legend`; bbox fuera del axes y dentro de la figura, sin intersección, `frameon=False`, `↓/↑/x̄` con unidades, `pwm` 3 entradas (PWM+V), `pose` con `● inicio`/`■ fin`, split igual | `host.txt` |
| H10 | `tools/verify_dashboard.sh all evidence/dashboard/F1b/regression` | `1bad1ae` | `f4f4c64f52b689394d1f9d9f22e691d6` (host) · `c9e53c7e751d2dfc6a720d0b88498c99` (e2e) · `036ea4b45002300ae2ff2306969a3c94` (H4) | `H10 layout`; sin `distancia (m)`; 9 paneles; `VERIFY: PASS (all)`; default 38 checks, split 42 (9 SVG+9 PNG), nodash 25; `verify_overlays.sh e2e` PASS | `regression/` |
| H11 | `./tools/gate.sh` | `1bad1ae` | `389364761104a38785a636901197d32e` | `SUCCESS`; RAM 7220 B / Flash 58792 B; gate con `LOG_DEBUG_ENABLED 0` de producción | `gate.txt` |

## Artefactos H10 (regression)

| Caso | Artefactos |
|---|---|
| default | `regression/H4/default/exotic-20261208-152254.{txt,-overlay.svg,-dashboard.svg}` |
| split+png | `regression/H4/split/exotic-20261208-152258.{txt,-overlay.svg,-dashboard.svg,-dashboard.png}` + `-panels/` (9 `.svg` + 9 `.png`) |
| nodash | `regression/H4/nodash/exotic-20261208-152306.{txt,-overlay.svg}` |
| H5 | `regression/H5/` (filtrado, legacy `Other`, nodash, raw) |

- Dashboard combinado: 226 878 B, `data-theme="dark"`, `data-legend="outside"`,
  `data-secondary-axis="none"` y `data-title="Debug Dashboard: exotic · …"`.
- Split: cada panel repite `data-theme`, `data-legend`, `data-title`; sin
  `distancia (m)`; leyenda fuera del axes.

## Checks nuevos de `--verify-artifacts`

- `dashboard.attrs` exige `data-theme=dark`, `data-legend=outside`,
  `data-secondary-axis=none` y `data-title`.
- `dashboard.inventory` exige etiquetas capitalizadas y `Muestras:`/`Decimación:`.
- `dashboard.theme`, `dashboard.title`, `dashboard.legend` y
  `dashboard.secondary_axis`; `dashboard.png` exige PNG color type 2 (sin alfa).
- `split.svg` repite tema, título, leyenda fuera y ausencia de `distancia (m)`.
- Mutaciones de H10 (quitar tema, `data-legend=inside`,
  `data-secondary-axis=distance`, quitar `Debug Dashboard:` o inyectar
  `distancia (m)`) se rechazan en `robotracer_overlay.py --self-test`.

## Notas

- `python3 tools/plot_debug_dashboard.py --self-test` imprime los grupos
  `H7 theme`, `H8 header`, `H9 legend`, `H10 layout`; total `153/153`.
- `host.txt` es la suite `tools/verify_dashboard.sh host evidence/dashboard/F1b`
  (H1–H3, H5) con el self-test de presentación; `regression/` repite host/e2e
  para H10 sin tocar `evidence/dashboard/F1/`.
- MD5 de H7/H8/H9 = `md5sum evidence/dashboard/F1b/host.txt`; H10 =
  `md5sum evidence/dashboard/F1b/regression/{host,e2e}.txt` + agregado de
  `regression/H4`; H11 = `md5sum evidence/dashboard/F1b/gate.txt`.
- El gate H11 se reejecutó con `include/config.h` en `LOG_DEBUG_ENABLED 0`
  (valor de `main`); la captura local se conserva sin trackear y no se commitea.
  F1b no cambia firmware, parser, paneles, decimación ni `.txt`/overlay.
- F2 (S1/S2) sigue planificada hasta un raw real con `--raw`.

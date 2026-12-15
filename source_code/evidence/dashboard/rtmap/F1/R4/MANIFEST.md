# MANIFEST — rtmap_dashboard F1 — R4 (e2e fixture RTMAP)

> Evidencia e2e de `tools/verify_dashboard.sh rtmap`. Commit: `0af6539`.
> Resultado: **PASS** — `VERIFY: PASS (rtmap)`.

| Test | Comando | Commit | MD5 | Resultado | Ficheros |
|---|---|---|---|---|---|
| R4 | `tools/verify_dashboard.sh rtmap evidence/dashboard/rtmap/F1/R4 evidence/dashboard/rtmap/F1/R4/artifacts` | `0af6539` | `906293a672b80c7be11187818774441e` | `VERIFY: PASS (rtmap)`; default `PASS (48 checks)` con `data-rtmap=valid`, split `PASS (52 checks)` con 13 SVG+13 PNG, ≤20 MiB, sin `nan` | `rtmap.txt`, `artifacts/default/`, `artifacts/split/` |

## Artefactos

- Default: `artifacts/default/exotic-20261215-161717.{txt,-overlay.svg,-dashboard.svg}`.
- Split+PNG: `artifacts/split/exotic-20261215-161719.{txt,-overlay.svg,-dashboard.svg,-dashboard.png}`
  y `-panels/` (13 `.svg` + 13 `.png`, incluidos los 4 `rtmap-*`).
- `data-rtmap=valid`, `data-rtmap-points=120`, `data-rtmap-sectors=6`,
  `data-rtmap-table-rows=6`; sección `MAPA ROBOTRACER (RTMAP)`, tema oscuro,
  leyendas fuera.

## Notas

- MD5 de R4 = `md5sum evidence/dashboard/rtmap/F1/R4/rtmap.txt`.
- Fixture `tools/fixtures/rtmap_stream.txt`: 6 sectores y 120 puntos sintéticos.

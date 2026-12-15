# MANIFEST — rtmap_dashboard F1 (índice)

> Índice de evidencia de F1. Commit de remediación: `0af6539`.
> Detalle en cada `R*/MANIFEST.md`.

| Test | Comando | Commit | MD5 | Resultado | Ficheros |
|---|---|---|---|---|---|
| R1 | `python3 tools/debug_log.py --self-test` | `0af6539` | `ba5fc3e377d0f2a25c379ab39ea0811b` | PASS (54/54) | [R1](R1/MANIFEST.md) |
| R2 | `python3 tools/plot_debug_dashboard.py --self-test` | `0af6539` | `5a12a1aa71b86eaae007617e9287ae00` | PASS (212/212) | [R2](R2/MANIFEST.md) |
| R3 | `python3 tools/robotracer_overlay.py --self-test` | `0af6539` | `45d625fe0729e72592a3464fd2b757a6` | PASS (146/146) | [R3](R3/MANIFEST.md) |
| R4 | `tools/verify_dashboard.sh rtmap evidence/dashboard/rtmap/F1/R4 evidence/dashboard/rtmap/F1/R4/artifacts` | `0af6539` | `906293a672b80c7be11187818774441e` | `VERIFY: PASS (rtmap)` | [R4](R4/MANIFEST.md) |
| R5 | `tools/verify_dashboard.sh all evidence/dashboard/rtmap/F1/R5` | `0af6539` | `54766d400044dc71edddad25d8bfb4f3` (host) · `f359bdeddace32f5f7b1aa1dc9b02bf4` (e2e) | `VERIFY: PASS (all)` | [R5](R5/MANIFEST.md) |
| R6 | `./tools/gate.sh` | `0af6539` | `effbd4fc3d39076f4ea4a0fa9a39db8c` | `SUCCESS` | [R6](R6/MANIFEST.md) |

## Remediación review F1

- Fallback sin `RT_POINT`: perfil usa `entry_mm`/`mean_omega_crads`/
  `entry_theta_ddeg` y emite `theta (deg)`/`omega (rad/s)` con leyenda/stats;
  verify PASS en combinado y split (R2/R3).
- Barómetro: dashboard de 18 paneles con RTMAP+barómetro verificado; el banco
  acepta el subconjunto base+RTMAP y barómetro opcional (14/18 con debug).
- S1/S2 en BENCH quedan `planificada (F2)`; sin enlaces a manifiestos F2.
- Cabecera corrupta (`length_mm=abc`) no tumba el dashboard (`invalid_header`).
- Solo puntos (`sectors=0`): pueden faltar `rtmap-sectors-bars`/`table`;
  `data-rtmap-panels`/verify se ajustan; `RTMAP valid=0` sigue sin paneles.

## Nota histórica (post-F2, 2026-12-15)

- **R2–R4 son snapshots de F1 en `0af6539`**, no del set final F2: incluyen
  `rtmap-sectors-bars` (barras/step), 13 paneles (9 base + 4 RTMAP), 13 SVG +
  13 PNG en split, R2 212/212, R3 146/146 y R4 con 4 `rtmap-*` / 13+13. Sus
  artefactos no se reescriben.
- El set final F2 es **table-only**: `rtmap-map`, `rtmap-profile` y
  `rtmap-sectors-table`; 12 paneles sin barómetro / 17 con barómetro debug,
  split 12/17 SVG y 0 PNG de split salvo `--png-split`. Self-tests actuales:
  `debug_log 54/54`, `plot_debug_dashboard 194/194`, `robotracer_overlay
  155/155`.
- Para regenerar R2–R4 desde su commit: `git worktree add /tmp/rtmap-f1 0af6539`
  y ejecutar en `/tmp/rtmap-f1/source_code` los comandos R2–R4 de `BENCH.md`.
  `R1`/`R5`/`R6` conservan su commit original.

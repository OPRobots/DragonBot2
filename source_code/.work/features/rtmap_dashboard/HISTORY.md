# HISTORY — Dashboard de mapa Robotracer (RTMAP)

Resumen append-only de las subfases cerradas. No repite el contrato ni el banco
vigente: enlaza reviews, commits y evidencia. El detalle completo sigue en el
historial git.

## 2026-12-15 — Apertura

- Creados `ROADMAP.md`, `PROGRESS.md`, `BENCH.md`, `DESIGN.md`, `HISTORY.md` y
  `PHASES.md`; `.work/INDEX.md` actualizado.
- Contrato congelado con D1–D14: misma script `tools/robotracer_overlay.py` sin
  flags nuevos; sección `MAPA ROBOTRACER (RTMAP)` al final del combinado y 4
  paneles en `--split` (`rtmap-map`, `rtmap-profile`, `rtmap-sectors-bars`,
  `rtmap-sectors-table`); mapa XY independiente de la pista; RTMAP condicional y
  capturas sin RTMAP intactas; parser `RtMap` con avisos de coherencia; F1 host
  con fixture sintético y F2 primer raw real con waiver si no hay captura.
- Sin cambios de código ni firmware; F1 queda planificada (no abierta) y F2 no
  se abre hasta cerrar F1.
- Banco vigente: `BENCH.md` (R1–R6 host, S1/S2 bench); estado: `PROGRESS.md`.

## 2026-12-15 — F1 implementación host (pendiente review)

- Parser `RtMap` en `tools/debug_log.py`: `RTMAP`/`RT_SECTOR`/`RT_POINT`,
  flags hex, `valid=0`, coherencia/avisos, huérfanas/truncados y prefijos
  binarios; `RT_*` nunca contamina bloques SRAM.
- Dashboard: sección `MAPA ROBOTRACER (RTMAP)` al final del combinado y 4
  paneles condicionales (`rtmap-map`, `rtmap-profile`, `rtmap-sectors-bars`,
  `rtmap-sectors-table`) con tema oscuro, leyendas fuera, cap 64 en tabla
  combinada, split completo y atributos `data-rtmap*`.
- `robotracer_overlay.py`: filtro descarta RT de `.txt` (los conserva en `raw`),
  aviso `rtmap_absent` al reanalizar filtrado, `verify_artifacts` con checks
  `rtmap.*` condicionales y mutaciones; sin flags nuevos ni cambios de resumen.
- Fixture `tools/fixtures/rtmap_stream.txt` (6 sectores, 120 puntos, flags hex);
  `tools/verify_dashboard.sh rtmap`; `_dashboard_bench.sh` con
  `--require-rtmap`/`--feature-label` y expectativa 9/13 paneles.
- Evidencia `source_code/evidence/dashboard/rtmap/F1/` (R1–R6); self-tests
  `debug_log 52/52`, `plot_debug_dashboard 208/208`, `robotracer_overlay
  142/142`; R4 `VERIFY: PASS (rtmap)`; R5 `VERIFY: PASS (all)`; overlay e2e PASS;
  gate `SUCCESS` con `LOG_DEBUG_ENABLED 0`. Commit de fase: `6de9153`; review F1
  pendiente.

## 2026-12-15 — F1 remediación review (pendiente re-review)

- Review F1 `fail` con 6 findings: fallback sin puntos, barómetro ignorado por el
  banco, S1/S2 marcados `pass` sin F2, falta índice F1, cabecera corrupta y
  paneles de sectores con `sectors=0`.
- Perfil RTMAP sin `RT_POINT` usa `entry_mm`/`mean_omega_crads`/
  `entry_theta_ddeg` como respaldo y emite `theta (deg)`/`omega (rad/s)` con
  leyenda/stats; verify PASS en combinado y split.
- Banco: `_dashboard_bench.sh` exige el subconjunto base+RTMAP y permite los 5
  paneles de barómetro opcionales (13 o 18 con debug); S1/S2 vuelven a
  `planificada (F2)` y sin enlaces F2 rotos.
- Cabecera con números corruptos (`length_mm=abc`, etc.) se parsea de forma
  segura y emite `invalid_header`; paneles `rtmap-sectors-bars`/`table` solo si
  `sectors>0` (solo puntos → `rtmap-map`+`rtmap-profile`, verify dinámico).
- Añadido el índice `evidence/dashboard/rtmap/F1/MANIFEST.md`; R1–R6 refrescados
  (self-tests `54/54`, `212/212`, `146/146`; R4 `PASS (rtmap)`; R5
  `PASS (all)`; gate `SUCCESS`). Commit de remediación: `0af6539`; re-review
  pendiente.

## 2026-12-15 — F1 cerrada (review pass `1eb403e`)

- Re-review ronda 2 `pass` (`1eb403e`, head `c7dd661`): los 6 findings quedan
  cerrados con evidencia reejecutada y sin regresiones.
- Commits de F1: `6de9153` (fase), `0af6539` (findings), `c7dd661` (registro),
  `1eb403e` (review pass).
- Evidencia `source_code/evidence/dashboard/rtmap/F1/` (R1–R6 + índice
  `MANIFEST.md`); gate `SUCCESS` con `LOG_DEBUG_ENABLED 0` (firmware sin cambios).
- F1 cerrada; F2 (primer raw real con RTMAP / waiver del usuario) queda
  pendiente y no se abre hasta instrucción explícita.

## 2026-12-15 — F2 S2 (pass, revalidación desde raw y progreso)

- Captura real S2 (exotic) con `RTMAP valid=1` (921 puntos, 26 sectores,
  9.44 m) y 18 paneles (barómetro + 4 `rtmap-*`); el Ctrl-C cortó solo el render
  `--split` (`rc=130`), no la captura. Se conservó el raw
  `exotic-20261215-164454-raw.txt` (MD5 `11503caf2bc12fab4efd508c0538de48`),
  se retiraron los artefactos incompletos y se revalidó con `--from-file`.
- Evidencia `source_code/evidence/dashboard/rtmap/F2/S2/`: `exotic-20261215-165705`
  (txt, overlay, dashboard SVG 1.49 MiB + PNG 2.33 MiB, 18 SVG de split),
  `data-rtmap=valid`, `VERIFY: PASS (51 checks)`, sin `nan`; `run.txt` +
  `MANIFEST.md`; ~17 s de revalidación completa en host.
- Render: mensajes stderr `# dashboard,stage=combined|split,panel=N/total,name=...|done`;
  el banco hace tee a consola y los guarda en `run.txt`. `--png` genera solo el
  PNG combinado; `--png-split` es opt-in por panel; verify y `verify_dashboard.sh`
  exigen SVG de split y PNG combinado (no 18 PNG de split).
- Banco: `_dashboard_bench.sh`/`S1.sh`/`S2.sh` admiten `--from-file PATH` para
  revalidar un raw sin puerto ni `LOG_DEBUG_ENABLED=1`, con verify y
  `MANIFEST`/`run.txt`; S2 `pass`, S1 `pendiente/waiver` del usuario.
- `heading_mismatch`: cabecera `heading_mrad=122121` frente a 6997 ddeg de
  sectores (~12212 mrad); defecto de escala 10x de la cabecera en firmware
  (`src/robotracer_map.c:198`), documentado en el MANIFEST, visible en
  `data-rtmap-warnings` y aceptado por verify como aviso.
- `include/config.h` restaurado a `LOG_DEBUG_ENABLED 0`; gate `SUCCESS`;
  self-tests `54/54`, `197/197`, `151/151`; `verify_dashboard.sh rtmap/all` temp
  `PASS`. Commit de F2: `1d53a29`.

## 2026-12-15 — F2 cerrada (solo tabla de sectores y S1 waiver)

- Decisión del usuario (2026-12-15): S1 waiver (sin captura OPR ni manifiesto);
  mantener S2 real; dejar solo tabla de sectores y retirar `rtmap-sectors-bars`
  (barras/step) del dashboard combinado, `--split`, `PANEL_ORDER`, títulos,
  `data-panels`/`data-rtmap-panels`, `--verify-artifacts`, banco y self-tests.
- Set RTMAP final: `rtmap-map`, `rtmap-profile`, `rtmap-sectors-table`; total
  9 base + 5 barómetro opcionales + 3 RTMAP = 12 paneles sin barómetro / 17 con
  barómetro debug, split de 12/17 SVG.
- S2 (exotic) regenerado desde `exotic-20261215-164454-raw.txt` con
  `--from-file` (`--track exotic --split --png`, PNG combinado): 17 paneles,
  17 SVG de split, `data-rtmap=valid` (921 pts, 26 sectores),
  `VERIFY: PASS (50 checks)`, sin `nan`, SVG 1.45 MiB / PNG 2.06 MiB;
  `run.txt` + `MANIFEST.md` actualizados en `evidence/dashboard/rtmap/F2/S2/`.
  El set antiguo de 18 paneles (con barras) se retiró conservando el raw
  (MD5 `11503caf2bc12fab4efd508c0538de48`).
- `heading_mismatch` documentado como bug de firmware aparte: cabecera
  `heading_mrad=122121` frente a 6997 ddeg de sectores (~12212 mrad), escala
  10x en `src/robotracer_map.c:198`; no se corrige en esta rama.
- Self-tests `54/54`, `194/194`, `151/151`; `verify_dashboard.sh rtmap/all` y
  `verify_overlays.sh e2e` en temporal `PASS`; gate `SUCCESS` con
  `LOG_DEBUG_ENABLED 0`; firmware y overlay/parser de odometría intactos.
- S2 `pass`, S1 `waived`; F2 cerrada. Commit: `161914e`.

## 2026-12-15 — Cierre findings review final

- Review final `reviews/2026-12-15-final.md` (`pass-with-findings`); findings
  cerrados antes del merge.
- **F1 R2–R4 históricos:** anotados en `evidence/dashboard/rtmap/F1/MANIFEST.md`
  y `BENCH.md` como snapshots de `0af6539` con `rtmap-sectors-bars`, 13 paneles
  y 13 PNG de split (R2 212/212, R3 146/146, R4 4 `rtmap-*`); no se reescriben
  sus artefactos. Set final F2 table-only: 12/17 paneles, 12/17 SVG y 0 PNG de
  split salvo `--png-split`; comandos de regeneración desde `0af6539` en nota.
- **S2 regenerado desde raw** `exotic-20261215-164454-raw.txt` con
  `S2.sh --from-file` sobre el commit final: 17 paneles, 17 SVG, `data-rtmap=valid`
  (921 pts, 26 sectores), `VERIFY: PASS (50 checks)`, sin `nan`, ≤20 MiB; `run.txt`
  con commit final y `git status` inicial limpio, `MANIFEST.md`/MD5 refrescados.
- **Waiver overlay:** el usuario acepta `quality=fail` del overlay de S2
  (odometría sin afinar, arranque/parada en START/END) como en
  `debug_dashboard`; el criterio S2 del dashboard sigue `pass`.
- **CLI low:** `--no-dashboard --split --png-split` genera SVG+PNG por panel sin
  combinado (`--png` sigue requiriendo dashboard combinado); self-tests
  `54/54`, `194/194`, `155/155`.
- `heading_mismatch` sigue documentado como bug de firmware aparte
  (`src/robotracer_map.c:198`, 10×), sin tocar firmware. PHASES/INDEX y
  `reviews/INDEX.md` regenerados; `evidence --check`/`doctor` sin avisos nuevos;
  gate `SUCCESS` con `LOG_DEBUG_ENABLED 0`. Commit: `43f0b1f`.

<!-- Añade una sección por subfase cerrada:
## YYYY-MM-DD — F1
- Objetivo y resultado.
- Build/commit, gate/verify y banco.
- Review y findings abiertos/waivers.
-->

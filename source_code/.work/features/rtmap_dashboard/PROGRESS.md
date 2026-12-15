---
feature: rtmap_dashboard
phase: F2
phase_name: "Primer raw real con RTMAP"
branch: feat/rtmap-dashboard
base_branch: main
base: 7f7bb53
status: feature cerrada (F1 pass; F2 S2 pass, S1 waiver; review final pass-with-findings, findings cerrados)
commit: 43f0b1f
updated: 2026-12-15
---

# PROGRESS — Dashboard de mapa Robotracer (RTMAP)

## Ficha
- **Qué:** F2 cierra con S2 real (exotic) revalidado desde el raw y decisión
  del usuario de dejar solo tabla de sectores (se retira `rtmap-sectors-bars`);
  S1 (OPR) queda waived; review final `pass-with-findings` con findings cerrados.
- **Hecho cuando:** S2 `pass` (17 paneles, 17 SVG split, `VERIFY: PASS`, ≤20 MiB,
  sin `nan`); S1 waiver; findings del review final cerrados; gate `SUCCESS` con
  config 0 y firmware sin cambios.
- **No incluye:** firmware (incluido el bug `heading_mismatch`), parser/overlay
  de odometría, restaurar barras/step, paneles nuevos, ADRs.

## Hecho
- [x] F1 cerrada (review pass ronda 2 `1eb403e`; commits `6de9153`, `0af6539`,
  `c7dd661`, `1eb403e`).
- [x] Decisión F2 (usuario 2026-12-15): set RTMAP table-only (`rtmap-map`,
  `rtmap-profile`, `rtmap-sectors-table`); final 9 base + 5 barómetro opcionales
  + 3 RTMAP = 12/17 paneles, split 12/17 SVG; `--png` solo combinado.
- [x] S2 regenerado desde `exotic-20261215-164454-raw.txt` con `S2.sh
  --from-file` (17 paneles, 17 SVG, 921 pts, 26 sectores, `VERIFY: PASS (50
  checks)`, sin `nan`, ≤20 MiB); `run.txt`/`MANIFEST.md`/MD5 refrescados.
- [x] S1 (OPR) `waived` (usuario 2026-12-15): sin captura ni manifiesto S1 ni
  enlaces a evidencia inexistente; F2 cerrada.
- [x] `heading_mismatch` documentado como bug de firmware aparte
  (`src/robotracer_map.c:198`, escala 10x), no corregido en esta rama.
- [x] Review final `reviews/2026-12-15-final.md` (`pass-with-findings`);
  findings cerrados: F1 R2–R4 anotados como snapshots `0af6539` (con
  `rtmap-sectors-bars`, 13 paneles/13 PNG; no reescritos; set final 12/17/12/17
  SVG/0 PNG split salvo `--png-split`); S2 `run.txt` con commit final y status
  inicial limpio; waiver overlay `quality=fail` (odometría sin afinar,
  arranque/parada START/END) aceptado como en `debug_dashboard`;
  `--no-dashboard --split --png-split` permitido; PHASES/INDEX/`reviews/INDEX.md`
  regenerados.
- [x] Self-tests `54/54`, `194/194`, `155/155`; `verify_dashboard.sh rtmap/all` y
  `verify_overlays.sh e2e` en temporal `PASS`.
- [x] `include/config.h` en `LOG_DEBUG_ENABLED 0`; gate `SUCCESS` (RAM 95640 /
  Flash 69372); firmware sin cambios; `evidence --check`/`doctor --strict` sin
  warnings nuevos.

## Siguiente
1. Merge/push pendiente de confirmación del usuario.

## Bloqueos
- Ninguno (S1 waiver del usuario 2026-12-15).

## Enlaces
- Contrato: `ROADMAP.md`; detalle: `DESIGN.md`; banco: `BENCH.md`; historia: `HISTORY.md`; fases: `PHASES.md`.
- Review final: `reviews/2026-12-15-final.md`; evidencia S2: `source_code/evidence/dashboard/rtmap/F2/S2/MANIFEST.md`.

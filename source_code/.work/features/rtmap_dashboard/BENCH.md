# BENCH — Dashboard de mapa Robotracer (RTMAP)

> Rama: `feat/rtmap-dashboard` · Base: `main@7f7bb53` · Actualizado: 2026-12-15
> Tarjeta de pruebas vigentes: una fila por prueba y un comando por fila.
> El resultado vive en el `MANIFEST.md` de cada test, no aquí.
> La evidencia se guarda en `source_code/evidence/dashboard/rtmap/`.

## Host / offline

| ID | Criterio | Comando | Esperado | Evidencia | Estado |
|---|---|---|---|---|---|
| R1 | Parser RTMAP: modelo, válido/`valid=0`/ausente, hex, truncado, coherencia, huérfanas, prefijos binarios, RTMAP tras bloques SRAM | `python3 tools/debug_log.py --self-test` | `debug_log self-test: PASS (N/N)` | [R1](../../../evidence/dashboard/rtmap/F1/R1/MANIFEST.md) | pass |
| R2 | Dashboard RTMAP: 3 paneles al final, resumen, mapa/profile/tabla, fallback sin puntos, cap 64 vs split completo, sin RTMAP intacto, tema/leyendas, ≤20 MiB | `python3 tools/plot_debug_dashboard.py --self-test` | `plot_debug_dashboard self-test: PASS (N/N)`; `--png` solo PNG combinado y `--png-split` opt-in | [R2](../../../evidence/dashboard/rtmap/F1/R2/MANIFEST.md) | pass (F1 0af6539) |
| R3 | Entrypoint/verify: fixture raw, filtrado con aviso `rtmap_absent`, `--raw`, `--split --png` (SVG split + PNG combinado), checks `rtmap.*`, mutaciones, resumen sin cambios | `python3 tools/robotracer_overlay.py --self-test` | `robotracer_overlay self-test: PASS (N/N)`; `--png` no exige PNG de split; `--png-split` opt-in | [R3](../../../evidence/dashboard/rtmap/F1/R3/MANIFEST.md) | pass (F1 0af6539) |
| R4 | E2E fixture RTMAP: default + `--split --png` + verify; 3 SVG `rtmap-*`, resumen/avisos, ≤20 MiB | `tools/verify_dashboard.sh rtmap evidence/dashboard/rtmap/F1/R4 evidence/dashboard/rtmap/F1/R4/artifacts` | `VERIFY: PASS (rtmap)`; `VERIFY: PASS` con checks `rtmap.*`; 12 SVG en split + PNG combinado (sin PNG de split) | [R4](../../../evidence/dashboard/rtmap/F1/R4/MANIFEST.md) | pass (F1 0af6539) |
| R5 | Regresión sin RTMAP: `debug_stream.txt` (9 paneles exactos, `data-rtmap=absent`), filtrado, `--raw`, `--no-dashboard`, overlay y `verify_overlays.sh e2e` intactos | `tools/verify_dashboard.sh all evidence/dashboard/rtmap/F1/R5` | `VERIFY: PASS (all)`; `data-rtmap=absent`; 9 paneles; avisos `filtered_input`/`rtmap_absent`; overlay suite PASS | [R5](../../../evidence/dashboard/rtmap/F1/R5/MANIFEST.md) | pass |
| R6 | Gate del proyecto | `./tools/gate.sh` | `SUCCESS`; firmware sin cambios | [R6](../../../evidence/dashboard/rtmap/F1/R6/MANIFEST.md) | pass |

Índice de evidencia F1: [MANIFEST.md](../../../evidence/dashboard/rtmap/F1/MANIFEST.md).

`host` de `verify_dashboard.sh` ejecuta R1–R3 y la regresión de compatibilidad;
`e2e` ejecuta R4 sobre el fixture sin RTMAP; `all` ambos; el modo `rtmap` ejecuta
R4 con `tools/fixtures/rtmap_stream.txt`. R1–R3 también se lanzan por separado
con los comandos de la tabla.

> **Nota histórica F1 (`0af6539`):** R2–R4 enlazan snapshots de F1 con
> `rtmap-sectors-bars` (barras/step): 13 paneles (9 base + 4 RTMAP), 13 SVG +
> 13 PNG en split, R2 212/212, R3 146/146 y R4 4 `rtmap-*` / 13+13. No se
> reescriben esos artefactos. El set final F2 es table-only (`rtmap-map`,
> `rtmap-profile`, `rtmap-sectors-table`): 12 paneles sin barómetro / 17 con
> barómetro debug, split 12/17 SVG y 0 PNG de split salvo `--png-split`;
> self-tests actuales 54/54, 194/194 y 155/155. Regenerar R2–R4 desde su
> commit: `git worktree add /tmp/rtmap-f1 0af6539` y los comandos R2–R4 en
> `/tmp/rtmap-f1/source_code`.

## Bench

| ID | Criterio | Comando | Esperado | Evidencia | Estado |
|---|---|---|---|---|---|
| S1 | Primera vuelta real OPR con `DEBUG_SRAM` y RTMAP válido (waiver usuario 2026-12-15) | `tools/bench/S1.sh --require-rtmap --feature-label rtmap_dashboard --output evidence/dashboard/rtmap/F2/S1` | `waived`: sin captura OPR; set vigente base+RTMAP 12 paneles (17 con barómetro debug), split 12/17 SVG (PNG por panel opt-in) | [HISTORY](./HISTORY.md) | waived |
| S2 | Primera vuelta real exotic con `DEBUG_SRAM` y RTMAP válido, revalidada desde el raw | `tools/bench/S2.sh --from-file evidence/dashboard/rtmap/F2/S2/exotic-20261215-164454-raw.txt --require-rtmap --feature-label rtmap_dashboard --output evidence/dashboard/rtmap/F2/S2` | `PASS`; `data-rtmap=valid` (921 pts, 26 sectores); 17 paneles; 17 SVG en split; PNG combinado; `--verify-artifacts --png` PASS (50 checks); ≤20 MiB; `heading_mismatch` (bug firmware aparte); overlay `quality=fail` waived por el usuario (odometría sin afinar, arranque/parada START/END) | [S2](../../../evidence/dashboard/rtmap/F2/S2/MANIFEST.md) | pass |

F2 cerrada 2026-12-15: S2 (exotic) `pass` revalidando el raw
`exotic-20261215-164454-raw.txt` con `--from-file` (sin robot ni config); S1
(OPR) queda `waived` por decisión explícita del usuario (2026-12-15), sin
captura ni manifiesto S1. El set RTMAP vigente es de 3 paneles (mapa, perfil y
tabla de sectores; sin barras/step): 12 paneles sin barómetro / 17 con barómetro
debug, con split de 12/17 SVG. El usuario acepta el `quality=fail` del overlay
de S2 (odometría sin afinar, arranque/parada en START/END) como waiver, igual
que en `debug_dashboard`; el criterio S2 del dashboard sigue `pass`.

## Procedimiento

### Host / offline — R1–R6 (F1)

1. `python3 tools/debug_log.py --self-test` → guardar `run.txt` en
   `source_code/evidence/dashboard/rtmap/F1/R1/`.
2. `python3 tools/plot_debug_dashboard.py --self-test` → `.../R2/run.txt`.
3. `python3 tools/robotracer_overlay.py --self-test` → `.../R3/run.txt`.
4. `tools/verify_dashboard.sh rtmap evidence/dashboard/rtmap/F1/R4
   evidence/dashboard/rtmap/F1/R4/artifacts` → `rtmap.txt` + artefactos.
5. `tools/verify_dashboard.sh all evidence/dashboard/rtmap/F1/R5` →
   `host.txt`, `e2e.txt`, `H4/`, `H5/`; debe dar `VERIFY: PASS (all)`.
6. `./tools/gate.sh | tee evidence/dashboard/rtmap/F1/R6/gate.txt`; debe dar
   `SUCCESS` y `git diff main -- src include` vacío. Rellenar cada `MANIFEST.md`
   con comando, commit, MD5 y resultado.

### S1 / S2 — Primer raw real con RTMAP (F2)

Precondiciones: robot y pista; firmware de `main` (ya imprime RTMAP en
`DEBUG_SRAM`, `src/debug.c:287-295`) y **mapa Robotracer válido guardado en
EEPROM** por una pasada EXPLORE completada (`rt_map_save`, `src/robotracer.c:84-90`;
carga con comprobación de CRC/calibración, `src/robotracer_map.c:248-267`).
Para el dashboard completo de 12/17 paneles (barómetro opcional con debug), `LOG_DEBUG_ENABLED=1` en
`include/config.h:69` es un cambio local y temporal que se revierte antes del
gate y no se commitea; UART 115200 8N1 (`src/setup.c:56-62`).

1. `tools/bench/S1.sh --dry-run --require-rtmap --feature-label rtmap_dashboard
   --output evidence/dashboard/rtmap/F2/S1` (o `S2.sh`) imprime los pasos y el
   comando; no abre puerto ni toca el robot.
2. **Power cycle** del robot con la pista alimentada; déjalo fuera de la línea
   de salida hasta que la captura esté escuchando.
3. **Lanza primero la captura** con el script (sin `--dry-run`): abre el puerto
   y espera `# overlay,status=waiting`; no lo abras a mano.
4. Coloca el robot en la línea de salida y arma la vuelta/EXPLORE. Al arrancar,
   `sram_format()` vacía la SRAM (`src/main.c:38`) pero no la EEPROM del mapa;
   completa la vuelta y espera a que el robot guarde el mapa (LED verde de
   `robotracer_save_map`, `src/robotracer.c:84-90`).
5. Con la captura escuchando y el robot detenido, dispara el volcado por el menú
   real: `MODE_DEBUG = 1` (`src/menu_configs.c:4`), valor `1` = `DEBUG_SRAM`
   (`include/debug.h:19`); navega con MODE/UP/DOWN (`src/menu_configs.c:58-69,
   98-132`) y mantén MODE >200 ms para lanzar el volcado (`src/menu_configs.c:
   98-132`). El dump imprime bloques SRAM y después `rt_map_print()`
   (`src/debug.c:287-295`); LED verde al volcar (`src/debug.c:285`).
6. `main` no emite `# dump,end`: la captura termina por idle/timeout. Si no hay
   LED verde, `RTMAP valid=0` o `rows=0`/timeout, el volcado o el mapa se
   perdieron: repite desde el power cycle con mapa válido.
7. El script muestra por consola (tee de stderr) y guarda en `run.txt` el
   progreso `# dashboard,stage=combined|split,panel=N/total,name=...|done`.
   `--png` genera solo el PNG combinado; los SVG de split van con `--split` y
   los PNG por panel son opt-in con `--png-split` (también con
   `--no-dashboard --split --png-split`, sin combinado).
8. El script ejecuta `robotracer_overlay.py --verify-artifacts --dashboard
   --split-dir --png`, exige `data-rtmap=valid`, el subconjunto base+RTMAP
   (12 paneles; 17 con barómetro), split 12/17 SVG y ≤20 MiB, y escribe
   `source_code/evidence/dashboard/rtmap/F2/ID/MANIFEST.md` + `run.txt`.
   `heading_mismatch` es un bug de firmware aparte (`src/robotracer_map.c:198`,
   escala 10x de cabecera), no se corrige en esta rama.
9. Revalidación desde raw existente (sin robot ni `LOG_DEBUG_ENABLED=1`):
   `tools/bench/S2.sh --from-file PATH --require-rtmap --feature-label
   rtmap_dashboard --output DIR` (o `S1.sh`) omite puerto/config, regenera
   `.txt`/overlay/dashboard SVG+PNG/SVG de split y escribe `run.txt` +
   `MANIFEST.md`. Si la captura original se cortó en el render, conserva el raw
   y retira los artefactos incompletos.
10. Si no llega el marcador final o el assert falla, el script sale distinto de
    0 y conserva la captura para diagnóstico. Sin robot/pista, el usuario concede
    waiver y se registra sin captura.

Los pasos físicos detallados y la navegación real viven en el código citado; no
se copian aquí. Un test `host` no evidencia un criterio `bench`.

# BENCH — Dashboard de debug del volcado completo

> Rama: `feat/debug-dashboard` · Base: `main@83dfa1f` · Actualizado: 2026-12-08
> Tarjeta de pruebas vigentes: una fila por prueba y un comando por fila.
> El resultado vive en el `MANIFEST.md` de cada prueba, no aquí.
> La evidencia se guarda en `source_code/evidence/dashboard/`, no en
> `.work/features/debug_dashboard/evidence/`.

## Host / offline

| ID | Criterio | Comando | Esperado | Evidencia | Estado |
|---|---|---|---|---|---|
| H1 | Parser: bloques, inventario, selección, truncados, `line_offset` | `python3 tools/debug_log.py --self-test` | `debug_log self-test: PASS (N/N)` | [host](../../../evidence/dashboard/F1/host.txt) | pass |
| H2 | Dashboard: paneles, unidades, decimación corta/larga, split, PNG, ≤20 MiB | `python3 tools/plot_debug_dashboard.py --self-test` | `plot_debug_dashboard self-test: PASS (N/N)` | [host](../../../evidence/dashboard/F1/host.txt) | pass |
| H3 | Entrypoint: raw, flags, nombres, resumen, código 4, verify | `python3 tools/robotracer_overlay.py --self-test` | `robotracer_overlay self-test: PASS (N/N)` | [host](../../../evidence/dashboard/F1/host.txt) | pass |
| H4 | E2E fixture: default + `--split --png` + `--no-dashboard` + verify; suite de overlays intacta | `tools/verify_dashboard.sh e2e evidence/dashboard/F1 evidence/dashboard/F1/H4` | `VERIFY: PASS (e2e)`; SVG/PNG parseables, paneles exactos, ≤20 MiB; `verify_overlays.sh e2e` PASS en temporal | [e2e](../../../evidence/dashboard/F1/e2e.txt), `H4/` | pass |
| H5 | Compatibilidad: filtrado, `--raw`, `--no-dashboard`, overlay intacto | `tools/verify_dashboard.sh host evidence/dashboard/F1` | `VERIFY: PASS (host)`; aviso `filtered_input`, panel set de odometría | [host](../../../evidence/dashboard/F1/host.txt), `H5/` | pass |
| H6 | Gate del proyecto | `./tools/gate.sh` | `SUCCESS` | [gate](../../../evidence/dashboard/F1/gate.txt) | pass |
| H7 | F1b: tema oscuro (fondo/axes `#000000`, textos, rejilla/spines, contraste, PNG/SVG opacos, split) | `python3 tools/plot_debug_dashboard.py --self-test` | `PASS`; grupo `H7 theme`; fondo `#000000`, series ≥3:1, textos ≥4.5:1, alfa 1 | [host](../../../evidence/dashboard/F1b/host.txt) | pass |
| H8 | F1b: cabecera/título `Debug Dashboard: pista · YYYY-MM-DD HH:MM:SS`, inventario ≤3 líneas, capitalización, sin solape | `python3 tools/plot_debug_dashboard.py --self-test` y `python3 tools/robotracer_overlay.py --self-test` | `H8 header`; título/timestamp; `Bloques:`/`Muestras:`/`Decimación:`; hueco ≤0.35 in; `top≥0.93`, `hspace≤0.36` | [host](../../../evidence/dashboard/F1b/host.txt) | pass |
| H9 | F1b: leyendas/estadísticas fuera a la derecha; bbox fuera del axes y dentro de la figura, sin solape, `↓/↑/x̄` con unidades, PWM twin, sin caja opaca, split | `python3 tools/plot_debug_dashboard.py --self-test` | `H9 legend`; `x0≥ax.x1`, `x1≤fig.x1`, intersección 0; 3 entradas en `pwm` | [host](../../../evidence/dashboard/F1b/host.txt) | pass |
| H10 | F1b: sin eje de distancia; paneles/decimación/verify sin regresión | `python3 tools/plot_debug_dashboard.py --self-test && tools/verify_dashboard.sh all evidence/dashboard/F1b/regression` | `H10 layout`; sin `distancia (m)`/`twiny`; 9 paneles; decimación; `VERIFY: PASS (all)`; overlays e2e PASS | [regression](../../../evidence/dashboard/F1b/regression/host.txt) | pass |
| H11 | Gate del proyecto F1b | `./tools/gate.sh` | `SUCCESS`; firmware sin cambios | [gate](../../../evidence/dashboard/F1b/gate.txt) | pass |

`host` ejecuta H1–H3 y H5 y escribe `host.txt` con secciones `## H1`…`## H5`.
`e2e` ejecuta H4 y escribe `e2e.txt` + `H4/` (default, split, nodash). H1–H3
también se pueden lanzar por separado con los comandos de la tabla.

## Bench

| ID | Criterio | Comando | Esperado | Evidencia | Estado |
|---|---|---|---|---|---|
| S1 | Una vuelta real en la pista OPR con raw | `tools/bench/S1.sh` | `PASS`; dashboard completo, `--verify-artifacts --dashboard --split-dir --png` OK; ≤20 MiB | [waiver](./HISTORY.md) | waived (usuario, 2026-12-08; sin captura OPR) |
| S2 | Una vuelta real en la pista exotic con raw | `tools/bench/S2.sh` | ídem | [MANIFEST](../../../evidence/dashboard/F2/S2/MANIFEST.md) | pass (overlay quality waived) |

S1/S2 están listos en F2 (`--dry-run` no abre puerto; el script exige
`LOG_DEBUG_ENABLED 1` sin tocar firmware). Sin robot/pista o sin raw real, F2
queda `pendiente`/`bloqueada` y solo se cierra con waiver explícito del usuario.
S2 está `pass (overlay quality waived)`: el raw `exotic-20261208-203700-raw.txt` se
revalidó sin recapturar con el parser corregido (9 paneles, `VERIFY: PASS
(42 checks)`); el `quality=fail` del overlay se acepta por odometría sin afinar y
arranque/parada en START/END. S1 (opr) queda **waived** por el usuario
(2026-12-08) sin captura; el motivo se documenta en `HISTORY.md`.
El dump se dispara al **completar la vuelta**, no al armarla: `sram_format()` en
`src/main.c:38` vacía la SRAM al arrancar. LED verde al volcar (`src/debug.c:112`);
sin LED tras el MODE largo o con `rows=0`/timeout, el dump se perdió y toca power
cycle.

## Procedimiento

### Host / offline — F1 (cerrada)

1. `tools/verify_dashboard.sh host evidence/dashboard/F1` y
   `tools/verify_dashboard.sh e2e evidence/dashboard/F1 evidence/dashboard/F1/H4`
   escriben `host.txt`/`e2e.txt` + `H4/` sin tocar F1d.
2. `./tools/gate.sh | tee evidence/dashboard/F1/gate.txt`.
3. Rellenar `MANIFEST.md` y revisar `data-panels`, títulos/unidades, stats,
   decimación, `nan` y tamaño ≤20 MiB.

### Host / offline — F1b

1. `python3 tools/plot_debug_dashboard.py --self-test | tee evidence/dashboard/F1b/host.txt`;
   revisar los grupos `H7 theme`, `H8 header`, `H9 legend` y `H10 layout`.
2. Regresión H10 sin pisar `host.txt`:
   `tools/verify_dashboard.sh all evidence/dashboard/F1b/regression`; debe dar
   `VERIFY: PASS (all)` y ejecutar `verify_overlays.sh e2e` en temporal.
3. Gate H11: `./tools/gate.sh | tee evidence/dashboard/F1b/gate.txt`.
4. Rellenar `source_code/evidence/dashboard/F1b/MANIFEST.md` y revisar a ojo: fondo
   `#000000`, título con timestamp, inventario ≤3 líneas, leyenda fuera sin
   tapar series, sin `distancia (m)`, `pwm` con PWM y V, split igual.

### S1 / S2 — Bench real (F2, scripts listos)

Precondiciones: robot y pista; build con `LOG_DEBUG_ENABLED=1` en
`include/config.h:69` (cambio local y temporal; se revierte antes del gate y no se
commitea) para que el volcado traiga control_debug/odometry_debug. UART 115200 8N1
(`src/setup.c:56-62`).

1. `tools/bench/S1.sh --dry-run` (o `S2`) imprime los pasos y el marcador esperado;
   no toca el robot.
2. **Power cycle** del robot con la pista alimentada; déjalo **fuera** de la línea
   de salida hasta que la captura esté escuchando.
3. **Lanza primero la captura** sobre el puerto (el script abre el puerto, no lo
   abras a mano): `robotracer_overlay.py --port /dev/ttyACM0 --baud 115200
   --track <pista> --raw --png --split --timeout 300 --idle-timeout 10`. Espera el
   mensaje `# overlay,status=waiting` antes de continuar; si no aparece, no hay
   captura escuchando y el volcado se perdería.
4. Coloca el robot en la línea de salida y arma la carrera. Al arrancar,
   `sram_format()` vacía la SRAM (`src/main.c:38`), así que **no dispares el
   dump todavía**: el volcado debe hacerse cuando la vuelta haya terminado.
5. Completa la vuelta con la captura escuchando. Al terminar (robot detenido en
   meta), menú real: `MODE_DEBUG = 1` (`src/menu_configs.c:4`), valor `1` =
   `DEBUG_SRAM` (`include/debug.h:19`). Navegar con MODE/UP/DOWN
   (`src/menu_configs.c:92-125`); mantener MODE >200 ms dispara el volcado
   (`src/menu_configs.c:98-110`), que imprime control, control_debug, odometría,
   odometría_debug y macroarray (`src/debug.c:113-119`).
6. **LED de captura:** al volcar, `debug_from_config` enciende el RGB en verde
   (`set_RGB_color(0, 50, 0)`, `src/debug.c:112`); si tras el MODE largo no hay
   LED verde, el volcado no arrancó. `main` **no** emite `# dump,end`: la captura
   termina por idle/timeout, así que el script debe seguir esperando hasta que
   devuelva el resumen. Si sale por timeout con `rows=0`, el dump se perdió
   (repower cycle y repetir desde el paso 2).
7. El script ejecuta `--verify-artifacts --dashboard --split-dir --png`, comprueba
   los paneles esperados (incluidos pwm, wheel-speed y slip-gyro con el perfil
   debug), el tamaño ≤20 MiB, y escribe `source_code/evidence/dashboard/F2/<ID>/MANIFEST.md`.
8. Si no hay marcador final o el assert falla, el script sale distinto de 0; la
   captura se conserva para diagnóstico.

Los pasos físicos detallados y la navegación del menú viven en el código citado;
no se copian aquí. Sin robot, `bench` queda `pendiente` o `bloqueado`; un test
`host` no evidencia un criterio `bench`.

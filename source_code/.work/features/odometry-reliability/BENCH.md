# BENCH — Fiabilidad de odometría/EKF en pista exotic

> Rama: `feat/odometry-reliability` · Base: `main@26edea9` · Actualizado: 2026-12-20
> Tarjeta de pruebas vigentes: una fila por prueba y un comando por fila.
> El resultado vive en el `MANIFEST.md`/`FINAL.md` de la evidencia, no aquí.
> Evidencia vigente: [FINAL](../../../evidence/odometry-reliability/FINAL.md) y
> [D21](../../../evidence/odometry-reliability/D21/MANIFEST.md) (creada en la
> consolidación; el resto de evidencia histórica se eliminó en la limpieza).

## Host / gate

| ID | Criterio | Comando | Esperado | Evidencia |
|---|---|---|---|---|
| D21-HOST | D21 START físico −47 mm: `odometry_set_pose` solo pose (bias/P/filtros/reset intactos), `robotracer_start_map` reset+set_pose(−47,0,0), 1.ª muestra RTMAP x=−47, `# map,begin frame=start_mark/start_x=-47`, tools auto-detectan 0 vs legacy 47 y override explícito, sin doble offset; tests host y self-tests | `tools/verify_odometry_reliability.sh host evidence/odometry-reliability/D21` | `VERIFY: PASS (host)`; `odometry_pose_test` 12/12+5/5+source checks; `reconstruct` 66/66; `track_fidelity` 19/19; `compare_rtmap_svg` 13/13; `plot_odometry_track` 86/86; `robotracer_overlay` 159/159; `LOG_DEBUG_ENABLED=0`; config 69.490/125.640; sin robot/EEPROM; `validation_pass=false` | [D21](../../../evidence/odometry-reliability/D21/MANIFEST.md) |
| D21-GATE | Gate producción tras limpieza de firmware/tools, `LOG_DEBUG_ENABLED=0`, D21 incluida y sin instrumentación D26–D29/gyro_bench/gyro_acq/override | `./tools/gate.sh` | `SUCCESS`; `LOG_DEBUG_ENABLED=0`; ELF MD5 `cfcfb79359ef23fb70dafbfbad784e32`; BIN `31222d4ec8bbb8bb61c6e9f2203992b8`; RAM 95676/131072 B; Flash 70996/786432 B; sin warnings; no implica PASS F3/D11/F2-B | [D21](../../../evidence/odometry-reliability/D21/MANIFEST.md) |
| FINAL | Consolidación final de la rama para squash: limpieza de evidencia/tools experimentales y gate final | `./tools/gate.sh`; `tools/verify_odometry_reliability.sh host evidence/odometry-reliability/D21` | `SUCCESS` sin warnings; `LOG_DEBUG_ENABLED=0`; MD5/RAM/Flash arriba; `VERIFY: PASS (host)`; evidencia vigente solo `FINAL.md` + `D21/`; `validation_pass=false`/`closure_pass=false` | [FINAL](../../../evidence/odometry-reliability/FINAL.md) |

## Procedimiento

### Host / offline

1. Desde `source_code`, comprobar `include/config.h:69` `LOG_DEBUG_ENABLED 0` y
   defaults 69.490/125.640 (`include/config.h:24-25`); sin tocar EEPROM
   (125.64 intacta) ni calibración.
2. Ejecutar `tools/verify_odometry_reliability.sh host evidence/odometry-reliability/D21`
   (`VERIFY: PASS (host)`): comprueba metadatos `# dump,begin`/`# map,begin`/
   `# dump,end`, `flush_ok`, bloques, parseo legacy 47 y D21 `frame=start_mark`
   → offset 0, self-tests de tools y regresiones host; `records=0` no es
   criterio.
3. Ejecutar `./tools/gate.sh` y registrar salida literal, RAM/Flash y MD5 del
   ELF/BIN en la evidencia (`D21/gate.txt`, `D21/md5.txt`, `FINAL.md`);
   `LOG_DEBUG_ENABLED=0` y sin warnings.
4. Sin `MANIFEST.md`/evidencia final el resultado es `pending`/`blocked`, nunca
   `pass`; no se declaran PASS de validación sin captura y decisión del
   usuario.

### Bench — validación D21/F3 pendiente (sin captura ejecutada todavía)

Precondiciones: pista `exotic`, robot y LiPo cargado por vuelta; build con
`LOG_DEBUG_ENABLED=1` local y temporal en `include/config.h:69`, revertido a
`0` antes del gate y no commiteado; sin cambiar pista/marcas/calibración/
geometría/firmware/PID; sin override de separación en el firmware final;
registrar MD5 del firmware flashado, calibración runtime
(`wheel_scale_x100=6949`, `wheel_sep_x100=12564`), voltajes y hash del raw.
Una vuelta por LiPo, misma marca física de START y mismo binario/MD5.

1. `tools/bench/B1.sh --dry-run ...` (o `--help`) imprime los pasos físicos y
   comandos sin abrir el puerto; el wrapper común es
   `tools/bench/_odometry_bench.sh` (`--from-file`, `--output`, `--firmware`,
   `--start-mark`). La captura real se lanza antes de armar con
   `python3 tools/robotracer_overlay.py --raw --no-dashboard --track exotic
   --output-dir DIR` (115200 8N1, `src/setup.c:58-67`); no abrir el puerto a
   mano.
2. Boot: `sensors_calibration(false)` espera MODE (`src/main.c:30`,
   `src/sensors.c:193-207`); MODE >200 ms alterna RUN/CONFIG
   (`src/menu_run.c:147-160`, `src/menu.c:23-29`); menú RUN real
   (`src/menu_run.c:113-161,207-223`, `include/menu_run.h:12-19,36-40`):
   `SPEED_EXPLORE` 2000 mm/s/fan 20 % (`src/kinematics.c:23-36`),
   `RUN_ROBOTRACER`, RC5 START (`src/rc5.c:81-85`) y espera de salida
   (`src/main.c:38-52`).
3. Completa START→END (`src/robotracer.c:70-95,151-199`); con captura
   escuchando, `DEBUG_SRAM`: MODE >200 ms entra a CONFIG
   (`src/menu_run.c:147-160`), MODE corto cicla
   (`src/menu_configs.c:107-140`), encoder izquierdo ±10 mm
   (`src/buttons.c:27-35`) hasta value 1 = DEBUG_SRAM, SELECT >50 ms
   (`src/buttons.c:42-44`) emite `# dump,begin`/`# map,begin`/bloques/RTMAP/
   `# dump,end` (`src/debug.c:290-316`). Si no llega `# dump,end`, repetir
   desde power cycle.
4. El wrapper valida `# dump,begin` línea 1, `# map,begin valid=1` con
   `frame=start_mark`/`start_x_mm=-47.00`, `# dump,end`, `log_debug=1`,
   `dropped=0`, `flush_ok`, ventana START→END, calibración 6949/12564, MD5 y
   extrae voltajes/JSON/`MANIFEST.md`; con captura nueva espera offset 0 sin
   doble corrección (`start_offset_zero`/`map_start_pose_neg47`), con captura
   legacy 47 (`start_offset_47`). La validación D21 en pista y F3 requieren
   decisión/captura nueva no ejecutada; no hay PASS de pista ni F3/D11.

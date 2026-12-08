# MANIFEST — debug_dashboard F2 — S2 (exotic)

> Captura real de `tools/bench/S2.sh` (raw `exotic-20261208-203700-raw.txt`),
> **revalidada sin recapturar** con el parser corregido (`21b2447`).
> Commit de captura original: `a40550b`; commit de la revalidación: `21b2447`.
> Resultado: **PASS (dashboard 9 paneles)**; overlay `quality=fail` aceptado por
> el usuario como waiver (odometría sin afinar y arranque/parada en START/END).

| Test | Comando | Commit | MD5 | Resultado | Ficheros |
|---|---|---|---|---|---|
| S2 | `python3 tools/robotracer_overlay.py --verify-artifacts evidence/dashboard/F2/S2/exotic-20261208-205105.txt evidence/dashboard/F2/S2/exotic-20261208-205105-overlay.svg --min-rows 100 --dashboard evidence/dashboard/F2/S2/exotic-20261208-205105-dashboard.svg --split-dir evidence/dashboard/F2/S2/exotic-20261208-205105-panels --png` | `21b2447` | `4586dbf176d0871def93aeea5d80c536` | PASS; 9 paneles (`battery`/`pwm` incluidos), `VERIFY: PASS (42 checks)`; overlay `quality=fail` waiver | `exotic-20261208-205105.txt` `exotic-20261208-205105-overlay.svg` `exotic-20261208-205105-dashboard.svg` `exotic-20261208-205105-dashboard.png` `exotic-20261208-205105-panels/` `exotic-20261208-203700-raw.txt` `run-revalidado.txt` |

## Verificación

```text
python3 tools/robotracer_overlay.py --verify-artifacts evidence/dashboard/F2/S2/exotic-20261208-205105.txt evidence/dashboard/F2/S2/exotic-20261208-205105-overlay.svg --min-rows 100 --dashboard evidence/dashboard/F2/S2/exotic-20261208-205105-dashboard.svg --split-dir evidence/dashboard/F2/S2/exotic-20261208-205105-panels --png
VERIFY: PASS (42 checks, rows=1976)
```

## Notas

- **Revalidado desde raw con parser corregido:** el raw real arranca con bytes
  binarios pegados a la cabecera `control_debug`; `debug_log.py` ahora limpia
  controles/`U+FFFD`, recorta desde `t,`/marcadores y tolera prefijos basura en
  filas. Se recuperan `control_debug` (5233) y `odometry_debug` (1976).
- **9 paneles:** `pose,linear-speed,wheel-speed,angular-speed,line-offset,
  battery,pwm,slip-gyro,heading`; dashboard 1 116 989 B (<20 MiB), sin `nan`, sin
  `#ffffff`, sin `distancia (m)`.
- **Waiver de overlay:** el usuario acepta `quality=fail` del overlay (D33) por
  odometría sin afinar y arranque/parada en START/END. El criterio S2 del
  dashboard sí pasa con los 9 paneles.
- `run.txt` original (pre-fix, 7 paneles/FAIL) se conserva; la revalidación está
  en `run-revalidado.txt`. Este log conserva las rutas `/tmp/opencode/f2-s2-fix`
  de la ejecución original; la verificación reproducible usa las rutas
  versionadas de arriba. Los artefactos `exotic-20261208-203700-*` quedan como
  históricos pre-fix.
- **Límite aceptado:** el raw real de S2 solo contiene `control_debug` y
  `odometry_debug` (sin control/odometría light ni macroarray); los 9 paneles
  salen completos, pero la lectura de los 5 bloques se valida por fixture
  (H1–H5), no por esta captura.
- MD5 del dashboard `4586dbf1…`; PNG `51b37f99…`; overlay `4a7b2f2c…`; txt
  `30f0ba01…`; panels agregado `3c350bdb…`; raw `22eca70f…`.
- Gate F2 con `LOG_DEBUG_ENABLED 0` restaurado: `SUCCESS` (7220/58792),
  `evidence/dashboard/F2/gate.txt` (MD5 `ebb21763…`).
- S1 (opr) no se toca: sigue pendiente de captura real.

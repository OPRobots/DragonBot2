# MANIFEST — rtmap_dashboard F1 — R6 (gate)

> Evidencia del gate del proyecto. Commit: `0af6539`.
> Resultado: **SUCCESS**; firmware sin cambios (`git diff main -- src include` vacío).

| Test | Comando | Commit | MD5 | Resultado | Ficheros |
|---|---|---|---|---|---|
| R6 | `./tools/gate.sh` | `0af6539` | `effbd4fc3d39076f4ea4a0fa9a39db8c` | `SUCCESS`; RAM 95640 B / Flash 69372 B; `LOG_DEBUG_ENABLED 0` | `gate.txt` |

## Notas

- Gate ejecutado con `include/config.h` en `LOG_DEBUG_ENABLED 0` (valor de `main`).
- MD5 de R6 = `md5sum evidence/dashboard/rtmap/F1/R6/gate.txt`.

# MANIFEST — rtmap_dashboard F1 — R3 (entrypoint/verify)

> Evidencia host de `tools/robotracer_overlay.py`. Commit: `0af6539`.
> Resultado: **PASS** — `robotracer_overlay self-test: PASS (146/146)`.

| Test | Comando | Commit | MD5 | Resultado | Ficheros |
|---|---|---|---|---|---|
| R3 | `python3 tools/robotracer_overlay.py --self-test` | `0af6539` | `45d625fe0729e72592a3464fd2b757a6` | `robotracer_overlay self-test: PASS (146/146)`; filtro RT fuera de `.txt`/dentro de `raw`, `rtmap_absent`, split 13, verify 52 checks, verify fallback sin puntos y solo puntos, RTMAP+barómetro 18 paneles (52 checks) y mutaciones `rtmap_*` | `run.txt`, `barometer-18.txt` |

## Notas

- El resumen stdout conserva su formato; capturas sin RTMAP mantienen 9 paneles
  y `data-rtmap=absent`.
- `barometer-18.txt` (MD5 `2c2ad83207f0802bcea72e82eeec39b9`): captura sintética
  RTMAP + `barometer_debug` → 18 paneles, `data-rtmap=valid`, `VERIFY: PASS (52
  checks)` con split y PNG.
- MD5 de R3 = `md5sum evidence/dashboard/rtmap/F1/R3/run.txt`.

# MANIFEST — rtmap_dashboard F1 — R1 (parser)

> Evidencia host de `tools/debug_log.py`. Commit: `0af6539`.
> Resultado: **PASS** — `debug_log self-test: PASS (54/54)`.

| Test | Comando | Commit | MD5 | Resultado | Ficheros |
|---|---|---|---|---|---|
| R1 | `python3 tools/debug_log.py --self-test` | `0af6539` | `ba5fc3e377d0f2a25c379ab39ea0811b` | `debug_log self-test: PASS (54/54)`; RTMAP fixture válido, valid=0/ausente/vacío, hex, truncado, coherencia, huérfanas, prefijos binarios, macroarray abierto, solo puntos y cabecera corrupta (`invalid_header`) | `run.txt` |

## Notas

- Fixture `tools/fixtures/rtmap_stream.txt`: 6 sectores de los 4 tipos, 120 puntos,
  flags hex, `warnings=-`, 13 paneles al final; `valid=0` no añade paneles.
- Solo puntos (`sectors=0`) añade `rtmap-map`/`rtmap-profile`; `length_mm=abc`
  genera `invalid_header` sin lanzar.
- MD5 de R1 = `md5sum evidence/dashboard/rtmap/F1/R1/run.txt`.

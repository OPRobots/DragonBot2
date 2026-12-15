# MANIFEST — rtmap_dashboard F1 — R5 (regresión sin RTMAP)

> Evidencia host/e2e de `tools/verify_dashboard.sh all`. Commit: `0af6539`.
> Resultado: **PASS** — `VERIFY: PASS (all)`; `verify_overlays.sh e2e` PASS.

| Test | Comando | Commit | MD5 | Resultado | Ficheros |
|---|---|---|---|---|---|
| R5 | `tools/verify_dashboard.sh all evidence/dashboard/rtmap/F1/R5` | `0af6539` | `54766d400044dc71edddad25d8bfb4f3` (host) · `f359bdeddace32f5f7b1aa1dc9b02bf4` (e2e) | `VERIFY: PASS (all)`; 9 paneles exactos, `data-rtmap=absent`, avisos `filtered_input`/`rtmap_absent`; overlay suite intacta | `host.txt`, `e2e.txt`, `H4/`, `H5/`, `verify_overlays_e2e.txt` |

## Notas

- Capturas sin RTMAP conservan el mismo set de paneles/checks; `verify_overlays.sh
  e2e` en temporal: `VERIFY: PASS (e2e)` (MD5 `b94902c92db19a70194e03902244feb2`).
- MD5 de R5 = `md5sum evidence/dashboard/rtmap/F1/R5/host.txt` y `e2e.txt`.

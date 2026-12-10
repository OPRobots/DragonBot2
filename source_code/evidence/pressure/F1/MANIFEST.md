# MANIFEST — presión de succión F1 (driver BMP280 raw y demo)

> Evidencia de `feat/suction_pressure` para F1. El proyecto guarda la evidencia
> en `source_code/evidence/` (misma convención que `dashboard`/`overlays`);
> `workspace.py evidence` la generaría bajo `.work/features/<slug>/evidence/`,
> así que este manifiesto es manual.
> Commit de código bajo prueba: `8986fca` (fase F1).
> H1 corresponde al build C `8986fca`; H2 al harness `5396081` (`host.txt`
> `PASS (33/33)`; en `8986fca` era `27/27`).
> Fecha: 2026-12-10.

| Test | Comando | Commit | MD5 | Resultado | Ficheros |
|---|---|---|---|---|---|
| H1 | `./tools/gate.sh` | `8986fca` (F1) | `b02529231d034fd4db473ca1e081199d` | `SUCCESS`; build limpio completo (harness Python, C sin cambios); RAM 7276 B / Flash 60624 B | `gate.txt` |
| H2 | `python3 tools/bench/_pressure_bench.py --self-test` | `5396081` (harness) | `2806c3854d078a0badbf86e8dc730328` | `PASS (33/33)`; parser del fixture, `BMP INIT/CAL/CFG`, ventanas, `BMP OFF`, timing, |Δadc_p| sin dirección, ventana estable (rampa ignorada) y mutaciones | `host.txt` |
| P1 | `tools/bench/P1.sh` | `8986fca` | `49508addd0d7e2969764c25f818742be` | `PASS` de magnitud: init/cal/CFG, ventanas 39/137 estables de 176, `BMP OFF`, `|Δadc_p|` 3416,7 (σ OFF 3,56), SPI 14,8 µs, update 15,2 µs | `P1/` (captura, summary, run, upload, gdb, pressure-offline) |

## Banco P1

- Instrumento: `tools/bench/_pressure_bench.py` (self-test/captura/análisis) y
  `tools/bench/P1.sh` (envoltorio, evidencia en `evidence/pressure/F1/P1/`).
- El firmware emite `BMP INIT/CAL/CFG`, `BMP DEMO`, `BMP t=... spi_us=... upd_us=...`,
  `BMP WAIT` y `BMP OFF` (formato de `ROADMAP.md` §5.7).
- P1 **PASS** el 2026-12-10 al reanalizar la captura con el criterio de magnitud
  y ventana ON estable (sin repetir banco): `|Δadc_p|` 3416,7 counts, σ OFF
  3,56, SPI 14,8 µs, update 15,2 µs. La compensación offline confirma succión
  (102331,1 → 101602,8 Pa; Δ −728,3 Pa; 20 % térmico).
- Runbook validado por emulación el 2026-12-10: `runbook-check.txt` y captura
  `P1-runbook/` (P1 PASS). El pulso físico del encoder (10 mm) queda pendiente;
  se emuló `left_total_ticks`.

# MANIFEST — presión de succión F2 (compensación, cero de demo, ΔP y unidades)

> Evidencia de `feat/suction_pressure` para F2. El proyecto guarda la evidencia
> en `source_code/evidence/` (misma convención que `dashboard`/`overlays`);
> `workspace.py evidence` la generaría bajo `.work/features/<slug>/evidence/`,
> así que este manifiesto es manual.
> Commit de código bajo prueba: `6891fd8` (remediación F2).
> Fecha: 2026-12-10.

| Test | Comando | Commit | MD5 | Resultado | Ficheros |
|---|---|---|---|---|---|
| H1 | `./tools/gate.sh` (clean) | `6891fd8` | `bdb6b3542c5ff331b51b62bc520d5f6d` | `SUCCESS`; 91 compilaciones tras `pio run -t clean`; RAM 7340 B / Flash 63744 B | `gate.txt` |
| H2 | `python3 tools/bench/_pressure_bench.py --self-test` | `6891fd8` | `f0a17bf0b03455584b628e3794580367` | `PASS (78/78)`: vector datasheet exacto (25,08 °C; 100653,25 Pa; Q24.8 25767233), parser F2, P2 A/B, cero `base=1` y mutaciones PASS/FAIL | `host.txt` |
| P2 | `tools/bench/P2.sh --cooldown 180` | `89fc06e` | auto `6af4456331d21d2c964ef74221c87b10` · zero `9f235483a22abf1bf1f737cf84be2474` | **PASS**: A `P_demo0=102204,30 Pa`, off 0,94 Pa (σ 0,83), ΔP_on 716,19 Pa; B `P_demo0=102148,62 Pa`, off 1,54 Pa (σ 0,82), ΔP_on 709,30 Pa; drift A/B −12,64/−8,78 Pa (−0,88/−1,18 Pa/s; A boot 900 ms, B manual); unidades ≤0,001 %; `p_pa` vs Python ≤0,009 Pa; SPI 14,9 µs; update 19,9 µs | `P2/` (capturas A/B, summary, run, dry-run, `attempt-1/` histórico) |

## Banco P2

- Instrumento: `tools/bench/_pressure_bench.py` v2.0 + `tools/bench/P2.sh`
  (`--dry-run`, `--cooldown`), evidencia en `evidence/pressure/F2/P2/`.
- `BMP ZERO src=demo`: la demo 9, al final de los 2 s `fan=0`, ejecuta
  `bmp280_zero()` y emite `P_demo0`; después 8 s `fan=20` y 0 %/`BMP OFF`.
  `BMP ZERO src=manual`: modo 10, one-shot.
- Pasada A (sin cero manual): `P_demo0=102204,30 Pa`; 39 OFF + 161 ON
  estables; `ΔP_off=0,94 Pa` (σ 0,83), `ΔP_on=716,19 Pa`.
- Pasada B (manual + demo): `P_demo0=102148,62 Pa` (manual en t=14599,
  p=102157,40 Pa); 39 OFF + 161 ON estables; `ΔP_off=1,54 Pa` (σ 0,82),
  `ΔP_on=709,30 Pa`.
- Deriva informativa boot/manual→demo: A −12,64 Pa en 14,30 s (−0,88 Pa/s;
  baseline de boot modelado 900 ms = 500 ms + 8/20 Hz); B −8,78 Pa en 7,44 s
  (−1,18 Pa/s; `BMP ZERO src=manual`). No es assert.
- ON: A 1014,88 hPa / 73,03 mmH2O / 272,62 g; B 1014,39 / 72,33 / 270,00 g
  (`mean_g` esperado con A_eff, D15; pre-D15 279,34/276,66 informativo; mmH2O no cambia).
- `p_pa` firmware vs referencia Python: 0,009 Pa; `t_c` 0,000 °C; unidades ON
  ≤0,001 %. Timing: SPI 14,9 µs (límite 25), update 19,9 µs (límite 60).
- `BMP OFF` en A/B; ventilador a 0 al salir.
- Histórico: `P2/attempt-1/` guarda el par anterior (medido contra el baseline
  de arranque: off 21,68/3,91 Pa) y el commit `b76b830`; no es la evidencia
  vigente de P2.
- Runbook de menú validado por emulación en F1; el pulso físico del encoder
  sigue pendiente. `P2/dry-run.txt` documenta la secuencia completa.

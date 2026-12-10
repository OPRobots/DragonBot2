# MANIFEST — presión de succión F3 (barrido 0–20 %, curvas y P3)

> Evidencia de `feat/suction_pressure` para F3. El proyecto guarda la evidencia
> en `source_code/evidence/` (misma convención que `dashboard`/`overlays`);
> `workspace.py evidence` la generaría bajo `.work/features/<slug>/evidence/`,
> así que este manifiesto es manual.
> Reanálisis de la captura existente con σ(0 %) en los 2 s previos a `P_demo0`
> (`ROADMAP.md` §5.9), sin repetir banco ni flashear.
> Commit de código bajo prueba: H1 `eb11210` (D15); H2/P3 `89fc06e`; P3
> captura `833c14d` y reanálisis D15.
> Fecha: 2026-12-10.

| Test | Comando | Commit | MD5 | Resultado | Ficheros |
|---|---|---|---|---|---|
| H1 | `./tools/gate.sh` (clean) | `eb11210` | `4aae8f2313c9256240973a53decf87a4` | `SUCCESS`; 91 compilaciones tras `pio run -t clean`; RAM 7348 B / Flash 64272 B | `gate.txt` |
| H2 | `--self-test` harness + plot + scale | `89fc06e` | `f8e9fb9445035279d1a5cdcf7231995d` | `_pressure_bench` `PASS (115/115)`; `plot_suction_curve` `PASS (9/9)`; `_pressure_scale` `PASS (15/15)` | `host.txt` |
| P3 | `tools/bench/P3.sh` (reanálisis D15) | `89fc06e` | `fde323df3fe636219d735b4ec0b7aa4a` | **PASS**: σ(0, 2 s)=0,84 Pa (8 s 1,30; informativa), \|mean ΔP(0, 8 s)\|=1,09 Pa ≤2; niveles 0/132,76/388,96/640,37/916,84 Pa; ΔP(20) 916,84; **g(20)=349,00 con A_eff** (emitido/esperado; pre-D15 357,61 info); monotonía, 20≥5, unidades 0,004 % (5–20) y 0,00 Pa (0 % abs), `BMP STEP END`/`BMP OFF`, SPI 14,9/upd 19,9 µs; 980 muestras | `P3/` (capture, summary, MANIFEST, PNG, CSV, run, dry-run, repeat-check, `attempt-1/` histórico) |
| P3-scale | `P3.sh --scale --m-succ 349 --method pull … --write` | `eb11210` | — | **PASS**: pull 349 g (sin peso robot), g_presión 357,605254 g, A_eff 37,3296 cm², ratio 0,9759 (2,4 %); A_nom 38,25 en firmware | `P3/scale.txt` |

> `P3/upload.txt` es el build F3 inicial (64176 B); `P3/upload-fix.txt` es la
> remediación (64224 B, el vigente). `gate.txt` confirma 64224 B.

## Banco P3

- Instrumento: `tools/bench/P3.sh` (captura + análisis P3 + curva) y
  `tools/plot_suction_curve.py` (CSV/PNG); evidencia en
  `evidence/pressure/F3/P3/`.
- Modo 11: 0/5/10/15/20 %, 10 s por nivel (2 s rampa + 8 s estable); `P_demo0`
  = última `p_pa` del primer tramo 0 % (`BMP ZERO src=sweep`); `BMP STEP fan=N`,
  `BMP STEP END`, `BMP OFF`, fan 0. LEDs: 10 → E; 11 → A–E. Inerte al terminar;
  salir y volver a entrar **repite** el barrido (`repeat-check.txt` 8/8; demo 9
  deja fan 0).
- Niveles (captura existente): 0 % 1,09 Pa (σ 2 s 0,84; 8 s 1,30; deriva
  −0,22 Pa/s; n 156), 5 % 132,76 (σ 17,33), 10 % 388,96 (σ 17,79), 15 %
  640,37 (σ 22,14), 20 % 916,84 (σ 23,50); mmH2O 0,11/13,54/39,66/65,30/93,49;
  g 0,43/51,78/151,71/249,77/357,61.
- Checks PASS: init/cal/CFG, `BMP STEP` [0,5,10,15,20], `STEP END`, cero sweep
  base=1, ventanas 156/156/156/156/156, `off0` 1,09≤2 (8 s), `off0_sigma` 0,84≤1
  (2 s), monotonía (tol max(1,2σ)), ΔP(20)≥ΔP(5), unidades 0,004 % (5–20) y
  0,00 Pa (0 % abs), `BMP OFF`, timing.
- Deriva 0 % informativa: `drift0_pa_s=-0,22` (pendiente de `p_pa` en 8 s); no
  es assert. La σ(0) de 8 s era 1,30/1,41; la ventana de 2 s mide ruido.
- Curva: `P3/suction_curve.csv` (`level_pct,delta_pa,sigma_pa,mmh2o,g,n`) y
  `P3/suction_curve.png` (ΔP Pa/hPa, mmH2O y g con barras de error). Para 0 %,
  `delta_pa` es la media de 8 s y `sigma_pa` la σ de 2 s; la σ se convierte a
  mmH2O y g con los mismos factores.
- Intento 1 histórico en `P3/attempt-1/` (captura y σ(0) 8 s 1,41).
- P3-scale: **PASS** con pull 349 g (sin peso del robot), g_presión 357,605254 g
  calculado con `delta_pa·A_nom` (el CSV ya lleva g A_eff y no se usa para
  m_presión), A_eff=37,3296 cm², ratio 0,9759 (2,4 %); A_nom=38,25 en firmware.
  `P3/scale.txt` con `method=pull`, sin m0/m20. Báscula:
  modo 11, m0/m20 en los últimos 3 s de 0/20 %, fan máximo 20 %, SELECT;
  `P3.sh --scale --m0 … --m20 … --write`. Self-test 15/15.

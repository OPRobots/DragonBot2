# MANIFEST — pressure — P3 (barrido 0–20 % y curvas)

> Generado por `_pressure_bench.py` v2.0. Captura: `capture.txt` · árbol `sucio`.

| Test | Comando | Commit | MD5 | Resultado | Ficheros |
|---|---|---|---|---|---|
| P3 | `tools/bench/P3.sh` | `89fc06e` (sucio) | `fde323df3fe636219d735b4ec0b7aa4a` | **PASS** — niveles [0, 5, 10, 15, 20]; ΔP(20)=916.84 Pa; ΔP(0)=1.09 Pa; unidades≤0.00 %; SPI≤14.90 µs, update≤19.90 µs | `capture.txt`, `summary.txt`, `suction_curve.png`, `suction_curve.csv`, `run.txt` |

## Niveles

| Nivel % | ΔP Pa | σ Pa | mmH2O | g | n |
|---|---|---|---|---|---|
| 0 | 1.09 | 0.84 | 0.11 | 0.42 | 156 |
| 5 | 132.76 | 17.33 | 13.54 | 50.54 | 156 |
| 10 | 388.96 | 17.79 | 39.66 | 148.06 | 156 |
| 15 | 640.37 | 22.14 | 65.30 | 243.76 | 156 |
| 20 | 916.84 | 23.50 | 93.49 | 349.00 | 156 |

## Checks

| Check | Resultado | Detalle |
|---|---|---|
| `init` | PASS | id=0x58 |
| `cal` | PASS | 12 coeficientes |
| `cfg` | PASS | mode=normal osrs_t=2 osrs_p=16 iir=4 read_hz=20 divider=50 |
| `bmp_off` | PASS | BMP OFF presente |
| `fan_levels` | PASS | niveles=[0, 5, 10, 15, 20] |
| `spi_budget` | PASS | máx=14.9 µs (límite 25) |
| `update_budget` | PASS | máx=19.9 µs (límite 60) |
| `steps` | PASS | niveles=[0, 5, 10, 15, 20] (esperado [0, 5, 10, 15, 20]) |
| `step_end` | PASS | BMP STEP END presente |
| `zero` | PASS | src=sweep t=24050 p=102178.34 base=1 |
| `windows` | PASS | 0%:156 5%:156 10%:156 15%:156 20%:156 (mínimo 20; rampa 2000 ms descartada) |
| `off0` | PASS | |mean ΔP(0, 8 s)|=1.09 Pa (límite 2) |
| `off0_sigma` | PASS | σ(0, 2 s)=0.84 Pa (límite 1; 8 s=1.30) |
| `monotonic` | PASS | 0->5:132.8>= 1.1-1.7 ok; 5->10:389.0>= 132.8-34.7 ok; 10->15:640.4>= 389.0-35.6 ok; 15->20:916.8>= 640.4-44.3 ok |
| `20_ge_5` | PASS | ΔP(20)=916.8 Pa >= ΔP(5)=132.8 Pa |
| `units` | PASS | 0% abs máx=0.00 Pa (límite 5); 5-20% rel máx=0.004% (límite 1%) |

## Umbrales (ROADMAP §5.9)

- Niveles 0/5/10/15/20 %; 10 s por nivel, 2 s de rampa descartados.
- `P_demo0` = `BMP ZERO src=sweep`; ΔP_i = P_demo0 − p_pa_i.
- Monotonía: ΔP_(i+1) ≥ ΔP_i − max(1 Pa, 2σ_i); ΔP(20) ≥ ΔP(5).
- |mean ΔP(0)| ≤ 2 Pa y σ(0) ≤ 1 Pa.
- Coherencia mmH2O/g: 0 % absoluta ≤5 Pa; 5–20 % relativa ≤1 %.
- SPI ≤ 25 µs y update ≤ 60 µs; `BMP STEP END`/`BMP OFF`.

## Notas

- `g = ΔP·A_eff·0,01019716` con A_eff=37,3296 cm² (D15; A_nom=38,25 referencia).
- En capturas previas a D15, `mean_g_fw` es el g pre-D15 (A_nom); el `g`/`mean_g` de la tabla es A_eff.
- `mean_g_emitida` es la proyección D15 (pre-D15 escalada A_eff/A_nom o captura D15 directa); `rel_g` la compara con el esperado A_eff.
- 0 %: `mean ΔP` sobre 8 s; `σ` sobre los 2 s previos a `P_demo0`; `drift0_pa_s` informativa (pendiente de `p_pa` en 8 s).
- `suction_curve.png`/`.csv` los genera `tools/plot_suction_curve.py` desde la captura.
- P3-scale (báscula) queda pendiente y no se ejecuta en esta fase.

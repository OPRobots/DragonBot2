# MANIFEST — pressure — P3 (barrido 0–20 % y curvas)

> Generado por `_pressure_bench.py` v2.0. Captura: `capture.txt` · árbol `sucio`.

| Test | Comando | Commit | MD5 | Resultado | Ficheros |
|---|---|---|---|---|---|
| P3 | `tools/bench/P3.sh` | `25b444e` (sucio) | `b44a3ce929a9b31183d844aa70cb3f8e` | **FAIL** — niveles [0, 5, 10, 15, 20]; ΔP(20)=915.11 Pa; ΔP(0)=-0.78 Pa; unidades≤0.00 %; SPI≤14.90 µs, update≤19.90 µs | `capture.txt`, `summary.txt`, `suction_curve.png`, `suction_curve.csv`, `run.txt` |

## Niveles

| Nivel % | ΔP Pa | σ Pa | mmH2O | g | n |
|---|---|---|---|---|---|
| 0 | -0.78 | 1.41 | -0.08 | -0.31 | 156 |
| 5 | 132.56 | 19.72 | 13.52 | 51.70 | 156 |
| 10 | 390.63 | 20.75 | 39.83 | 152.36 | 156 |
| 15 | 639.79 | 21.07 | 65.24 | 249.55 | 156 |
| 20 | 915.11 | 22.42 | 93.32 | 356.93 | 156 |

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
| `zero` | PASS | src=sweep t=24051 p=102181.00 base=1 |
| `windows` | PASS | 0%:156 5%:156 10%:156 15%:156 20%:156 (mínimo 20; rampa 2000 ms descartada) |
| `off0` | PASS | |mean ΔP(0)|=0.78 Pa (límite 2) |
| `off0_sigma` | FAIL | σ(0)=1.41 Pa (límite 1) |
| `monotonic` | PASS | 0->5:132.6>= -0.8-2.8 ok; 5->10:390.6>= 132.6-39.4 ok; 10->15:639.8>= 390.6-41.5 ok; 15->20:915.1>= 639.8-42.1 ok |
| `20_ge_5` | PASS | ΔP(20)=915.1 Pa >= ΔP(5)=132.6 Pa |
| `units` | PASS | máx rel mmH2O/g=0.000% (límite 1%) |

## Umbrales (ROADMAP §5.9)

- Niveles 0/5/10/15/20 %; 10 s por nivel, 2 s de rampa descartados.
- `P_demo0` = `BMP ZERO src=sweep`; ΔP_i = P_demo0 − p_pa_i.
- Monotonía: ΔP_(i+1) ≥ ΔP_i − max(1 Pa, 2σ_i); ΔP(20) ≥ ΔP(5).
- |mean ΔP(0)| ≤ 2 Pa y σ(0) ≤ 1 Pa.
- Coherencia mmH2O/g ≤ 1 % en niveles con |ΔP|>5 Pa.
- SPI ≤ 25 µs y update ≤ 60 µs; `BMP STEP END`/`BMP OFF`.

## Notas

- `g = ΔP·A·0,01019716` con A=38,25 cm² (equivalente a ΔP·A[m²]/9,80665·1000).
- `suction_curve.png`/`.csv` los genera `tools/plot_suction_curve.py` desde la captura.
- P3-scale (báscula) queda pendiente y no se ejecuta en esta fase.

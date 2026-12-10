# MANIFEST — pressure — P2 (cero de demo, ΔP y unidades)

> Generado por `_pressure_bench.py` v2.0. Capturas: `capture_auto.txt` (A) y `capture_zero.txt` (B) · árbol `limpio`.

| Test | Comando | Commit | MD5 | Resultado | Ficheros |
|---|---|---|---|---|---|
| P2 | `tools/bench/P2.sh --cooldown 180` | `89fc06e` (limpio) | auto `6af4456331d21d2c964ef74221c87b10` · zero `9f235483a22abf1bf1f737cf84be2474` | **PASS** — A: `BMP ZERO src=demo`, P_demo0=102204.30 Pa, ΔP_off=0.94 Pa, ΔP_on=716.19 Pa; B: manual+demo, P_demo0=102148.62 Pa, ΔP_off=-1.54 Pa, ΔP_on=709.30 Pa; drift A/B=-12.64/-8.78 Pa (-0.88/-1.18 Pa/s; A ref boot_baseline_900ms, B ref manual_zero); SPI≤14.90 µs, update≤19.90 µs | `capture_auto.txt`, `capture_zero.txt`, `summary.txt`, `run_auto.txt`, `run_zero.txt` |

## Checks

| Check | Resultado | Detalle |
|---|---|---|
| `A.init` | PASS | id=0x58 |
| `A.cal` | PASS | 12 coeficientes |
| `A.cfg` | PASS | mode=normal osrs_t=2 osrs_p=16 iir=4 read_hz=20 divider=50 |
| `A.bmp_off` | PASS | BMP OFF presente |
| `A.fan_levels` | PASS | niveles=[0, 20] |
| `A.spi_budget` | PASS | máx=14.9 µs (límite 25) |
| `A.update_budget` | PASS | máx=19.9 µs (límite 60) |
| `A.windows` | PASS | off=39 on_estable=161 de 200 (mínimo 20; rampa 2000 ms descartada) |
| `A.base` | PASS | demo=sí manual=no base=[1] zero_base=[1] (A exige cero de demo, ningún manual y base=1 en el cero) |
| `A.p_ref` | PASS | máx |p_fw − p_py|=0.009 Pa (límite 0.5) |
| `A.t_ref` | PASS | máx |t_fw − t_py|=0.000 °C (límite 0.02) |
| `A.off_delta` | PASS | |ΔP_off|=0.94 Pa (límite 2) |
| `A.off_sigma` | PASS | σ_off=0.83 Pa (límite 1) |
| `A.on_delta` | PASS | ΔP_on=716.19 Pa (mínimo 5) |
| `A.on_sigma` | PASS | ΔP_on=716.19 > 5σ_off=4.16 |
| `A.units` | PASS | rel hPa=0.000% mmH2O=0.000% g=0.000% (límite 1%) |
| `B.init` | PASS | id=0x58 |
| `B.cal` | PASS | 12 coeficientes |
| `B.cfg` | PASS | mode=normal osrs_t=2 osrs_p=16 iir=4 read_hz=20 divider=50 |
| `B.bmp_off` | PASS | BMP OFF presente |
| `B.fan_levels` | PASS | niveles=[0, 20] |
| `B.spi_budget` | PASS | máx=14.9 µs (límite 25) |
| `B.update_budget` | PASS | máx=19.9 µs (límite 60) |
| `B.windows` | PASS | off=39 on_estable=161 de 200 (mínimo 20; rampa 2000 ms descartada) |
| `B.base` | PASS | manual t=14599 p=102157.40 demo t=22038 p=102148.62 base=[1] zero_base=[1, 1] |
| `B.p_ref` | PASS | máx |p_fw − p_py|=0.009 Pa (límite 0.5) |
| `B.t_ref` | PASS | máx |t_fw − t_py|=0.000 °C (límite 0.02) |
| `B.off_delta` | PASS | |ΔP_off|=1.54 Pa (límite 2) |
| `B.off_sigma` | PASS | σ_off=0.82 Pa (límite 1) |
| `B.on_delta` | PASS | ΔP_on=709.30 Pa (mínimo 5) |
| `B.on_sigma` | PASS | ΔP_on=709.30 > 5σ_off=4.12 |
| `B.units` | PASS | rel hPa=0.000% mmH2O=0.001% g=0.001% (límite 1%) |

## Umbrales (ROADMAP §5.8)

- Pasada A: `BMP ZERO src=demo` (sin cero manual).
- Pasada B: `BMP ZERO src=manual` antes de la demo + `BMP ZERO src=demo`.
- `P_demo0` = última `p_pa` de los 2 s a `fan=0`; OFF/ON se miden contra él.
- |ΔP| OFF ≤ 2 Pa y σ OFF ≤ 1 Pa.
- ΔP ON estable ≥ 5 Pa y > 5σ OFF.
- Deriva baseline/manual→demo informativa (`drift_pa`, `drift_s`, `drift_pa_s`, `drift_ref`); no es assert.
- A usa el baseline de boot modelado (900 ms = 500 ms + 8/20 Hz); B, el `BMP ZERO src=manual`.
- Coherencia de unidades ≤ 1 % en la media ON.
- `p_pa` firmware vs referencia Python ±0.5 Pa; `t_c` ±0.02 °C.
- Ventana ON sin rampa: 2000 ms tras `BMP DEMO ... fan=20`.
- SPI ≤ 25 µs y update ≤ 60 µs.

## Notas

- `ΔP = P_demo0 − p_pa`; positivo con succión. El harness recalcula desde `p_pa`.
- Unidades: `p_hpa = p_pa/100`, `mmh2o = ΔP/9,80665`, `g = ΔP·A_eff/9,80665·1000` con A_eff=37,3296 cm² (D15; A_nom=38,25 referencia).
- `mean_g` es el g esperado con A_eff; `mean_g_pre_d15` es el g de la captura (A_nom); `mean_g_emitida` es la proyección D15 (pre-D15 escalada o captura D15 directa).
- La referencia Python replica la compensación integer Bosch sobre `BMP CAL` + `adc_*`.
- Esta evidencia solo es válida con robot físico; el self-test host no sustituye a P2.

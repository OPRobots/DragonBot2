# MANIFEST — pressure — P2 (baseline, cero, ΔP y unidades)

> Generado por `_pressure_bench.py` v2.0. Capturas: `capture_auto.txt` (A) y `capture_zero.txt` (B) · árbol `sucio`.

| Test | Comando | Commit | MD5 | Resultado | Ficheros |
|---|---|---|---|---|---|
| P2 | `tools/bench/P2.sh` | `7d6c6a5` (sucio) | auto `92d76a4f082ca13358dbecd8a2dc4f81` · zero `dd4aa1aa32000d1acc386fcf1a70c2cc` | **FAIL** — A: base=1, ΔP_off=21.68 Pa, ΔP_on=732.39 Pa; B: `BMP ZERO`, ΔP_off=-3.91 Pa, ΔP_on=693.50 Pa; SPI≤14.90 µs, update≤19.90 µs | `capture_auto.txt`, `capture_zero.txt`, `summary.txt`, `run_auto.txt`, `run_zero.txt` |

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
| `A.base` | PASS | base=[1] zero_events=0 (A exige base=1 y ningún BMP ZERO) |
| `A.p_ref` | PASS | máx |p_fw − p_py|=0.009 Pa (límite 0.5) |
| `A.t_ref` | PASS | máx |t_fw − t_py|=0.000 °C (límite 0.02) |
| `A.off_delta` | FAIL | |ΔP_off|=21.68 Pa (límite 2) |
| `A.off_sigma` | PASS | σ_off=0.80 Pa (límite 1) |
| `A.on_delta` | PASS | ΔP_on=732.39 Pa (mínimo 5) |
| `A.on_sigma` | PASS | ΔP_on=732.39 > 5σ_off=3.99 |
| `A.units` | PASS | rel hPa=0.000% mmH2O=0.000% g=0.000% (límite 1%) |
| `B.init` | PASS | id=0x58 |
| `B.cal` | PASS | 12 coeficientes |
| `B.cfg` | PASS | mode=normal osrs_t=2 osrs_p=16 iir=4 read_hz=20 divider=50 |
| `B.bmp_off` | PASS | BMP OFF presente |
| `B.fan_levels` | PASS | niveles=[0, 20] |
| `B.spi_budget` | PASS | máx=14.9 µs (límite 25) |
| `B.update_budget` | PASS | máx=19.9 µs (límite 60) |
| `B.windows` | PASS | off=39 on_estable=161 de 200 (mínimo 20; rampa 2000 ms descartada) |
| `B.base` | PASS | t_zero=18798 t_first_sample=24268 p_zero=102066.09 base=1 |
| `B.p_ref` | PASS | máx |p_fw − p_py|=0.363 Pa (límite 0.5) |
| `B.t_ref` | PASS | máx |t_fw − t_py|=0.010 °C (límite 0.02) |
| `B.off_delta` | FAIL | |ΔP_off|=3.91 Pa (límite 2) |
| `B.off_sigma` | PASS | σ_off=0.84 Pa (límite 1) |
| `B.on_delta` | PASS | ΔP_on=693.50 Pa (mínimo 5) |
| `B.on_sigma` | PASS | ΔP_on=693.50 > 5σ_off=4.22 |
| `B.units` | PASS | rel hPa=0.000% mmH2O=0.000% g=0.000% (límite 1%) |

## Umbrales (ROADMAP §5.8)

- Pasada A: baseline automático (`base=1`) sin `BMP ZERO`.
- Pasada B: `BMP ZERO` one-shot antes de la demo y `base=1`.
- |ΔP| OFF ≤ 2 Pa y σ OFF ≤ 1 Pa.
- ΔP ON estable ≥ 5 Pa y > 5σ OFF.
- Coherencia de unidades ≤ 1 % en la media ON.
- `p_pa` firmware vs referencia Python ±0.5 Pa; `t_c` ±0.02 °C.
- Ventana ON sin rampa: 2000 ms tras `BMP DEMO ... fan=20`.
- SPI ≤ 25 µs y update ≤ 60 µs.

## Notas

- `ΔP = P_ambiente − P_cavidad`; positivo con succión.
- Unidades: `p_hpa = p_pa/100`, `mmh2o = ΔP/9,80665`, `g = ΔP·A/9,80665·1000` con A=38,25 cm².
- La referencia Python replica la compensación integer Bosch sobre `BMP CAL` + `adc_*`.
- Esta evidencia solo es válida con robot físico; el self-test host no sustituye a P2.

# MANIFEST — pressure — P1 (BMP280 raw y timing)

> Generado por `_pressure_bench.py` v1.0. Captura: `capture.txt` · árbol `limpio`.

| Test | Comando | Commit | MD5 | Resultado | Ficheros |
|---|---|---|---|---|---|
| P1 | `tools/bench/P1.sh` | `0192389` (limpio) | `99e905d5436c6da23268b5faebbff963` | **PASS** — |Δ|=3302.72 counts (signed 3302.72), 4.08σ OFF, ON estable 161/200, SPI≤14.80 µs, update≤15.20 µs | `capture.txt`, `summary.txt`, `run.txt` |

## Checks

| Check | Resultado | Detalle |
|---|---|---|
| `init` | PASS | id=0x58 |
| `cal` | PASS | 12 coeficientes |
| `cfg` | PASS | mode=normal osrs_t=2 osrs_p=16 iir=4 read_hz=20 divider=50 |
| `windows` | PASS | off=39 on_estable=161 de 200 (mínimo 20; rampa 2000 ms descartada) |
| `bmp_off` | PASS | BMP OFF presente |
| `fan_levels` | PASS | niveles=[0, 20] |
| `delta_counts` | PASS | |Δ|=3302.7 counts (mínimo 20) |
| `delta_sigma` | PASS | |Δ|=3302.7 >= 5σ_off=20.4 |
| `spi_budget` | PASS | máx=14.8 µs (límite 25) |
| `update_budget` | PASS | máx=15.2 µs (límite 60) |

## Umbrales (ROADMAP §5.8)

- `|Δadc_p|` = |media ON estable − media OFF| ≥ 5σ OFF y ≥ 20 counts; sin dirección.
- Ventana ON: se descartan los primeros 2000 ms tras el escalón (`BMP DEMO ... fan=20`).
- SPI ≤ 25 µs y update ≤ 60 µs.
- `BMP OFF` presente y ventilador a 0 al salir.

## Notas

- Convención raw del BMP280: `adc_p`↑ = P↓ (Bosch usa `1048576 − adc_P`).
- σ calculada como desviación poblacional sobre el tramo `fan=0`.
- Ventana mínima de cordura: 20 muestras por tramo.
- Esta evidencia solo es válida con robot físico; el self-test host no
  sustituye a P1.

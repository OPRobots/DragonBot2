# MANIFEST — pressure — P1 (BMP280 raw y timing)

> Generado por `_pressure_bench.py` v1.0. Captura: `capture.txt` · árbol `sucio`.

| Test | Comando | Commit | MD5 | Resultado | Ficheros |
|---|---|---|---|---|---|
| P1 | `tools/bench/P1.sh` | `2879600` (sucio) | `d16c1c36c972fd44d7c19245d5c426d2` | **FAIL** — 0.00σ OFF, Δ=0.00 counts, SPI≤nan µs, update≤nan µs | `capture.txt`, `summary.txt`, `run.txt` |

## Checks

| Check | Resultado | Detalle |
|---|---|---|
| `init` | PASS | id=0x58 |
| `cal` | PASS | 12 coeficientes |
| `cfg` | PASS | mode=normal osrs_t=2 osrs_p=16 iir=4 read_hz=20 divider=50 |
| `windows` | FAIL | off=0 on=0 (mínimo 20) |
| `bmp_off` | FAIL | sin BMP OFF |
| `fan_levels` | FAIL | niveles=[] |
| `delta_counts` | FAIL | delta=0.0 counts (mínimo 20) |
| `delta_sigma` | FAIL | delta=0.0 >= 5σ_off=0.0 |
| `direction` | FAIL | media ON=0.0 < media OFF=0.0 |
| `spi_budget` | FAIL | sin muestras |
| `update_budget` | FAIL | sin muestras |

## Umbrales (ROADMAP §5.8)

- `adc_p` ON < OFF, Δ ≥ 5σ OFF y Δ ≥ 20 counts.
- SPI ≤ 25 µs y update ≤ 60 µs.
- `BMP OFF` presente y ventilador a 0 al salir.

## Notas

- σ calculada como desviación poblacional sobre el tramo `fan=0`.
- Ventana mínima de cordura: 20 muestras por tramo.
- Esta evidencia solo es válida con robot físico; el self-test host no
  sustituye a P1.

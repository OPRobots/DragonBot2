# MANIFEST — pressure — P1 (BMP280 raw y timing)

> Generado por `_pressure_bench.py` v1.0. Captura: `capture.txt` · árbol `limpio`.

| Test | Comando | Commit | MD5 | Resultado | Ficheros |
|---|---|---|---|---|---|
| P1 | `tools/bench/P1.sh` | `5396081` (limpio) | `49508addd0d7e2969764c25f818742be` | **PASS** — |Δ|=3416.71 counts (signed 3416.71), 3.56σ OFF, ON estable 137/176, SPI≤14.80 µs, update≤15.20 µs | `capture.txt`, `summary.txt`, `run.txt` |

## Checks

| Check | Resultado | Detalle |
|---|---|---|
| `init` | PASS | id=0x58 |
| `cal` | PASS | 12 coeficientes |
| `cfg` | PASS | mode=normal osrs_t=2 osrs_p=16 iir=4 read_hz=20 divider=50 |
| `windows` | PASS | off=39 on_estable=137 de 176 (mínimo 20; rampa 2000 ms descartada) |
| `bmp_off` | PASS | BMP OFF presente |
| `fan_levels` | PASS | niveles=[0, 20] |
| `delta_counts` | PASS | |Δ|=3416.7 counts (mínimo 20) |
| `delta_sigma` | PASS | |Δ|=3416.7 >= 5σ_off=17.8 |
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

## Sesión de banco (2026-12-10)

- Flasheo: `upload.txt` (F1 `8986fca`, upload `SUCCESS` 2,97 s).
- Captura existente reanalizada con el harness corregido; **no se repitió banco**.
- Control autónomo de la captura: OpenOCD 0.12.0 + telnet (`gdb.txt`); GDB batch
  falló por bug interno. Secuencia: `reset run` → pulso MODE simulado
  (`sensors_calibration(false)` bloquea el boot en `src/sensors.c:187`) →
  `current_menu=1`, `modeConfig=1`, `valueConfig[1]=9`, `debug_enabled=1` →
  demo → `valueConfig[1]=0` → `BMP OFF`.
- Ventana ON estable: `BMP DEMO ... fan=20` en t=13223 ms; se descartan 2 s de
  rampa y se promedian 137 muestras (t>15223 ms). OFF: 39 muestras.
- Resultado: **PASS** de magnitud. `|Δadc_p|` = 3416,7 counts (σ OFF 3,56;
  umbral 5σ = 17,8 y 20 counts). `adc_p` sube con el ventilador: raw↑ = P↓.
  En la ventana offline de 5 s el Δ es +3406,1 counts.
- Presión compensada (`pressure-offline.md`): 102331,1 → 101602,8 Pa
  (Δ −728,3 Pa; 146 Pa térmicos), confirma succión real.
- SPI máx 14,8 µs; update máx 15,2 µs; `BMP OFF` presente.
- Intentos previos sin demo (no válidos): `attempt-1-idle/` y
  `attempt-2-no-mode/`.

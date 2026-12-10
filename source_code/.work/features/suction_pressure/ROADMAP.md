---
id: suction_pressure
title: Presión de succión (BMP280)
type: feature
status: closed
created: 2026-12-10
updated: 2026-12-10
owners: [robotaleh]
related: []
adr: []
summary: Diagnóstico de presión bajo la falda con BMP280 (raw, Pa, ΔP, mmH2O y gramos), sin control ni esperas en el SysTick.
---

# ROADMAP — Presión de succión (BMP280)

## 1. Objetivo

Con el robot sobre una superficie plana y la falda montada, medir la depresión
bajo la falda con el BMP280 en normal mode, leerla a 20 Hz desde
`SYS_TICK_SLOT_BATTERY` sin esperar conversiones, y mostrar en la demo de
succión raw, temperatura, Pa, hPa/mbar, ΔP, mmH2O y gramos, con cero automático
al arrancar y re-cero manual, validado con evidencia de banco P1–P3.

## 2. No-objetivos

- Control o regulación de la succión, lazo cerrado, consignas de ventilador y
  detección de pérdida de succión en carrera.
- Control/regulación y barrido fuera de 0–20 %: F3 añade el barrido de
  diagnóstico 0/5/10/15/20 % (sin superar el 20 % probado).
- Persistir el offset en EEPROM: el baseline vive en RAM y se pierde al resetear.
- Añadir `SRAM_TYPE_PRESSURE` o tocar `control_log_t`, `odometry_debug_log_t` o
  `include/sram.h`; queda como futuro no comprometido (§8).
- Humedad del BME280, uso como estación meteorológica o altímetro.
- Cambiar la frecuencia del SysTick, crear slots nuevos o reordenar el control.
- Suite de unit tests C: el proyecto no la tiene. `host` = gate + self-test Python
  del harness de banco.
- ADR: no hay decisión transversal; D1–D13 son locales y reversibles.

## 3. Contexto y restricciones

### 3.1 Estado actual (verificado)

- `src/bmp280.c:30-38` solo implementa `bmp280_who_am_i()`; `include/bmp280.h:9`
  solo declara esa función. `src/main.c:2` incluye el header, pero nadie llama
  al driver.
- SPI3: `src/setup.c:347-356` configura maestro; `:375-378` high speed DIV_2
  (21 MHz con APB1 a 42 MHz); `:387-390` low speed DIV_8 (5,25 MHz, APB1
  42 MHz); `:392-412` conmutación en caliente sin reset
  (`spi_set_baudrate_fast/slow`).
- CS: MPU `PA15`, BMP `PB15`, SRAM `PC4`, todos altos en `setup_gpio()`
  (`src/setup.c:102-112`).
- SysTick 8 kHz, 8 slots de 125 µs (`include/sys_tick.h:19-38`). El slot
  MPU/BMP (`src/sys_tick.c:33-38`) tiene `// bmp_update();` comentado. El slot
  batería (`:43-45`) solo llama `update_battery_voltage()`
  (`src/battery.c:23-30`) y es el más barato. Los slots no se preemptan; el
  SysTick tiene prioridad 0 (`src/sys_tick.c:12`).
- `setup()` (`src/setup.c:414-431`): `sys_tick_init()` en `:427`, antes de
  `setup_mpu()` (`:428`) y `setup_sram()` (`:429`). `delay()` usa
  `clock_ticks` del slot 0 (`src/delay.c:18-23`); `delay_us()` usa DWT (`:37-43`).
- Demo debug: `DEBUG_TYPE_FANS_DEMO=9` (`include/debug.h:27`) llama
  `set_fan_speed(5)` (`src/debug.c:85-87`), invocado desde
  `menu_configs.c:62`; la impresión se limita con `get_clock_ticks()` a 50 ms
  (`src/debug.c:11-21`). `control_loop()` retorna si `is_debug_enabled()`
  (`src/control.c:426-429`), así que la demo manda sobre el ventilador.
- `NUM_VALUES_DEBUG 9` (`src/menu_configs.c:11`); los LEDs info 0..9
  (`include/leds.h:15-24`) permiten el valor 10 con `INFO_LED_E` (índice 9).
- SRAM: tipos y structs en `include/sram.h:38-168`; `static_assert` de tamaños
  en `src/sram.c:64-74`; `sram_print_logs()` pausa el log
  (`src/sram.c:983-1035`). No se amplían structs existentes.
- `SYSCLK_FREQUENCY_HZ 168000000` (`include/constants.h:11`); `printf` float
  habilitado (`platformio.ini:19`).
- Gate: `./tools/gate.sh` (`tools/gate.sh:1-10`), compilación PlatformIO sin
  suite de tests.

### 3.2 Restricciones

- No esperar la conversión del BMP (hasta ~40 ms); no tocar la frecuencia del
  SysTick ni el orden de slots.
- `bmp280_init()` corre en `setup()` con el SysTick activo: toda transacción SPI
  y todo cambio de baudrate van en sección crítica (PRIMASK, patrón de
  `src/sram.c:99-110`); las esperas de reset/status (`delay(3)`, `delay(1)`) van
  fuera de la sección crítica.
- En runtime, `bmp280_update()` corre dentro del ISR del slot batería: sin
  sección crítica (los slots no se preemptan), pero se salta si
  `sram_log_is_paused()` para no competir con `sram_print_logs()` ni con las
  calibraciones que usan SPI3 en thread mode.
- Presupuesto del slot: SPI ≤25 µs y update completo ≤60 µs de los 125 µs; se
  mide con DWT y se publica con getters.
- No ampliar `control_log_t`, `odometry_debug_log_t` ni `include/sram.h`.

### 3.3 Datasheet y montaje

- Referencia estable: [DESIGN.md](DESIGN.md) §1 (normal mode, vector Bosch,
  montaje verificado y convención `adc_p`↑=P↓).

## 4. Decisiones

| ID | Decisión | Estado | ADR |
|---|---|---|---|
| D1 | Solo diagnóstico: la presión se muestra en la demo de succión; no hay control ni regulación. | aceptada | — |
| D2 | BMP280 en normal mode, OSR P x16 / T x2, IIR coef. 4, t_sb 0,5 ms; lectura a 20 Hz con divisor 50 en el slot batería. Sin esperas de conversión. | aceptada | — |
| D3 | Cada acceso al BMP: `spi_set_baudrate_slow()` → burst → `spi_set_baudrate_fast()`. En runtime dentro del ISR; en init con sección crítica PRIMASK. | aceptada | — |
| D4 | Baseline de arranque informativo: 500 ms + 8 muestras (400 ms a 20 Hz) con ventilador parado, en RAM; no es el cero de la medida F2. Re-cero manual one-shot desde el modo debug 10. | aceptada | — |
| D5 | Salidas en capas: raw (ADC temp/presión), °C, Pa, hPa (≡ mbar), ΔP, mmH2O y gramos. `ΔP = P_ambiente − P_cavidad` (positivo con succión). | aceptada | — |
| D6 | Gramos: `m[g] = ΔP[Pa] × A[m²] / 9,80665 × 1000`; A_nom 38,25 cm² (51×75 mm) queda como referencia geométrica; el firmware usa A_eff (D15). | aceptada | — |
| D7 | Compensación integer Bosch (T 0,01 °C, P Q24.8), `t_fine` global; se valida con el vector de la datasheet y contra una referencia Python sobre la captura. | aceptada | — |
| D8 | Chip: se acepta 0x58 (BMP280); 0x60 (BME280) se registra y se avisa, pero se continúa; otro ID falla el init. | aceptada | — |
| D9 | Demo `DEBUG_TYPE_FANS_DEMO=9`: 2 s a 0 %, cero de demo al final de esos 2 s (`BMP ZERO src=demo`), 8 s a 20 % (máximo probado), vuelve a 0 % al salir; imprime a 20 Hz y emite `BMP OFF`. | aceptada | — |
| D10 | Re-cero manual `DEBUG_TYPE_PRESSURE_ZERO=10`, one-shot por entrada, con 1 s de ventilador parado antes de cero (`BMP ZERO src=manual`); `NUM_VALUES_DEBUG` pasa a 10. | aceptada | — |
| D11 | Presupuesto medido con DWT: SPI ≤25 µs, update total ≤60 µs; getters `bmp280_get_spi_cycles()`/`bmp280_get_update_cycles()`. | aceptada | — |
| D12 | Sin `SRAM_TYPE_PRESSURE`, sin EEPROM, sin control y sin ADR: decisiones locales y reversibles. | aceptada | — |
| D13 | Evidencia en `source_code/evidence/pressure/<fase>/<ID>/MANIFEST.md`; harness común `tools/bench/_pressure_bench.{sh,py}`; IDs P1/P2/P3. | aceptada | — |
| D14 | Cero de medida F2/P2: `P_demo0` = última `p_pa` válida de los 2 s a `fan=0` al inicio de la demo; estabilidad OFF sobre esa ventana (`|mean| ≤2 Pa`, `σ≤1 Pa`) y `ΔP_ON` con `P_demo0`. El delta baseline de arranque/manual→cero de demo se reporta informativo con su tasa; no se relajan los umbrales: se mide contra el cero más próximo. | aceptada | — |
| D15 | Área efectiva calibrada: `A_eff=37,3296 cm²` (pull 349 g reales vs 357,605254 g del barómetro, ratio 0,975936, 2,4 %). Sustituye a `A_nom=38,25 cm²` en el cálculo de gramos del firmware; A_nom queda como referencia geométrica/documental. ΔP, hPa y mmH2O no cambian: el diagnóstico sigue siendo relativo; solo cambia la conversión a gramos. | aceptada | — |

## 5. Contratos

### 5.1 Ficheros

| Fichero | Acción | Responsabilidad |
|---|---|---|
| `include/bmp280.h` | modificar | API, constantes de registro, divisor, baseline, área y gravedad. |
| `src/bmp280.c` | modificar | Init, calibración, normal mode, lectura burst, compensación, baseline, unidades y getters. |
| `src/setup.c` | modificar | Llamar `bmp280_init()` al final de `setup()`; incluir `bmp280.h`. |
| `src/sys_tick.c` | modificar | Llamar `bmp280_update()` en `SYS_TICK_SLOT_BATTERY`. |
| `include/debug.h` | modificar | `DEBUG_TYPE_PRESSURE_ZERO=10`. |
| `src/debug.c` | modificar | Demo de succión, modo cero, parada de ventilador y formato `BMP`. |
| `src/menu_configs.c` | modificar | `NUM_VALUES_DEBUG 10`. |
| `tools/bench/_pressure_bench.py` | nuevo | Captura serie, parser, referencia de compensación, asserts y self-test. |
| `tools/bench/_pressure_bench.sh` | nuevo | Args, `--dry-run`, orquestación y manifiesto. |
| `tools/bench/P1.sh` | nuevo | Envoltorio F1 (raw). |
| `tools/bench/P2.sh` | nuevo | Envoltorio F2 (unidades/cero). |
| `tools/bench/P3.sh` | nuevo | Envoltorio F3 (báscula). |
| `tools/fixtures/pressure_capture.txt` | nuevo | Fixture determinista para el self-test. |
| `include/sram.h`, `src/sram.c` | sin cambios | No se añade tipo de log ni se amplían structs. |

### 5.2 API (`include/bmp280.h`)

```c
bool bmp280_init(void);                 /* false si no hay sensor/ID válido */
void bmp280_update(void);               /* divisor interno; no-op si !init o log pausado */
bool bmp280_has_sample(void);           /* true tras la primera muestra válida */
bool bmp280_has_baseline(void);         /* true tras baseline automático o cero */
void bmp280_zero(void);                 /* one-shot; si no hay muestra, queda pendiente */

int32_t bmp280_get_raw_temperature(void);
int32_t bmp280_get_raw_pressure(void);
float bmp280_get_temperature_c(void);
float bmp280_get_pressure_pa(void);
float bmp280_get_pressure_hpa(void);
float bmp280_get_delta_pa(void);
float bmp280_get_delta_mmh2o(void);
float bmp280_get_suction_grams(void);

uint8_t bmp280_get_chip_id(void);
uint32_t bmp280_get_spi_cycles(void);
uint32_t bmp280_get_update_cycles(void);

uint8_t bmp280_who_am_i(void);          /* compatibilidad existente */
```

F1 implementa el subconjunto `init/update/has_sample/raw/chip/timing/who_am_i`;
F2 añade `has_baseline/zero/temperature/pressure/hpa/delta/mmh2o/grams`. Los
getters devuelven estáticos ya calculados por el slot (sin SPI ni cálculo). No
hay snapshot coherente entre campos: cada getter es atómico y la demo puede
mezclar dos muestras en un caso raro; es aceptable para diagnóstico.

### 5.3 Constantes y registros

- Registros, configuración normal mode, divisor, baseline y áreas A_nom/A_eff
  (D15): [DESIGN.md](DESIGN.md) §2.

### 5.4 Init, SPI e ISR

- Secuencia de init, sección crítica PRIMASK, reglas runtime y presupuesto:
  [DESIGN.md](DESIGN.md) §3. D15 no cambia init/SPI; solo la constante de gramos
  (A_eff, DESIGN §2).

### 5.5 Compensación y validación

- Usar las fórmulas integer de Bosch (BMP280 datasheet §3.11.3), no las float:
  `bmp280_compensate_temperature(adc_t)` devuelve 0,01 °C y actualiza `t_fine`;
  `bmp280_compensate_pressure(adc_p)` devuelve Q24.8 y se convierte con
  `p_pa = (float)p_q24_8 / 256.0f`.
- Burst de 6 bytes: `adc_p = (d0<<12)|(d1<<4)|(d2>>4)`,
  `adc_t = (d3<<12)|(d4<<4)|(d5>>4)`. Descartar `0x80000` (medida no válida).
  Convención del BMP280: el ADC de presión es inverso, `adc_p` sube cuando la
  presión física baja; la compensación Bosch aplica `1048576 − adc_P`.
- Descartar muestras con `p_pa` fuera de 30000..110000 Pa o `t_c` fuera de
  -40..85 °C; no actualizar el baseline con ellas.
- `--self-test` del harness incluye el vector de la datasheet (±0,5 Pa,
  ±0,01 °C). En P2 se recalcula `p_pa` en Python desde `BMP CAL` + `adc_*` y se
  compara con el firmware (±0,5 Pa).

### 5.6 Baseline, cero y unidades

- **Cero de medida (F2/P2)**: el baseline de arranque (500 ms + 8 muestras) es
  informativo y vive en RAM (`has_baseline()` true); el cero es `P_demo0` =
  última `p_pa` válida de los 2 s a `fan=0` al inicio de la demo. La demo llama
  `bmp280_zero()` y emite `BMP ZERO src=demo`; después 8 s a `fan=20` y al salir
  0 % y `BMP OFF` (2 s 0 %, 8 s 20 %, 0 % al salir).
- **OFF/ON**: `ΔP_i=P_demo0−p_pa_i` sobre los 2 s `fan=0`; `|mean|≤2 Pa`,
  `σ≤1 Pa` (sin cambios). `ΔP_ON=P_demo0−mean(p_pa ON estable)` en los últimos
  6 s de 20 %: ≥5 Pa y >5σ OFF.
- `bmp280_zero()` fija `p_ambient_pa=p_pa` en sección crítica corta (PRIMASK);
  si no hay muestra, queda `zero_pending`. El modo 10 emite
  `BMP ZERO src=manual`. Deriva informativa (no assert): `P_prev=p_pa+dp_pa`
  en la última muestra antes del cero de demo; `ΔP_drift=P_demo0−P_prev`; `dt`
  desde baseline (primera `base=1` en A, `BMP ZERO src=manual` en B) hasta
  `BMP ZERO src=demo`; reportar tasa.
- `ΔP=P_demo0−p_pa` (positivo con succión); el getter usa el baseline de
  firmware, que el cero de demo actualiza. `p_hpa=p_pa/100` (≡mbar);
  `mmh2o=ΔP/BMP280_PA_PER_MMH2O`; `grams=ΔP×(A_eff×1e-4)/9,80665×1000`
  (A_eff=37,3296 → ΔP×0,38066; 20 % 916,84 Pa≈349 g; A_nom=38,25 solo
  referencia y daría 357,6 g). ΔP/mmH2O/hPa no cambian: D15 solo afecta a g.
- F3 reutilizará `P_demo0` para su barrido de calibración de gramos; F3 no se
  abre en esta fase.
- **Datos P2 2026-12-10 (cero de demo)**: A `P_demo0=102204,30 Pa`, off
  0,94 Pa/σ0,83, `ΔP_ON=716,19 Pa`; B `P_demo0=102148,62 Pa`, off 1,54/σ0,82,
  `ΔP_ON=709,30 Pa`. Deriva boot/manual→demo informativa 0,88/1,18 Pa/s
  (térmica/ambiental); señal ~700 Pa (35–180×); el cero de demo (2 s) deja la
  media esperada ≤2 Pa. No se relaja el umbral: medida relativa contra el cero
  más próximo. Detalle en `BENCH.md` P2.

### 5.7 Demo, modo cero y líneas `BMP`

- `DEBUG_TYPE_FANS_DEMO=9`: al entrar `set_fan_speed(0)`; 2 s a 0 %
  (estabilización); al final `bmp280_zero()` + `BMP ZERO src=demo`; 8 s a 20 %
  (máximo probado); imprime a 20 Hz. Al salir/cambiar/apagar: `set_fan_speed(0)`
  y `BMP OFF`; mantiene 2 s 0 %, 8 s 20 %, 0 % al salir.
- `DEBUG_TYPE_PRESSURE_ZERO=10`: al entrar `set_fan_speed(0)`, espera 1 s y una
  muestra válida, ejecuta `bmp280_zero()` una vez e imprime
  `BMP ZERO src=manual`; para repetir, salir y volver. `NUM_VALUES_DEBUG 10`.
- `DEBUG_TYPE_PRESSURE_SWEEP=11` (barrido F3): `NUM_VALUES_DEBUG 11`; 10 →
  `INFO_LED_E` fijo, 11 → LEDs A–E encendidos (patrón distinto; solo hay 10
  LEDs). Niveles 0,5,10,15,20 %; 10 s por nivel (2 s rampa + 8 s estable);
  `P_demo0` = última `p_pa` del primer tramo 0 %; `BMP ZERO src=sweep`;
  `BMP STEP fan=N` al inicio y `BMP STEP END` al final; un `BMP` por muestra con
  p_pa/dp_pa/mmh2o/g/fan; al terminar `BMP OFF` y fan 0. Sin superar 20 %.
  Salir y volver a entrar repite el barrido (reset de `done`/nivel).
- Formato estable key=value (el parser ignora claves desconocidas):
  - `BMP INIT id=0x%02X chip=%s`
  - `BMP CAL t1=%u t2=%d t3=%d p1=%u p2=%d p3=%d p4=%d p5=%d p6=%d p7=%d p8=%d p9=%d`
  - `BMP CFG mode=normal osrs_t=2 osrs_p=16 iir=4 read_hz=20 divider=%u area_cm2=%.2f area_nom_cm2=%.2f area_eff_cm2=%.4f`
  - F1: `BMP t=%lu id=0x%02X adc_t=%ld adc_p=%ld fan=%u spi_us=%.1f upd_us=%.1f`
  - F2/F3 añaden: `t_c=%.2f p_pa=%.2f p_hpa=%.3f dp_pa=%.2f mmh2o=%.3f g=%.2f base=%u`
  - `BMP DEMO t=%lu fan=0` (entrada), `BMP WAIT id=0x%02X` (sin muestra),
    `BMP ZERO src=manual|demo|sweep t=%lu p_pa=%.2f base=%u`,
    `BMP STEP fan=%u`, `BMP STEP END`, `BMP OFF` (salida).
- Antes de `BMP ZERO src=demo`, `dp_pa` usa el baseline de arranque/manual
  (informativo); después `P_demo0`. El harness puede recalcular desde `p_pa`.
- `printf` float ya está habilitado (`platformio.ini:19`); la tasa es 20 Hz y
  ~200 bytes/línea, muy por debajo de 115200 baudios.

### 5.8 Banco y evidencia

- `tools/bench/_pressure_bench.py`:
  - `--self-test`: fixture + vector datasheet + asserts P1/P2/P3 con casos
    PASS/FAIL; no abre puerto.
  - `--capture --port --baud --timeout --output`: abre el puerto, imprime
    `READY` y lee líneas `BMP`; escribe `capture.txt` (P2 puede usar
    `capture_auto.txt`/`capture_zero.txt`) y `run.txt`.
  - `--analyze --test P1|P2|P3 --capture ... --output ...`:
    `--scale-off-grams`/`--scale-on-grams` en P3 (si no se pasan, el wrapper los
    pide tras la captura); escribe `summary.txt` y `MANIFEST.md`
    (`Test | Comando | Commit | MD5 | Resultado | Ficheros`).
- `tools/bench/_pressure_bench.sh`: args comunes, `--dry-run` (no abre puerto),
  captura + análisis, códigos 0 PASS / 1 fallo / 2 uso. La captura serie usa
  `termios`/`select` del stdlib, reutilizando el patrón de
  `tools/robotracer_overlay.py:236-352`; no añade `pyserial`.
- `P1.sh`, `P2.sh`, `P3.sh`: envoltorios con ID y salida por defecto.
- Evidencia: `evidence/pressure/F1/P1/`, `F2/P2/`, `F3/P3/` con `capture.txt`,
  `summary.txt`, `run.txt`, `MANIFEST.md`; gate en
  `evidence/pressure/F<fase>/gate.txt`; self-test en `host.txt`; índice de fase
  en `evidence/pressure/F<fase>/MANIFEST.md`. El manifiesto registra el SHA del
  código bajo prueba y el estado del árbol.
- Umbrales (salen del contrato, no de lo observado):
  - **P1**: `|Δadc_p|` con `Δadc_p = media(adc_p)ON_estable − media(adc_p)OFF`
    ≥5σ(adc_p) del tramo OFF y ≥20 counts. **No se exige dirección en F1**:
    el raw del BMP280 sube cuando la presión baja (`adc_p`↑ = P↓; Bosch usa
    `1048576 − adc_P`). La ventana ON excluye la rampa: se descartan los
    primeros 2 s tras el escalón a 20 % y se usan los ~6 s estables restantes.
    La dirección real se valida en F2 con la presión compensada (`p_pa`/ΔP).
  - **P2**: sobre la ventana de 2 s del cero de demo, |ΔP| OFF ≤2 Pa y σ≤1 Pa;
    ΔP ON ≥5 Pa y >5σ OFF; coherencia de unidades ≤1 %; `p_pa` del firmware vs
    Python ±0,5 Pa.
  - **P3**: `m_báscula ≥10 g` y `|m_presión/m_báscula − 1| ≤0,10`.
  - Timing en todas: SPI ≤25 µs y update ≤60 µs. Las medias ON de P2/P3 usan
    la misma ventana estable que P1 (sin la rampa del ventilador).
  Son umbrales absolutos: no se escalan con el setpoint y se mantienen al pasar
  el escalón a 20 %. Si a 20 % no se alcanzan, el resultado es FAIL/bloqueo y se
  reabre el contrato con el usuario; no se bajan a posteriori.
- **Nota P1 (2026-12-10)**: la captura de P1 ya es válida. El `adc_p` sube con
  el ventilador y la presión compensada baja 728 Pa (102331,1 → 101602,8 Pa;
  P_OFF 1023 hPa coherente con el nivel del mar; 146 Pa térmicos), así que el
  montaje y el sensor están bien. El FAIL fue del criterio de dirección anterior,
  ya corregido a magnitud. Se reanaliza
  `capture.txt` con el harness corregido (|Δadc_p| + ventana ON estable); **no
  se repite banco**.

### 5.9 Barrido de succión, curvas y calibración

- **Modo 11** (`DEBUG_TYPE_PRESSURE_SWEEP`): niveles 0,5,10,15,20 %, sin
  superar 20 %; 10 s por nivel (2 s rampa descartada + 8 s estable); `P_demo0`
  del primer tramo 0 %; marcadores `BMP STEP fan=N`/`BMP STEP END`; un `BMP`
  por muestra con `p_pa`, `dp_pa`, `mmh2o`, `g`, `fan`; al terminar `BMP OFF` y
  ventilador a 0.
- **P3 autónomo** (robot en fuente, sin báscula): por nivel, media/σ en la
  ventana estable; `ΔP_i=P_demo0−p_pa_i`; monotonía no decreciente con
  tolerancia `ΔP_{i+1} ≥ ΔP_i − max(1 Pa, 2σ_i)`; `ΔP(20 %) ≥ ΔP(5 %)`;
  `|mean ΔP(0 %)| ≤2 Pa` sobre los **8 s estables**; `σ(0 %) ≤1 Pa` sobre los
  **2 s previos a `P_demo0`** (misma base que P2), no sobre los 8 s; la deriva
  de 0 % (Pa/s, pendiente de `p_pa` en los 8 s) se reporta informativa;
  coherencia `mmh2o=ΔP/9,80665` y `g=ΔP×A_eff×0,01019716`: 0 % absoluta
  ≤5 Pa, 5–20 % relativa ≤1 %; 20 % ≈349 g (no 357,6); ΔP/mmH2O no cambian;
  `BMP OFF`; timing SPI≤25 µs/update≤60 µs.
- **Gráficas**: `tools/plot_suction_curve.py --capture <capture.txt>
  --output-dir evidence/pressure/F3/P3` calcula media/σ por nivel y escribe
  `suction_curve.png` (X % PWM; Y ΔP en Pa/hPa/mmH2O y gramos) y
  `suction_curve.csv` (`level_pct,delta_pa,sigma_pa,mmh2o,g,n`). Para 0 %,
  `delta_pa` es la media de los 8 s y `sigma_pa` la σ de los 2 s previos a
  `P_demo0`; `n` es el de la media; la deriva 0 % va en `summary.txt`. Sin
  dependencias nuevas: matplotlib/numpy ya están.
- **Evidencia P3 autónomo**:
  `evidence/pressure/F3/P3/{MANIFEST.md,capture.txt,summary.txt,suction_curve.png,suction_curve.csv}`.
- **P3-scale humano**: robot plano sobre báscula, cable sin tensión; modo 11
  (LEDs A–E); `m0` en los últimos 3 s del tramo 0 %, `m20` en los últimos 3 s
  del tramo 20 % (fan máximo 20 %), SELECT para salir. `m_succ=|m0−m20|` (signo
  absoluto documentado); `m_presión` de P3 al 20 % **con A_nom** (357,605254 g;
  no el g ya corregido con A_eff); `A_eff=A_nom×m_succ/m_presión`; criterio
  `|A_eff/A_nom−1|≤0,10`; registrar `A_eff` en ROADMAP/BENCH, sin EEPROM.
  **P3 no cierra hasta este paso**; añade `P3/scale.txt`.
- **Resultado P3-scale 2026-12-10**: pull 349 g (sin peso del robot),
  g_presión nominal 357,605254 g, `A_eff=37,3296 cm²`, ratio 0,9759, PASS
  (2,4 %). **D15**: el firmware usa `A_eff`; A_nom queda como referencia; el
  barómetro a 20 % debe mostrar ≈349 g, no 357,6 g.
- **Datos P3 2026-12-10**: ΔP 1,09/132,76/388,96/640,37/916,84 Pa; σ(0,2 s)
  0,84 (8 s 1,30 info); σ 17,33/17,79/22,14/23,50 (5–20); n=156; mean
  ΔP(0,8 s)=1,09≤2; monotonía/20≥5/unidades 0,004 %/timing OK; deriva 0 %
  −0,22 Pa/s info; P3-scale pull 349; g20 349 (A_eff).
- **Fuera de alcance**: log SRAM, EEPROM, control; no se supera 20 %.

## 6. Fases

Todas las fases cerradas; feature completada 2026-12-10. Decisiones D1–D15
conservadas.

### Fase 1 — Driver BMP280: init, raw y demo

- **Estado**: cerrada — review pass (`reviews/2026-12-10-F1.md`).
- **Objetivo**: dejar el BMP280 inicializado y configurado, leer raw de
  temperatura/presión a 20 Hz desde el slot batería, exponer getters raw y
  publicar una línea `BMP` en la demo de succión, sin compensar ni baseline.
- **Hecho cuando**:
  - `bmp280_init()` detecta el chip, lee la calibración, configura normal mode
    (OSR/IIR) e imprime `BMP INIT`/`BMP CAL`/`BMP CFG`.
  - `bmp280_update()` se ejecuta en el slot batería con divisor 50, no espera
    conversión, descarta `0x80000` y publica raw y ciclos DWT.
  - La demo 9 imprime líneas `BMP` a 20 Hz con 2 s a `fan=0` y luego `fan=20`;
    al salir apaga el ventilador e imprime `BMP OFF`.
  - P1 PASS con robot o con la captura existente reanalizada: `|Δadc_p|`
    (media ON estable − media OFF) ≥5σ OFF y ≥20 counts, sin exigir dirección;
    timing en presupuesto. La convención raw↑=P↓ queda documentada y F2 valida
    el signo con la presión compensada.
- **No incluye**: compensación a Pa/°C, ΔP, baseline, cero, unidades, gramos,
  báscula, log SRAM y control.
- **Ficheros**: `include/bmp280.h`, `src/bmp280.c`, `src/setup.c`,
  `src/sys_tick.c`, `include/debug.h`, `src/debug.c`,
  `tools/bench/_pressure_bench.py`, `_pressure_bench.sh`, `P1.sh`,
  `tools/fixtures/pressure_capture.txt`; docs `BENCH.md`/`PROGRESS.md`.
- **Tests de aceptación**:

  | ID | Criterio | Comando | Esperado | Evidencia |
  |---|---|---|---|---|
  | H1 | Gate F1 | `./tools/gate.sh` | `SUCCESS` | `evidence/pressure/F1/gate.txt` |
  | H2 | Self-test parser/asserts F1 | `python3 tools/bench/_pressure_bench.py --self-test` | `PASS` (casos raw) | `evidence/pressure/F1/host.txt` |
  | P1 | Banco: \|Δadc_p\| con ventilador y timing | `tools/bench/P1.sh` | \|Δadc_p\| = \|media ON estable − media OFF\| ≥5σ OFF y ≥20 counts; sin dirección (raw↑=P↓); ventana ON sin rampa; SPI ≤25 µs; update ≤60 µs; `BMP OFF` | `evidence/pressure/F1/P1/MANIFEST.md` |

- **Banco (robot sí)**: robot sobre superficie plana, falda montada; el script
  captura la demo completa y el operador sale para observar `BMP OFF`.
- **Gate**: `./tools/gate.sh` desde `source_code`.
- **Evidencia**: `evidence/pressure/F1/gate.txt`, `host.txt`, `P1/` (capture,
  summary, run y `MANIFEST.md`); índice `evidence/pressure/F1/MANIFEST.md`.
- **Riesgos**: variante BME280 (se avisa y se continúa); sensor ausente (init
  falla y P1 falla); carrera de SPI en init (sección crítica); demo que deja el
  ventilador encendido (parada explícita).
- **Fuera de alcance**: ver "No incluye".

### Fase 2 — Compensación, baseline, ΔP y unidades

- **Estado**: cerrada — review pass (`reviews/2026-12-10-F2.md`).
- **Objetivo**: convertir raw a °C/Pa mediante las fórmulas integer, medir
  contra el cero de demo (2 s a `fan=0`) y el re-cero manual, y mostrar Pa, hPa,
  ΔP, mmH2O y gramos con A_eff (D15; A_nom solo referencia) en la demo.
- **Hecho cuando**:
  - La demo 9 añade `t_c`, `p_pa`, `p_hpa`, `dp_pa`, `mmh2o`, `g` y `base`; a
    los 2 s de `fan=0` ejecuta `bmp280_zero()` y emite `BMP ZERO src=demo`;
    después 8 s a `fan=20`; al salir vuelve a 0 % y emite `BMP OFF`.
  - El baseline de arranque sigue tras 500 ms + 8 muestras (informativo); el
    modo 10 ejecuta un cero one-shot y emite `BMP ZERO src=manual`.
  - P2 PASS: A sin cero manual + B con `BMP ZERO`; en ambas `P_demo0` = última
    `p_pa` de los 2 s a `fan=0`; `|mean(P_demo0−p_pa)| ≤2 Pa` y `σ≤1 Pa` en esa
    ventana; `ΔP_ON ≥5 Pa` y `>5σ OFF`; deriva boot/manual→demo informativa;
    unidades coherentes y `p_pa` del firmware coincide con la referencia Python.
- **No incluye**: calibración de gramos con báscula, ajuste del área efectiva,
  log SRAM, EEPROM y control.
- **Ficheros**: `include/bmp280.h`, `src/bmp280.c`, `include/debug.h`,
  `src/debug.c`, `src/menu_configs.c`, `tools/bench/_pressure_bench.py`,
  `P2.sh`; docs.
- **Tests de aceptación**:

  | ID | Criterio | Comando | Esperado | Evidencia |
  |---|---|---|---|---|
  | H1 | Gate F2 | `./tools/gate.sh` | `SUCCESS` | `evidence/pressure/F2/gate.txt` |
  | H2 | Self-test compensación/unidades/cero demo | `python3 tools/bench/_pressure_bench.py --self-test` | `PASS` (vector datasheet y casos P2/cero demo) | `evidence/pressure/F2/host.txt` |
  | P2 | Banco: cero de demo, OFF estable, unidades y ΔP | `tools/bench/P2.sh` | A sin cero manual + B con `BMP ZERO`; `P_demo0` = última `p_pa` de los 2 s `fan=0`; \|mean(P_demo0−p_pa)\| ≤2 Pa y σ≤1 Pa en esa ventana; ΔP_ON ≥5 Pa y >5σ OFF; deriva boot/manual→demo informativa; coherencia ≤1 %; `p_pa` vs Python ±0,5 Pa; timing | `evidence/pressure/F2/P2/MANIFEST.md` |

- **Banco (robot sí)**: pasada A con cero de demo (sin cero manual) y demo;
  pasada B con `BMP ZERO` manual (robot levantado/ventilador parado) + cero de
  demo sobre superficie plana; el script captura ambas y valida.
- **Gate**: `./tools/gate.sh`.
- **Evidencia**: `evidence/pressure/F2/gate.txt`, `host.txt`, `P2/` (captura A/B,
  summary, run y `MANIFEST.md`); índice `evidence/pressure/F2/MANIFEST.md`.
- **Riesgos**: baseline de arranque contaminado si el ventilador gira al
  arrancar (power cycle con ventilador parado); deriva térmica/ambiental entre
  baseline y demo (se reporta; el cero de demo la reduce); ruido del sensor
  (OSR x16 + IIR 4).
- **Fuera de alcance**: calibración con báscula (F3).

### Fase 3 — Barrido 0–20 %, curvas y calibración con báscula

- **Estado**: cerrada — review pass-with-findings; findings D15 cerrados en
  `89fc06e` (`reviews/2026-12-10-F3.md`, `reviews/2026-12-10-final.md`).
- **Objetivo**: añadir la demo de barrido 0–20 % y las curvas presión/gramos,
  ejecutar P3 autónomo en el robot y dejar P3-scale (báscula) como paso humano
  documentado.
- **Hecho cuando**:
  - Modo 11: niveles 0,5,10,15,20 % (sin superar 20 %), 10 s por nivel (2 s
    rampa + 8 s estable), `P_demo0` del primer 0 %, `BMP STEP fan=N`/`BMP STEP
    END`, `BMP` por muestra y `BMP OFF` con fan 0 al salir.
  - P3 autónomo PASS: monotonía con `ΔP_{i+1} ≥ ΔP_i − max(1 Pa, 2σ_i)`;
    `ΔP(20 %) ≥ ΔP(5 %)`; `|mean ΔP(0 %)| ≤2 Pa` sobre los 8 s estables y
    `σ(0 %) ≤1 Pa` sobre los 2 s previos a `P_demo0`; deriva de 0 % (Pa/s)
    informativa; coherencia mmH2O/g ≤1 %; `BMP OFF`; timing SPI≤25 µs/update
    ≤60 µs; PNG y CSV. La captura existente se reanaliza sin repetir banco.
  - P3-scale humano: báscula `m0`/`m20` o pull `--m-succ` (sin peso del robot);
    `m_succión` al 20 %; `g_presión` nominal (A_nom); `A_eff=A_nom×m_succión/
    g_presión`; `|A_eff/A_nom−1| ≤0,10`; resultado pull 349 g → `A_eff=37,33 cm²`,
    ratio 0,976, PASS. **D15**: firmware usa `A_eff`; A_nom referencia; 20 %≈349 g.
- **No incluye**: log SRAM, EEPROM, control, >20 % o barrido de más niveles.
- **Ficheros**: `include/debug.h` (+11), `src/menu_configs.c` (11), `src/debug.c`
  (barrido), `tools/plot_suction_curve.py`, `tools/bench/P3.sh`,
  `tools/bench/_pressure_bench.py`; docs `BENCH.md`, `PROGRESS.md`.
- **Tests de aceptación**:

  | ID | Criterio | Comando | Esperado | Evidencia |
  |---|---|---|---|---|
  | H1 | Gate F3 | `./tools/gate.sh` | `SUCCESS` | `evidence/pressure/F3/gate.txt` |
  | H2 | Self-test harness + plot + scale | `python3 tools/bench/_pressure_bench.py --self-test`, `python3 tools/plot_suction_curve.py --self-test` y `python3 tools/bench/_pressure_scale.py --self-test` | `PASS` | `evidence/pressure/F3/host.txt` |
  | P3 | Barrido/curvas autónomo | `tools/bench/P3.sh` | niveles 0–20 %, monotonía, 20≥5; `\|mean ΔP(0)\|≤2 Pa` (8 s) y `σ(0)≤1 Pa` (2 s); deriva 0 % informativa; coherencia, `BMP OFF`, timing; PNG/CSV | `evidence/pressure/F3/P3/MANIFEST.md` |
  | P3-scale | Báscula/pull (humano) | `tools/bench/P3.sh --scale …` | `A_eff=37,33 cm²`; ratio 0,976, PASS; `\|A_eff/A_nom−1\|≤0,10`; firmware A_eff | `evidence/pressure/F3/P3/scale.txt` |

- **Banco**: P3 robot en fuente (sin báscula); P3-scale robot sobre báscula.
- **Gate**: `./tools/gate.sh`.
- **Evidencia**: `evidence/pressure/F3/gate.txt`, `host.txt`, `P3/` con
  `MANIFEST.md`, `capture.txt`, `summary.txt`, `suction_curve.png`,
  `suction_curve.csv` y `scale.txt`; índice `evidence/pressure/F3/MANIFEST.md`.
- **Calibración**: D15: firmware A_eff=37,3296 (pull 349 g, ratio 0,9759, PASS);
  A_nom=38,25 referencia; sin EEPROM; ΔP/mmH2O/hPa no cambian; 20 %≈349.
- **Riesgos**: monotonía con ruido (tolerancia `max(1 Pa,2σ)`); techo 20 %;
  báscula/signo (`|m_succ|` si invierte); área efectiva no lineal (±10 %);
  P3-scale cerrado con pull; báscula opcional.
- **Fuera de alcance**: ver "No incluye".

## 7. Gate

```bash
./tools/gate.sh
```

Debe terminar en `SUCCESS` en cada fase. No hay suite de unit tests; el
self-test del harness y los scripts de banco son la verificación adicional.

## 8. Riesgos y preguntas abiertas

| Riesgo/pregunta | Impacto | Mitigación/plan |
|---|---|---|
| ¿BMP280 o BME280 poblado? | Medio | `bmp280_init()` lee 0xD0; 0x58 OK, 0x60 avisa y usa la misma ruta de presión/temperatura; otro ID falla. |
| Sensor no responde / SPI mal | Alto | `BMP INIT` con error, P1 falla; revisar CS PB15, SPI3 y alimentación. |
| Carrera SPI con SRAM/MPU | Alto | Slots secuenciales; `sram_log_is_paused()` en runtime; PRIMASK en init; no se toca el orden de slots. |
| Presupuesto del ISR | Medio | Fórmulas integer, 20 Hz, DWT y asserts ≤25/≤60 µs; si falla, bajar a 10 Hz (divisor 100) sin cambiar el contrato de unidades. |
| Baseline de arranque contaminado | Medio | Es informativo; el cero de medida es el de demo (2 s a `fan=0`); power cycle con ventilador parado. |
| Deriva térmica/ambiental del cero | Bajo/Medio | Cero de demo a 2 s; la deriva boot/manual→demo se reporta (no assert); umbrales OFF 2 Pa/1 Pa sin cambios; no EEPROM. |
| Báscula con poca resolución | Medio | Exigir ≥10 g de delta; preferir 0,1 g; si no, repetir con más carga/sellado. |
| Falda no sella | Alto | P1/P2 fallan; revisar montaje; el cero con robot levantado debe ser ≈ ambiente. |
| El ventilador queda encendido | Alto | Parada explícita al cambiar/salir de la demo y `BMP OFF`; P1/P2 lo observan. |
| `SRAM_TYPE_PRESSURE` futuro | Bajo | Fuera de alcance; si se hace, tipo nuevo y printer, sin ampliar structs existentes. |
| Sin suite de unit tests C | Bajo | Gate + self-test Python + vector datasheet + comparación firmware/Python en P2. |

## 9. Enlaces

- `PROGRESS.md`, `BENCH.md`, `HISTORY.md`, [DESIGN.md](DESIGN.md).
- `src/bmp280.c`, `include/bmp280.h`, `src/setup.c`, `src/sys_tick.c`,
  `src/debug.c`, `include/debug.h`, `src/menu_configs.c`.
- BMP280 datasheet BST-BMP280-DS001-26, §3.11 (compensación) y §4.2 (modos).
- Evidencia: `evidence/pressure/F1/`, `evidence/pressure/F2/`,
  `evidence/pressure/F3/`.

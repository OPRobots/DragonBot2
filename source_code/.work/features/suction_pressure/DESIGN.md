# DESIGN — Presión de succión (BMP280)

> Contrato estable de F1/F2 (datasheet, registros, constantes, init/SPI) que no
> cabe en el presupuesto del ROADMAP. El estado vive en `PROGRESS.md`, el banco
> en `BENCH.md` y el barrido/curvas/calibración de F3 en `ROADMAP.md` §5.9 y la
> ficha F3. Rama `feat/suction_pressure`, base `main@6cbd4b26`.

## 1. Datasheet BMP280

- Normal mode, OSR presión x16, OSR temperatura x2, IIR coef. 4, t_sb 0,5 ms:
  conversión ~40 ms (≈25 Hz); lectura a 20 Hz.
- Compensación integer Bosch (BST-BMP280-DS001-26 §3.11.3): temperatura en
  0,01 °C y presión en Q24.8 (Pa×256). La presión usa `int64_t` (~1400 ciclos en
  Cortex-M3); la temperatura 32-bit (~46 ciclos). En M4 a 168 MHz son ~8-10 µs;
  no se usan las fórmulas float.
- Vector de la datasheet para el self-test: calibración
  `27504, 26435, -1000, 36477, -10685, 3024, 2855, 140, -7, 15500, -14600, 6000`;
  `adc_t=519888`, `adc_p=415148` → 25,08 °C y 100653,25 Pa
  (Q24.8 = 25767233; integer truncado = 100653).
- La falda cierra por succión, no es vacío perfecto; el puerto del sensor está
  expuesto al volumen de la cavidad. Con el ventilador parado y el robot
  levantado, el cero debe quedar ≈ ambiente.
- Montaje verificado (2026-12-10): BMP280 bajo la PCB, en la cavidad de la falda;
  el ventilador centrífugo aspira por un agujero de la PCB y expulsa radialmente
  por arriba. Por eso el sensor ve la depresión de la cavidad; el `adc_p` sube al
  bajar la presión (la compensación usa `1048576 − adc_P`).

## 2. Constantes y registros

```c
#define BMP280_CHIP_ID_REG       0xD0
#define BMP280_ID_BMP280         0x58
#define BMP280_ID_BME280         0x60
#define BMP280_RESET_REG         0xE0
#define BMP280_RESET_CMD         0xB6
#define BMP280_STATUS_REG        0xF3
#define BMP280_CTRL_MEAS_REG     0xF4
#define BMP280_CONFIG_REG        0xF5
#define BMP280_DATA_REG          0xF7   /* 6 bytes: P msb/lsb/xlsb, T msb/lsb/xlsb */
#define BMP280_CALIB_REG         0x88   /* 24 bytes: T1..T3, P1..P9 */
#define BMP280_CTRL_MEAS_NORMAL  0x57   /* osrs_t=x2, osrs_p=x16, mode=normal */
#define BMP280_CONFIG_IIR4       0x08   /* t_sb=0,5 ms, filter=coef.4, spi3w=off */
#define BMP280_READ_DIVIDER      50     /* 1 kHz / 50 = 20 Hz; rango 50..100 */
#define BMP280_BASELINE_DELAY_MS 500    /* asentamiento tras init */
#define BMP280_BASELINE_SAMPLES  8      /* 400 ms a 20 Hz */
#define BMP280_SUCTION_AREA_NOMINAL_CM2    38.25f   /* 51x75 mm; referencia */
#define BMP280_SUCTION_AREA_EFFECTIVE_CM2  37.3296f /* pull 349 g; D15 */
#define BMP280_GRAVITY_M_S2      9.80665f
#define BMP280_PA_PER_MMH2O      9.80665f
```

Los gramos usan `BMP280_SUCTION_AREA_EFFECTIVE_CM2` (D15). La nominal es solo
referencia geométrica/documental; no se usa en el cálculo de `g`.

La calibración (24 bytes) se lee en burst desde `0x88`, little-endian; `T1` y
`P1` son `uint16_t`, el resto `int16_t`. Se parsea byte a byte (sin casts sobre
el buffer) para evitar alineación/packing. `BMP280_READ_DIVIDER` se valida en
compilación con `#if < 50 || > 100` (20..10 Hz con el slot a 1 kHz).

## 3. Init, SPI e ISR

- `bmp280_init()` se llama al final de `setup()`, después de `setup_sram()` y
  `odometry_init()` (`src/setup.c:429-431`), con el SysTick ya activo.
- Orden: leer ID (0xD0) → reset (0xE0=0xB6) → `delay(3)` → esperar `status.bit0`
  (`im_update`) a 0, timeout 10 ms (`delay(1)` entre lecturas) → leer calibración
  → escribir `config=0x08` y `ctrl_meas=0x57` → dejar SPI en fast.
- Cada transacción y cada cambio de baudrate van en una sección crítica local
  que guarda/restaura PRIMASK (`cpsid i`/`cpsie i`, patrón `src/sram.c:99-110`).
  No se usa `nvic_disable_irq(NVIC_SYSTICK_IRQ)` porque `NVIC_SYSTICK_IRQ` es
  especial en libopencm3; PRIMASK cubre también DMA/USART durante ~40 µs como
  máximo en init.
- Las esperas (`delay(3)`, `delay(1)`) se hacen con IRQ habilitadas y el flag
  `initialized` a false, de modo que el slot batería no toca el BMP.
- Runtime: `src/sys_tick.c`, `case SYS_TICK_SLOT_BATTERY:` →
  `update_battery_voltage(); bmp280_update(); break;`. `bmp280_update()` lleva
  el divisor 50 y retorna si `!initialized` o `sram_log_is_paused()`.
- Dentro del ISR no hace falta sección crítica: el SysTick no se preempta a sí
  mismo y los slots son secuenciales. El burst y la conmutación slow/fast caben
  en el presupuesto de D11.
- `bmp280_init()` imprime `BMP INIT`, `BMP CAL` y `BMP CFG`; el ID y los
  coeficientes quedan en la captura para el análisis offline.

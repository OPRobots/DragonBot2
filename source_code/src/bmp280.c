#include "bmp280.h"

#include <stdio.h>

#include "delay.h"
#include "sram.h"
#include "setup.h"

#define BMP280_STATUS_IM_UPDATE 0x01
#define BMP280_ADC_INVALID 0x80000

/* Límites de cordura de la muestra compensada (ROADMAP §5.5). */
#define BMP280_TEMP_MIN_CENTI (-4000)
#define BMP280_TEMP_MAX_CENTI 8500
#define BMP280_PRESSURE_MIN_PA 30000.0f
#define BMP280_PRESSURE_MAX_PA 110000.0f

typedef struct {
  uint16_t t1;
  int16_t t2;
  int16_t t3;
  uint16_t p1;
  int16_t p2;
  int16_t p3;
  int16_t p4;
  int16_t p5;
  int16_t p6;
  int16_t p7;
  int16_t p8;
  int16_t p9;
} bmp280_calib_t;

static bool initialized = false;
static bool has_sample_flag = false;
static uint8_t chip_id = 0;
static uint8_t read_divider = 0;

static volatile int32_t raw_temperature = 0;
static volatile int32_t raw_pressure = 0;
static volatile uint32_t spi_cycles = 0;
static volatile uint32_t update_cycles = 0;

/* Valores compensados y derivados: se calculan en el slot y los getters solo
 * leen. No hay snapshot coherente entre campos (ROADMAP §5.2). */
static volatile int32_t t_fine = 0;
static volatile float temperature_c = 0.0f;
static volatile float pressure_pa = 0.0f;
static volatile float pressure_hpa = 0.0f;
static volatile float delta_pa = 0.0f;
static volatile float delta_mmh2o = 0.0f;
static volatile float suction_grams = 0.0f;

/* Baseline automático (RAM, una vez al arrancar) y cero manual one-shot. */
static volatile bool has_baseline_flag = false;
static volatile bool zero_pending = false;
static volatile float ambient_pa = 0.0f;
static uint32_t baseline_start_ms = 0;
static uint8_t baseline_count = 0;
static uint64_t baseline_sum_q24_8 = 0;

static bmp280_calib_t calibration;

/* Guarda/restaura PRIMASK (mismo patrón que src/sram.c:99-110). */
static inline uint32_t bmp280_irq_save(void) {
  uint32_t primask;
  __asm__ volatile("mrs %0, primask" : "=r"(primask));
  __asm__ volatile("cpsid i" ::: "memory");
  return primask;
}

static inline void bmp280_irq_restore(uint32_t primask) {
  if ((primask & 1u) == 0u) {
    __asm__ volatile("cpsie i" ::: "memory");
  }
}

static void bmp280_select(void) {
  gpio_clear(GPIOB, GPIO15);
}

static void bmp280_deselect(void) {
  gpio_set(GPIOB, GPIO15);
}

/* Transacciones SPI sin protección: el llamador ya está en sección crítica o
 * dentro del ISR del SysTick (los slots no se preemptan). */
static uint8_t bmp280_read_reg_raw(uint8_t reg) {
  bmp280_select();
  spi_xfer(SPI3, reg | 0x80);
  uint8_t value = spi_xfer(SPI3, 0xFF);
  bmp280_deselect();
  return value;
}

static void bmp280_write_reg_raw(uint8_t reg, uint8_t value) {
  bmp280_select();
  spi_xfer(SPI3, reg & 0x7F);
  spi_xfer(SPI3, value);
  bmp280_deselect();
}

static void bmp280_read_burst_raw(uint8_t reg, uint8_t *buffer, uint8_t length) {
  bmp280_select();
  spi_xfer(SPI3, reg | 0x80);
  for (uint8_t i = 0; i < length; i++) {
    buffer[i] = spi_xfer(SPI3, 0xFF);
  }
  bmp280_deselect();
}

/* Acceso desde thread mode: cada transacción va a velocidad lenta y vuelve a
 * fast con las interrupciones enmascaradas (PRIMASK). Las esperas del init se
 * hacen fuera, con `initialized` a false para que el slot no toque el BMP. */
static uint8_t bmp280_read_reg_locked(uint8_t reg) {
  uint32_t primask = bmp280_irq_save();
  spi_set_baudrate_slow();
  uint8_t value = bmp280_read_reg_raw(reg);
  spi_set_baudrate_fast();
  bmp280_irq_restore(primask);
  return value;
}

static void bmp280_write_reg_locked(uint8_t reg, uint8_t value) {
  uint32_t primask = bmp280_irq_save();
  spi_set_baudrate_slow();
  bmp280_write_reg_raw(reg, value);
  spi_set_baudrate_fast();
  bmp280_irq_restore(primask);
}

static void bmp280_read_calib_locked(uint8_t *buffer) {
  uint32_t primask = bmp280_irq_save();
  spi_set_baudrate_slow();
  bmp280_read_burst_raw(BMP280_CALIB_REG, buffer, 24);
  spi_set_baudrate_fast();
  bmp280_irq_restore(primask);
}

static int16_t bmp280_decode_le16(const uint8_t *buffer) {
  return (int16_t)((uint16_t)buffer[0] | ((uint16_t)buffer[1] << 8));
}

static uint16_t bmp280_decode_le16_unsigned(const uint8_t *buffer) {
  return (uint16_t)buffer[0] | ((uint16_t)buffer[1] << 8);
}

static void bmp280_parse_calibration(const uint8_t *buffer) {
  calibration.t1 = bmp280_decode_le16_unsigned(&buffer[0]);
  calibration.t2 = bmp280_decode_le16(&buffer[2]);
  calibration.t3 = bmp280_decode_le16(&buffer[4]);
  calibration.p1 = bmp280_decode_le16_unsigned(&buffer[6]);
  calibration.p2 = bmp280_decode_le16(&buffer[8]);
  calibration.p3 = bmp280_decode_le16(&buffer[10]);
  calibration.p4 = bmp280_decode_le16(&buffer[12]);
  calibration.p5 = bmp280_decode_le16(&buffer[14]);
  calibration.p6 = bmp280_decode_le16(&buffer[16]);
  calibration.p7 = bmp280_decode_le16(&buffer[18]);
  calibration.p8 = bmp280_decode_le16(&buffer[20]);
  calibration.p9 = bmp280_decode_le16(&buffer[22]);
}

/* Compensación integer Bosch (BST-BMP280-DS001-26 §3.11.3).
 * Temperatura en 0,01 °C y actualiza t_fine; presión en Q24.8. */
static int32_t bmp280_compensate_temperature(int32_t adc_t) {
  int32_t var1 = ((((adc_t >> 3) - ((int32_t)calibration.t1 << 1))) *
                  ((int32_t)calibration.t2)) >>
                 11;
  int32_t var2 = (((((adc_t >> 4) - ((int32_t)calibration.t1)) *
                    ((adc_t >> 4) - ((int32_t)calibration.t1))) >>
                   12) *
                  ((int32_t)calibration.t3)) >>
                 14;
  t_fine = var1 + var2;
  return (t_fine * 5 + 128) >> 8;
}

static uint32_t bmp280_compensate_pressure(int32_t adc_p) {
  int64_t var1 = ((int64_t)t_fine) - 128000;
  int64_t var2 = var1 * var1 * (int64_t)calibration.p6;
  var2 = var2 + ((var1 * (int64_t)calibration.p5) << 17);
  var2 = var2 + (((int64_t)calibration.p4) << 35);
  var1 = ((var1 * var1 * (int64_t)calibration.p3) >> 8) +
         ((var1 * (int64_t)calibration.p2) << 12);
  var1 = (((((int64_t)1) << 47) + var1) * ((int64_t)calibration.p1)) >> 33;

  if (var1 == 0) {
    return 0;
  }

  int64_t p = 1048576 - adc_p;
  p = (((p << 31) - var2) * 3125) / var1;
  var1 = (((int64_t)calibration.p9) * (p >> 13) * (p >> 13)) >> 25;
  var2 = (((int64_t)calibration.p8) * p) >> 19;
  p = ((p + var1 + var2) >> 8) + (((int64_t)calibration.p7) << 4);
  return (uint32_t)p;
}

static void bmp280_update_derived(float p_pa) {
  if (has_baseline_flag) {
    delta_pa = ambient_pa - p_pa;
    delta_mmh2o = delta_pa / BMP280_PA_PER_MMH2O;
    /* D15: la conversión a gramos usa el área efectiva calibrada. */
    suction_grams = delta_pa * (BMP280_SUCTION_AREA_EFFECTIVE_CM2 * 1e-4f) /
                    BMP280_GRAVITY_M_S2 * 1000.0f;
  } else {
    delta_pa = 0.0f;
    delta_mmh2o = 0.0f;
    suction_grams = 0.0f;
  }
}

bool bmp280_init(void) {
  initialized = false;
  has_sample_flag = false;
  chip_id = 0;
  read_divider = 0;
  raw_temperature = 0;
  raw_pressure = 0;
  spi_cycles = 0;
  update_cycles = 0;
  t_fine = 0;
  temperature_c = 0.0f;
  pressure_pa = 0.0f;
  pressure_hpa = 0.0f;
  delta_pa = 0.0f;
  delta_mmh2o = 0.0f;
  suction_grams = 0.0f;
  has_baseline_flag = false;
  zero_pending = false;
  ambient_pa = 0.0f;
  baseline_count = 0;
  baseline_sum_q24_8 = 0;

  uint8_t id = bmp280_read_reg_locked(BMP280_CHIP_ID_REG);
  chip_id = id;

  if (id != BMP280_ID_BMP280 && id != BMP280_ID_BME280) {
    printf("BMP INIT id=0x%02X chip=unknown\n", id);
    return false;
  }

  const char *chip = (id == BMP280_ID_BME280) ? "BME280" : "BMP280";
  printf("BMP INIT id=0x%02X chip=%s\n", id, chip);
  if (id == BMP280_ID_BME280) {
    printf("BMP WARN id=0x%02X chip=BME280 compatible=BMP280 presion=ok\n", id);
  }

  bmp280_write_reg_locked(BMP280_RESET_REG, BMP280_RESET_CMD);
  delay(3);

  bool im_update_clear = false;
  for (uint8_t attempt = 0; attempt < 10; attempt++) {
    if ((bmp280_read_reg_locked(BMP280_STATUS_REG) & BMP280_STATUS_IM_UPDATE) == 0) {
      im_update_clear = true;
      break;
    }
    delay(1);
  }
  if (!im_update_clear) {
    printf("BMP WARN status=timeout\n");
  }

  uint8_t calib_raw[24];
  bmp280_read_calib_locked(calib_raw);
  bmp280_parse_calibration(calib_raw);

  printf("BMP CAL t1=%u t2=%d t3=%d p1=%u p2=%d p3=%d p4=%d p5=%d p6=%d p7=%d p8=%d p9=%d\n",
         (unsigned int)calibration.t1, calibration.t2, calibration.t3,
         (unsigned int)calibration.p1, calibration.p2, calibration.p3,
         calibration.p4, calibration.p5, calibration.p6, calibration.p7,
         calibration.p8, calibration.p9);

  bmp280_write_reg_locked(BMP280_CONFIG_REG, BMP280_CONFIG_IIR4);
  bmp280_write_reg_locked(BMP280_CTRL_MEAS_REG, BMP280_CTRL_MEAS_NORMAL);

  baseline_start_ms = get_clock_ticks();
  initialized = true;

  printf("BMP CFG mode=normal osrs_t=2 osrs_p=16 iir=4 read_hz=20 divider=%u "
         "area_cm2=%.2f area_nom_cm2=%.2f area_eff_cm2=%.4f\n",
         (unsigned int)BMP280_READ_DIVIDER,
         (double)BMP280_SUCTION_AREA_EFFECTIVE_CM2,
         (double)BMP280_SUCTION_AREA_NOMINAL_CM2,
         (double)BMP280_SUCTION_AREA_EFFECTIVE_CM2);

  return true;
}

void bmp280_update(void) {
  if (!initialized || sram_log_is_paused()) {
    return;
  }

  if (read_divider + 1u < BMP280_READ_DIVIDER) {
    read_divider++;
    return;
  }
  read_divider = 0;

  uint32_t start_cycles = dwt_read_cycle_counter();

  spi_set_baudrate_slow();
  uint8_t data[6];
  bmp280_read_burst_raw(BMP280_DATA_REG, data, 6);
  spi_set_baudrate_fast();

  uint32_t spi_end_cycles = dwt_read_cycle_counter();

  int32_t adc_pressure = ((int32_t)data[0] << 12) | ((int32_t)data[1] << 4) | ((int32_t)data[2] >> 4);
  int32_t adc_temperature = ((int32_t)data[3] << 12) | ((int32_t)data[4] << 4) | ((int32_t)data[5] >> 4);

  if (adc_pressure != BMP280_ADC_INVALID && adc_temperature != BMP280_ADC_INVALID) {
    int32_t t_centi = bmp280_compensate_temperature(adc_temperature);
    uint32_t p_q24_8 = bmp280_compensate_pressure(adc_pressure);
    float p_pa = (float)p_q24_8 / 256.0f;

    if (t_centi >= BMP280_TEMP_MIN_CENTI && t_centi <= BMP280_TEMP_MAX_CENTI &&
        p_pa >= BMP280_PRESSURE_MIN_PA && p_pa <= BMP280_PRESSURE_MAX_PA) {
      raw_pressure = adc_pressure;
      raw_temperature = adc_temperature;
      temperature_c = (float)t_centi / 100.0f;
      pressure_pa = p_pa;
      pressure_hpa = p_pa / 100.0f;
      has_sample_flag = true;

      if (zero_pending) {
        /* Cero solicitado antes de la primera muestra: se aplica aquí. */
        ambient_pa = p_pa;
        has_baseline_flag = true;
        zero_pending = false;
        baseline_count = 0;
      } else if (!has_baseline_flag &&
                 (uint32_t)(get_clock_ticks() - baseline_start_ms) >= BMP280_BASELINE_DELAY_MS) {
        /* Baseline automático: media de las 8 primeras muestras válidas tras
         * el asentamiento. Ventilador parado por construcción (arranque). */
        baseline_sum_q24_8 += p_q24_8;
        baseline_count++;
        if (baseline_count >= BMP280_BASELINE_SAMPLES) {
          ambient_pa = (float)(baseline_sum_q24_8 / BMP280_BASELINE_SAMPLES) / 256.0f;
          has_baseline_flag = true;
        }
      }

      bmp280_update_derived(p_pa);
    }
  }

  spi_cycles = spi_end_cycles - start_cycles;
  update_cycles = dwt_read_cycle_counter() - start_cycles;
}

bool bmp280_has_sample(void) {
  return has_sample_flag;
}

bool bmp280_has_baseline(void) {
  return has_baseline_flag;
}

void bmp280_zero(void) {
  uint32_t primask = bmp280_irq_save();
  if (has_sample_flag) {
    ambient_pa = pressure_pa;
    has_baseline_flag = true;
    zero_pending = false;
    baseline_count = 0;
    delta_pa = 0.0f;
    delta_mmh2o = 0.0f;
    suction_grams = 0.0f;
  } else {
    zero_pending = true;
  }
  bmp280_irq_restore(primask);
}

int32_t bmp280_get_raw_temperature(void) {
  return raw_temperature;
}

int32_t bmp280_get_raw_pressure(void) {
  return raw_pressure;
}

float bmp280_get_temperature_c(void) {
  return temperature_c;
}

float bmp280_get_pressure_pa(void) {
  return pressure_pa;
}

float bmp280_get_pressure_hpa(void) {
  return pressure_hpa;
}

float bmp280_get_delta_pa(void) {
  return delta_pa;
}

float bmp280_get_delta_mmh2o(void) {
  return delta_mmh2o;
}

float bmp280_get_suction_grams(void) {
  return suction_grams;
}

uint8_t bmp280_get_chip_id(void) {
  return chip_id;
}

uint32_t bmp280_get_spi_cycles(void) {
  return spi_cycles;
}

uint32_t bmp280_get_update_cycles(void) {
  return update_cycles;
}

uint8_t bmp280_who_am_i(void) {
  return bmp280_read_reg_locked(BMP280_CHIP_ID_REG);
}

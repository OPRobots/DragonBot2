#ifndef BMP280_H
#define BMP280_H

#include <stdbool.h>
#include <stdint.h>

#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/spi.h>

#define BMP280_CHIP_ID_REG 0xD0
#define BMP280_ID_BMP280 0x58
#define BMP280_ID_BME280 0x60
#define BMP280_RESET_REG 0xE0
#define BMP280_RESET_CMD 0xB6
#define BMP280_STATUS_REG 0xF3
#define BMP280_CTRL_MEAS_REG 0xF4
#define BMP280_CONFIG_REG 0xF5
#define BMP280_DATA_REG 0xF7
#define BMP280_CALIB_REG 0x88
#define BMP280_CTRL_MEAS_NORMAL 0x57
#define BMP280_CONFIG_IIR4 0x08

#define BMP280_READ_DIVIDER 50
#if (BMP280_READ_DIVIDER < 50) || (BMP280_READ_DIVIDER > 100)
#error "BMP280_READ_DIVIDER debe estar entre 50 y 100 (20..10 Hz)"
#endif

#ifndef BMP280_SUCTION_AREA_NOMINAL_CM2
#define BMP280_SUCTION_AREA_NOMINAL_CM2 38.25f
#endif
#ifndef BMP280_SUCTION_AREA_EFFECTIVE_CM2
#define BMP280_SUCTION_AREA_EFFECTIVE_CM2 37.3296f
#endif

#define BMP280_GRAVITY_M_S2 9.80665f
#define BMP280_PA_PER_MMH2O 9.80665f

#define BMP280_BASELINE_DELAY_MS 500
#define BMP280_BASELINE_SAMPLES 8

/* Bits de bmp280_get_flags() para el log de debug. */
#define BMP280_FLAG_HAS_SAMPLE 0x01u   /* hay una muestra valida compensada */
#define BMP280_FLAG_HAS_BASELINE 0x02u /* hay presion ambiente de referencia */
#define BMP280_FLAG_ZERO_PENDING 0x04u /* cero solicitado sin muestra aun */

bool bmp280_init(void);
void bmp280_update(void);

bool bmp280_has_sample(void);
bool bmp280_has_baseline(void);
void bmp280_zero(void);

int32_t bmp280_get_raw_temperature(void);
int32_t bmp280_get_raw_pressure(void);

float bmp280_get_temperature_c(void);
float bmp280_get_pressure_pa(void);
float bmp280_get_pressure_hpa(void);
float bmp280_get_delta_pa(void);
float bmp280_get_delta_mmh2o(void);
float bmp280_get_suction_grams(void);
float bmp280_get_ambient_pa(void);
uint8_t bmp280_get_flags(void);

/* Contador monotono: +1 por cada muestra valida compensada. No se resetea al leer. */
uint32_t bmp280_get_sample_seq(void);

uint8_t bmp280_get_chip_id(void);
uint32_t bmp280_get_spi_cycles(void);
uint32_t bmp280_get_update_cycles(void);

uint8_t bmp280_who_am_i(void);

#endif

#ifndef BMP280_H
#define BMP280_H

#include <stdbool.h>
#include <stdint.h>

#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/spi.h>

/* Registros y comandos (BMP280 datasheet BST-BMP280-DS001-26). */
#define BMP280_CHIP_ID_REG 0xD0
#define BMP280_ID_BMP280 0x58
#define BMP280_ID_BME280 0x60
#define BMP280_RESET_REG 0xE0
#define BMP280_RESET_CMD 0xB6
#define BMP280_STATUS_REG 0xF3
#define BMP280_CTRL_MEAS_REG 0xF4
#define BMP280_CONFIG_REG 0xF5
#define BMP280_DATA_REG 0xF7   /* 6 bytes: P msb/lsb/xlsb, T msb/lsb/xlsb */
#define BMP280_CALIB_REG 0x88  /* 24 bytes: T1..T3, P1..P9 */
#define BMP280_CTRL_MEAS_NORMAL 0x57 /* osrs_t=x2, osrs_p=x16, mode=normal */
#define BMP280_CONFIG_IIR4 0x08      /* t_sb=0,5 ms, filter=coef.4, spi3w=off */

/** Divisor del slot batería (1 kHz) para leer a 20 Hz. Rango 50..100. */
#define BMP280_READ_DIVIDER 50
#if (BMP280_READ_DIVIDER < 50) || (BMP280_READ_DIVIDER > 100)
#error "BMP280_READ_DIVIDER debe estar entre 50 y 100 (20..10 Hz)"
#endif

/* D15: A_nom es referencia geométrica; el firmware usa A_eff para gramos. */
#ifndef BMP280_SUCTION_AREA_NOMINAL_CM2
#define BMP280_SUCTION_AREA_NOMINAL_CM2 38.25f
#endif
#ifndef BMP280_SUCTION_AREA_EFFECTIVE_CM2
#define BMP280_SUCTION_AREA_EFFECTIVE_CM2 37.3296f
#endif

/* Física de las unidades de succión (ROADMAP §5.3/§5.6). */
#define BMP280_GRAVITY_M_S2 9.80665f
#define BMP280_PA_PER_MMH2O 9.80665f

/** Asentamiento antes de promediar el baseline automático (ms). */
#define BMP280_BASELINE_DELAY_MS 500
/** Muestras válidas que se promedian para el baseline automático. */
#define BMP280_BASELINE_SAMPLES 8

/** @brief Inicializa el BMP280 (ID, reset, calibración, normal mode). */
bool bmp280_init(void);

/** @brief Lectura periódica en el slot batería; no-op si no hay init/log pausado. */
void bmp280_update(void);

/** @brief true tras la primera muestra raw válida. */
bool bmp280_has_sample(void);

/** @brief true tras el baseline automático o un cero manual. */
bool bmp280_has_baseline(void);

/** @brief Cero one-shot: fija P_ambiente a la última muestra válida. */
void bmp280_zero(void);

int32_t bmp280_get_raw_temperature(void);
int32_t bmp280_get_raw_pressure(void);

/* Valores ya calculados en el slot; los getters solo leen. */
float bmp280_get_temperature_c(void);
float bmp280_get_pressure_pa(void);
float bmp280_get_pressure_hpa(void);
float bmp280_get_delta_pa(void);
float bmp280_get_delta_mmh2o(void);
float bmp280_get_suction_grams(void);

uint8_t bmp280_get_chip_id(void);
uint32_t bmp280_get_spi_cycles(void);
uint32_t bmp280_get_update_cycles(void);

uint8_t bmp280_who_am_i(void);

#endif

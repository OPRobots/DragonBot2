#ifndef SRAM_H
#define SRAM_H

#include <stdbool.h>
#include <stdint.h>

#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/spi.h>

#include "constants.h"
#include "delay.h"
#include "sys_tick.h"

/* Tamaño del ring en RAM, en bytes. DEBE ser potencia de 2 y <= 32768. */
#define SRAM_LOG_RING_SIZE 4096u

/* Payload máximo aceptado por registro. Debe cubrir el mayor struct de log. */
#define SRAM_LOG_MAX_PAYLOAD 80u

/* Número máximo de registros que se vuelcan en una pasada del flusher. */
#define SRAM_LOG_FLUSH_BATCH_MAX 8u

/* Presupuesto de tiempo por slot de volcado (us). Debe dejar margen en el
 * slot del SysTick (125 us) para no desbordar al siguiente. */
#define SRAM_LOG_FLUSH_BUDGET_US 90u
#define SRAM_LOG_FLUSH_BUDGET_CYCLES ((SYSCLK_FREQUENCY_HZ / 1000000u) * SRAM_LOG_FLUSH_BUDGET_US)

/* Retardo (us) en los flancos de CS de la SRAM. 0 = sin retardo (más rápido).
 * Si la SRAM diera errores, subir a 1. */
#ifndef SRAM_CS_DELAY_US
#define SRAM_CS_DELAY_US 0u
#endif

/* ─────────────────────────────────────────────────────────────────────────
 * Tipos de registro y estructuras de log
 * ───────────────────────────────────────────────────────────────────────── */

typedef uint8_t sram_record_type_t;
enum {
  SRAM_TYPE_ANY = 0x00,
  SRAM_TYPE_CONTROL = 0x01,
  SRAM_TYPE_CONTROL_DEBUG = 0x02,
  SRAM_TYPE_ODOMETRY = 0x03,
  SRAM_TYPE_ODOMETRY_DEBUG = 0x04,
  SRAM_TYPE_BAROMETER = 0x05,
  SRAM_TYPE_BAROMETER_DEBUG = 0x06,
  SRAM_TYPE_YAW_STEP_DEBUG = 0x07,
  SRAM_TYPE_LOG_MACROARRAY = 0x08,
  /* ── USER TYPES (0x09 – 0xFE) ── */
  /* F2-A/D9: entradas del EKF a 1 kHz durante la vuelta (solo build debug).
   * Reproduce el ciclo a ciclo de odometry_update(): deltas crudos de encoder,
   * gyro_rate consumido, dt real y flag de muestra nueva de giro. */
  SRAM_TYPE_EKF_INPUT_DEBUG = 0x09,
  SRAM_TYPE_INVALID = 0xFE,
};

/* Todos los structs de log empiezan por timestamp_ms; sram_log lo rellena. */

/* Log de control ligero: setpoints, medida y estado básico. */
typedef struct __attribute__((packed)) {
  uint32_t timestamp_ms;
  int16_t target_linear_speed;
  int16_t ideal_linear_speed;
  float measured_linear_speed;
  float ideal_angular_speed;
  float measured_angular_speed;
  int32_t line_offset;
  float battery_voltage;
} control_log_t;

/* Log de control completo: añade ruedas, PWM y tensión angular. */
typedef struct __attribute__((packed)) {
  uint32_t timestamp_ms;
  int16_t target_linear_speed;
  int16_t ideal_linear_speed;
  float measured_linear_speed;
  float left_measured_linear_speed;
  float right_measured_linear_speed;
  float ideal_angular_speed;
  float measured_angular_speed;
  int16_t pwm_left;
  int16_t pwm_right;
  float angular_voltage;
  int32_t line_offset;
  float battery_voltage;
  uint32_t line_sensor_mask;
  uint8_t line_crossing;
} control_debug_log_t;

/* Log de odometría ligero: posición, rumbo y estado básico. */
typedef struct __attribute__((packed)) {
  uint32_t timestamp_ms;
  float position_x;
  float position_y;
  float angle;
  float linear_speed;
  float angular_speed;
  int32_t line_offset;
  uint8_t slip;
} odometry_log_t;

/* Log de odometría completo: fusión, encoders, gyro, bias, dt y varianzas. */
typedef struct __attribute__((packed)) {
  uint32_t timestamp_ms;
  float left_measured_linear_speed;
  float right_measured_linear_speed;
  float measured_angular_speed;
  int32_t left_millimeters;
  int32_t right_millimeters;
  float position_x;
  float position_y;
  float angle;
  float linear_speed;
  float encoder_omega;
  float encoder_v;
  float gyro_rate;
  float gyro_bias;
  uint8_t slip;
  float dt;
  int32_t line_offset;
  float var_x;
  float var_y;
  float var_theta;
} odometry_debug_log_t;

typedef struct __attribute__((packed)) {
  uint32_t timestamp_ms;
  float temperature_c;
  float pressure_pa;
  float suction_grams;
  uint8_t fan_speed;
} barometer_log_t;

typedef struct __attribute__((packed)) {
  uint32_t timestamp_ms;
  int32_t adc_p;
  int32_t adc_t;
  float temperature_c;
  float pressure_pa;
  float ambient_pa;
  float delta_pa;
  float suction_grams;
  uint8_t fan_speed;
  uint8_t flags;
} barometer_debug_log_t;

typedef struct __attribute__((packed)) {
  uint32_t timestamp_ms;
  uint16_t rep;
  int16_t pwm;
  float gyro_rate;
} yaw_step_debug_log_t;

/* F2-A/D9: una muestra por ciclo de odometry_update() a 1 kHz (17 B).
 *
 *  - `left_diff_ticks` / `right_diff_ticks`: deltas crudos del ciclo.
 *  - `gyro_rate`: misma medida (rad/s) que consume el EKF.
 *  - `dt`: dt real usado por el EKF (read_cycle_counter, float32); el
 *    timestamp en ms no basta para reproducir la predicción/integración.
 *  - `flags`: bit 0 = `lsm6dsr_gyro_sample_ready()` fue true en el ciclo.
 * Payload 17 B + cabecera 3 B = 20 B/registro (~98 KB por vuelta de ~4,9 s). */
#define SRAM_EKF_INPUT_FLAG_GYRO_READY 0x01u
typedef struct __attribute__((packed)) {
  uint32_t timestamp_ms;
  int16_t left_diff_ticks;
  int16_t right_diff_ticks;
  float gyro_rate;
  float dt;
  uint8_t flags;
} ekf_input_debug_log_t; /* 17 B */

/**
 * Log comodín. Si se añaden o quitan campos, actualizar
 * LOG_MACROARRAY_FIELDS, el struct anónimo y las etiquetas; los static_assert
 * de sram.c validan el tamaño. Evitar nombres reservados por otros logs:
 * pos_x, pos_y, angle, ideal_linear_speed, pwm_left, pwm_right, etc.
 *
 * Uso actual: captura de marcas en carrera (raw, umbrales 2/3, flags, fase, mm y batería).
 */
#define LOG_MACROARRAY_FIELDS 11
#define LOG_MACROARRAY_LABELS {"mark0", "mark1", "mark2", "mark3", "mark_left", "mark_right", "phase", "mm", "battery_mv", "thr2", "thr3"}
typedef struct __attribute__((packed)) {
  uint32_t timestamp_ms;
  union {
    struct {
      int32_t mark0;
      int32_t mark1;
      int32_t mark2;
      int32_t mark3;
      int32_t mark_left;
      int32_t mark_right;
      int32_t phase;
      int32_t mm;
      int32_t battery_mv;
      int32_t thr2;
      int32_t thr3;
    };
    int32_t field[LOG_MACROARRAY_FIELDS];
  };
} log_macroarray_t;

/*
 * Buffer de interpretación de registros SRAM.
 * Agregar aquí todo struct de log nuevo para que el buffer crezca solo;
 * sram_print_logs detecta y reporta registros más grandes que este union.
 */
typedef union {
  control_log_t control;
  odometry_log_t odometry;
  control_debug_log_t control_debug;
  odometry_debug_log_t odometry_debug;
  barometer_log_t barometer;
  barometer_debug_log_t barometer_debug;
  yaw_step_debug_log_t yaw_step_debug;
  ekf_input_debug_log_t ekf_input_debug;
  log_macroarray_t log_macroarray;
} sram_log_t;

typedef enum {
  SRAM_OK = 0,
  SRAM_ERR_FULL = -1,
  SRAM_ERR_NOT_INIT = -2,
  SRAM_ERR_PARAM = -3,
} sram_result_t;

typedef struct {
  sram_record_type_t filter;
  uint32_t _pos;
  uint16_t _remaining;
} sram_iterator_t;

/* ─────────────────────────────────────────────────────────────────────────
 * API de bajo nivel (acceso directo a la SRAM)
 * ───────────────────────────────────────────────────────────────────────── */

void sram_init(void);
void sram_format(void);

void sram_iterator_init(sram_iterator_t *iterator, sram_record_type_t type);
bool sram_iter_next(sram_iterator_t *iterator, void *buf, uint16_t buf_size, uint16_t *out_size, sram_record_type_t *out_type);

void sram_print_logs(sram_record_type_t type);

uint16_t sram_get_total_records(void);
uint16_t sram_count_records(sram_record_type_t type);
char *sram_free_bytes(void);

/**
 * @brief Encola un registro de log.
 *
 * El payload debe empezar por un `uint32_t timestamp_ms`. sram_log lo rellena
 * automáticamente con get_log_timestamp(); el valor que traiga @p data en esos
 * primeros 4 bytes se ignora.
 *
 * @return true si se ha encolado el registro.
 */
bool sram_log(sram_record_type_t type, const void *data, uint16_t size);

uint16_t sram_log_pending(void);
uint16_t sram_log_dropped(void);

/**
 * @brief Vuelca a la SRAM los registros pendientes del ring.
 * Se ejecuta desde los slots de volcado del SysTick. Escribe registros hasta
 * vaciar el ring, agotar @p budget_cycles o alcanzar SRAM_LOG_FLUSH_BATCH_MAX.
 */
void sram_store(uint32_t budget_cycles);

/**
 * @brief Vacía el ring al completo y sincroniza la cabecera de SRAM.
 *
 * Uso solo en el volcado debug (LOG_DEBUG_ENABLED=1): pausa el log (y el SPI
 * de los slots del SysTick) mientras vacía el ring y escribe la cabecera
 * cacheada, de modo que la lectura de `records`/bloques no dependa de una
 * cabecera diferida o de una transacción SPI interrumpida.
 */
void sram_flush_pending(void);

void sram_log_set_paused(bool paused);
bool sram_log_is_paused(void);

/* ─────────────────────────────────────────────────────────────────────────
 * Diagnóstico / test
 * ───────────────────────────────────────────────────────────────────────── */

/** @brief Recorre los registros validando tipos/tamaños y el header. */
bool sram_debug_validate(void);

/**
 * @brief Test de overflow: formatea, escribe @p records registros sinteticos
 * (mas que la capacidad, forzando wrap/overwrite) y valida el resultado.
 * Ejercita el camino real (SPI incluido) sin poner el robot en pista.
 */
bool sram_debug_overflow_test(uint32_t records);

#endif

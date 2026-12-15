#ifndef ROBOTRACER_MAP_H
#define ROBOTRACER_MAP_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <libopencm3/stm32/flash.h>

#include "config.h"
#include "constants.h"
#include "utils.h"

#define RT_MAP_EEPROM_SECTOR 10
#define RT_MAP_EEPROM_BASE 0x080C0000u
#define RT_MAP_EEPROM_SIZE (128u * 1024u)
#define RT_MAP_MAGIC 0x52544D50u /* "RTMP" */
#define RT_MAP_VERSION 1u
#define RT_MAP_SAMPLE_INTERVAL_MM 10u
#define RT_MAP_MAX_SAMPLES 10000u /* 100 m a 10 mm */
#define RT_MAP_MAX_SECTORS 256u
#define RT_MAP_FLAG_COMPLETE 0x0001u

#define RT_SECTOR_FLAG_TURN 0x0001u
#define RT_SECTOR_FLAG_LEFT 0x0002u
#define RT_SECTOR_FLAG_RIGHT 0x0004u
#define RT_SECTOR_FLAG_FORCED_STRAIGHT 0x0008u

typedef struct __attribute__((packed)) {
  uint32_t magic;
  uint16_t version;
  uint16_t sample_interval_mm;
  uint16_t sector_count;
  uint16_t flags;
  uint32_t sample_count;
  uint32_t total_length_mm;
  int32_t total_heading_mrad;
  int16_t wheel_scale_x100;
  int16_t wheel_separation_x100;
  uint32_t generation;
} rt_map_header_t;

typedef struct __attribute__((packed)) {
  uint32_t entry_distance_mm;
  uint16_t length_mm;
  int16_t entry_x_cm;
  int16_t entry_y_cm;
  int16_t entry_theta_ddeg;
  int16_t exit_x_cm;
  int16_t exit_y_cm;
  int16_t exit_theta_ddeg;
  int16_t heading_change_ddeg;
  uint16_t radius_mm;
  uint16_t chord_mm;
  uint16_t samples;
  uint16_t slip_count;
  uint16_t flags;
  int16_t mean_omega_crads;
} rt_sector_t;

typedef struct __attribute__((packed)) {
  int16_t dx_c001mm;    /* 0.01 mm */
  int16_t dy_c001mm;    /* 0.01 mm */
  int16_t dtheta_e4rad; /* 1e-4 rad */
  int16_t omega_crads;  /* 0.01 rad/s */
} rt_odometry_sample_t;

#define RT_MAP_BLOCK_MAX_SIZE                                           \
  (sizeof(rt_map_header_t) + RT_MAP_MAX_SECTORS * sizeof(rt_sector_t) + \
   RT_MAP_MAX_SAMPLES * sizeof(rt_odometry_sample_t) + sizeof(uint32_t))

typedef char rt_assert_sample_size[(sizeof(rt_odometry_sample_t) == 8) ? 1 : -1];
typedef char rt_assert_sector_size[(sizeof(rt_sector_t) == 32) ? 1 : -1];
typedef char rt_assert_header_size[(sizeof(rt_map_header_t) == 32) ? 1 : -1];
typedef char rt_assert_block_fits[(RT_MAP_BLOCK_MAX_SIZE <= RT_MAP_EEPROM_SIZE) ? 1 : -1];

uint32_t rt_map_crc32(const void *data, uint32_t len);
bool rt_map_eeprom_read(uint32_t offset, void *data, uint32_t len);
bool rt_map_eeprom_write(uint32_t offset, const void *data, uint32_t len);
void rt_map_eeprom_erase(void);

void rt_map_begin(void);
bool rt_map_add_sample(float x_mm, float y_mm, float theta_rad, float omega_rads);
uint32_t rt_map_get_sample_count(void);
const rt_odometry_sample_t *rt_map_get_samples(void);

void rt_map_open_sector(float x_mm, float y_mm, float theta_rad, uint32_t distance_mm, uint32_t now_ms);
bool rt_map_close_sector(float x_mm, float y_mm, float theta_rad, uint32_t distance_mm, uint32_t now_ms, bool force_straight);
uint16_t rt_map_get_sector_count(void);
const rt_sector_t *rt_map_get_sectors(void);

bool rt_map_save(void);
bool rt_map_load(void);
bool rt_map_is_valid(void);
const rt_map_header_t *rt_map_get_header(void);

void rt_map_print(void);

#endif /* ROBOTRACER_MAP_H */
#include "robotracer_map.h"

#define RT_SECTOR_CURVE_MIN_KAPPA 0.001f /* rad/mm: R <= 1000 mm */
#define RT_SECTOR_MIN_DS_MM 0.1f

static rt_odometry_sample_t rt_samples[RT_MAP_MAX_SAMPLES];
static uint32_t rt_sample_count;
static int32_t rt_last_x_c001mm;
static int32_t rt_last_y_c001mm;
static int32_t rt_last_theta_e4rad;

static rt_sector_t rt_sectors[RT_MAP_MAX_SECTORS];
static uint16_t rt_sector_count;
static struct {
  uint32_t ms;
  float x_mm;
  float y_mm;
  float theta_rad;
  uint32_t distance_mm;
  uint32_t sample_index;
} rt_sector_entry;

static rt_map_header_t rt_loaded_header;
static bool rt_map_valid;

static uint32_t rt_crc32_update(uint32_t crc, const void *data, uint32_t len) {
  const uint8_t *p = (const uint8_t *)data;
  for (uint32_t i = 0; i < len; i++) {
    crc ^= p[i];
    for (uint8_t bit = 0; bit < 8u; bit++) {
      crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
  }
  return crc;
}

uint32_t rt_map_crc32(const void *data, uint32_t len) {
  return ~rt_crc32_update(0xFFFFFFFFu, data, len);
}

bool rt_map_eeprom_read(uint32_t offset, void *data, uint32_t len) {
  if (offset > RT_MAP_EEPROM_SIZE || len > RT_MAP_EEPROM_SIZE - offset) {
    return false;
  }
  memcpy(data, (const uint8_t *)(uintptr_t)(RT_MAP_EEPROM_BASE + offset), len);
  return true;
}

bool rt_map_eeprom_write(uint32_t offset, const void *data, uint32_t len) {
  if ((offset & 3u) != 0u || (len & 3u) != 0u || offset > RT_MAP_EEPROM_SIZE ||
      len > RT_MAP_EEPROM_SIZE - offset) {
    return false;
  }
  const uint8_t *src = (const uint8_t *)data;
  flash_unlock();
  for (uint32_t i = 0; i < len; i += 4u) {
    uint32_t word;
    memcpy(&word, src + i, sizeof(word));
    flash_program_word(RT_MAP_EEPROM_BASE + offset + i, word);
  }
  flash_lock();
  return true;
}

void rt_map_eeprom_erase(void) {
  flash_unlock();
  flash_erase_sector(RT_MAP_EEPROM_SECTOR, FLASH_CR_PROGRAM_X16);
  flash_lock();
}

void rt_map_begin(void) {
  rt_sample_count = 0;
  rt_last_x_c001mm = 0;
  rt_last_y_c001mm = 0;
  rt_last_theta_e4rad = 0;
  rt_sector_count = 0;
  rt_map_valid = false;
}

uint32_t rt_map_get_sample_count(void) {
  return rt_sample_count;
}

const rt_odometry_sample_t *rt_map_get_samples(void) {
  return rt_samples;
}

bool rt_map_add_sample(float x_mm, float y_mm, float theta_rad, float omega_rads) {
  if (rt_sample_count >= RT_MAP_MAX_SAMPLES) {
    return false;
  }
  int32_t qx = (int32_t)lroundf(x_mm * 100.0f);
  int32_t qy = (int32_t)lroundf(y_mm * 100.0f);
  int32_t qth = (int32_t)lroundf(theta_rad * 10000.0f);
  int32_t dx = qx - rt_last_x_c001mm;
  int32_t dy = qy - rt_last_y_c001mm;
  int32_t dth = qth - rt_last_theta_e4rad;
  if (dx < INT16_MIN || dx > INT16_MAX || dy < INT16_MIN || dy > INT16_MAX || dth < INT16_MIN || dth > INT16_MAX) {
    return false;
  }

  rt_odometry_sample_t sample;
  sample.dx_c001mm = (int16_t)dx;
  sample.dy_c001mm = (int16_t)dy;
  sample.dtheta_e4rad = (int16_t)dth;
  sample.omega_crads = clamp_i16(lroundf(omega_rads * 100.0f));
  rt_samples[rt_sample_count++] = sample;

  rt_last_x_c001mm = qx;
  rt_last_y_c001mm = qy;
  rt_last_theta_e4rad = qth;
  return true;
}

void rt_map_open_sector(float x_mm, float y_mm, float theta_rad, uint32_t distance_mm, uint32_t now_ms) {
  rt_sector_entry.x_mm = x_mm;
  rt_sector_entry.y_mm = y_mm;
  rt_sector_entry.theta_rad = theta_rad;
  rt_sector_entry.distance_mm = distance_mm;
  rt_sector_entry.ms = now_ms;
  rt_sector_entry.sample_index = rt_sample_count;
}

bool rt_map_close_sector(float x_mm, float y_mm, float theta_rad, uint32_t distance_mm, uint32_t now_ms, bool force_straight) {
  if (rt_sector_count >= RT_MAP_MAX_SECTORS) {
    return false;
  }
  float length = (float)(int32_t)(distance_mm - rt_sector_entry.distance_mm);
  if (length < 0.0f) {
    length = 0.0f;
  }
  float chord = hypotf(x_mm - rt_sector_entry.x_mm, y_mm - rt_sector_entry.y_mm);

  uint32_t first_sample = rt_sector_entry.sample_index;
  if (first_sample > rt_sample_count) {
    first_sample = rt_sample_count;
  }
  uint32_t valid_samples = 0;
  uint32_t curve_samples = 0;
  float curve_ds_mm = 0.0f;
  float curve_abs_dtheta = 0.0f;
  float curve_dtheta = 0.0f;
  for (uint32_t i = first_sample; i < rt_sample_count; i++) {
    const rt_odometry_sample_t *s = &rt_samples[i];
    float dx = (float)s->dx_c001mm * 0.01f;
    float dy = (float)s->dy_c001mm * 0.01f;
    float ds = hypotf(dx, dy);
    float dth = (float)s->dtheta_e4rad * 0.0001f;
    if (ds < RT_SECTOR_MIN_DS_MM) {
      continue;
    }
    valid_samples++;
    if (fabsf(dth) / ds >= RT_SECTOR_CURVE_MIN_KAPPA) {
      curve_samples++;
      curve_ds_mm += ds;
      curve_abs_dtheta += fabsf(dth);
      curve_dtheta += dth;
    }
  }

  bool turn = !force_straight && valid_samples > 0u && (curve_samples * 2u > valid_samples);
  float radius = 0.0f;
  float dtheta = 0.0f;
  if (turn) {
    radius = curve_abs_dtheta > 0.0f ? curve_ds_mm / curve_abs_dtheta : 0.0f;
    dtheta = curve_dtheta;
  }

  uint32_t duration_ms = now_ms - rt_sector_entry.ms;
  float mean_omega = duration_ms > 0u ? dtheta / (duration_ms * 0.001f) : 0.0f;

  uint16_t flags = force_straight ? RT_SECTOR_FLAG_FORCED_STRAIGHT : 0u;
  if (turn) {
    flags |= RT_SECTOR_FLAG_TURN;
    flags |= dtheta > 0.0f ? RT_SECTOR_FLAG_LEFT : RT_SECTOR_FLAG_RIGHT;
  }
  rt_sector_t sector;
  memset(&sector, 0, sizeof(sector));
  sector.entry_distance_mm = rt_sector_entry.distance_mm;
  sector.length_mm = clamp_u16(length);
  sector.entry_x_cm = clamp_i16(lroundf(rt_sector_entry.x_mm * 0.1f));
  sector.entry_y_cm = clamp_i16(lroundf(rt_sector_entry.y_mm * 0.1f));
  sector.entry_theta_ddeg = clamp_i16(lroundf(rt_sector_entry.theta_rad * (1800.0f / PI)));
  sector.exit_x_cm = clamp_i16(lroundf(x_mm * 0.1f));
  sector.exit_y_cm = clamp_i16(lroundf(y_mm * 0.1f));
  sector.exit_theta_ddeg = clamp_i16(lroundf(theta_rad * (1800.0f / PI)));
  sector.heading_change_ddeg = clamp_i16(lroundf(dtheta * (1800.0f / PI)));
  sector.radius_mm = clamp_u16(radius);
  sector.chord_mm = clamp_u16(chord);
  sector.samples = clamp_u16((float)(rt_sample_count - first_sample));
  sector.flags = flags;
  sector.mean_omega_crads = clamp_i16(lroundf(mean_omega * 100.0f));
  rt_sectors[rt_sector_count++] = sector;
  return true;
}

uint16_t rt_map_get_sector_count(void) {
  return rt_sector_count;
}

const rt_sector_t *rt_map_get_sectors(void) {
  return rt_sectors;
}

bool rt_map_save(void) {
  if (rt_sample_count == 0 || rt_sector_count == 0) {
    return false;
  }

  rt_map_header_t header;
  memset(&header, 0, sizeof(header));
  int32_t total_heading_ddeg = 0;
  for (uint16_t i = 0; i < rt_sector_count; i++) {
    total_heading_ddeg += rt_sectors[i].heading_change_ddeg;
  }
  const rt_sector_t *last_sector = &rt_sectors[rt_sector_count - 1u];

  header.magic = RT_MAP_MAGIC;
  header.version = RT_MAP_VERSION;
  header.sample_interval_mm = RT_MAP_SAMPLE_INTERVAL_MM;
  header.sector_count = rt_sector_count;
  header.flags = RT_MAP_FLAG_COMPLETE;
  header.sample_count = rt_sample_count;
  header.total_length_mm = last_sector->entry_distance_mm + last_sector->length_mm;
  header.total_heading_mrad = (int32_t)lroundf((float)total_heading_ddeg * (PI / 1800.0f) * 1000.0f);
  header.wheel_scale_x100 = clamp_i16(lroundf(get_micrometers_per_tick() * 100.0f));
  header.wheel_separation_x100 = clamp_i16(lroundf(get_wheels_separation() * 100.0f));
  header.generation = 1u;
  rt_map_header_t previous;
  if (rt_map_eeprom_read(0, &previous, sizeof(previous)) && previous.magic == RT_MAP_MAGIC) {
    header.generation = previous.generation + 1u;
  }

  uint32_t sectors_len = (uint32_t)rt_sector_count * sizeof(rt_sector_t);
  uint32_t samples_len = rt_sample_count * sizeof(rt_odometry_sample_t);
  uint32_t crc_offset = sizeof(header) + sectors_len + samples_len;
  uint32_t crc = 0xFFFFFFFFu;
  crc = rt_crc32_update(crc, &header, sizeof(header));
  crc = rt_crc32_update(crc, rt_sectors, sectors_len);
  crc = rt_crc32_update(crc, rt_samples, samples_len);
  crc = ~crc;

  rt_map_eeprom_erase();
  bool ok = rt_map_eeprom_write(0, &header, sizeof(header)) &&
            rt_map_eeprom_write(sizeof(header), rt_sectors, sectors_len) &&
            rt_map_eeprom_write(sizeof(header) + sectors_len, rt_samples, samples_len) &&
            rt_map_eeprom_write(crc_offset, &crc, sizeof(crc));
  if (!ok) {
    return false;
  }

  rt_map_header_t check_header;
  uint32_t check_crc = 0;
  if (!rt_map_eeprom_read(0, &check_header, sizeof(check_header)) ||
      !rt_map_eeprom_read(crc_offset, &check_crc, sizeof(check_crc)) ||
      memcmp(&check_header, &header, sizeof(header)) != 0 || check_crc != crc) {
    return false;
  }
  if (rt_map_crc32((const void *)(uintptr_t)RT_MAP_EEPROM_BASE, crc_offset) != crc) {
    return false;
  }
  rt_loaded_header = header;
  rt_map_valid = true;
  return true;
}

bool rt_map_is_valid(void) {
  return rt_map_valid;
}

const rt_map_header_t *rt_map_get_header(void) {
  return &rt_loaded_header;
}

bool rt_map_load(void) {
  rt_map_valid = false;
  rt_map_header_t header;
  if (!rt_map_eeprom_read(0, &header, sizeof(header))) {
    return false;
  }
  if (header.magic != RT_MAP_MAGIC || header.version != RT_MAP_VERSION) {
    return false;
  }
  if ((header.flags & RT_MAP_FLAG_COMPLETE) == 0u) {
    return false;
  }
  if (header.sector_count == 0u || header.sector_count > RT_MAP_MAX_SECTORS ||
      header.sample_count == 0u || header.sample_count > RT_MAP_MAX_SAMPLES) {
    return false;
  }
  if (header.wheel_scale_x100 != clamp_i16(lroundf(get_micrometers_per_tick() * 100.0f)) ||
      header.wheel_separation_x100 != clamp_i16(lroundf(get_wheels_separation() * 100.0f))) {
    return false;
  }

  uint32_t sectors_len = (uint32_t)header.sector_count * sizeof(rt_sector_t);
  uint32_t samples_len = header.sample_count * sizeof(rt_odometry_sample_t);
  uint32_t crc_offset = sizeof(header) + sectors_len + samples_len;
  if (crc_offset > RT_MAP_EEPROM_SIZE - sizeof(uint32_t)) {
    return false;
  }
  uint32_t stored_crc = 0;
  if (!rt_map_eeprom_read(crc_offset, &stored_crc, sizeof(stored_crc))) {
    return false;
  }
  if (rt_map_crc32((const void *)(uintptr_t)RT_MAP_EEPROM_BASE, crc_offset) != stored_crc) {
    return false;
  }
  if (!rt_map_eeprom_read(sizeof(header), rt_sectors, sectors_len) ||
      !rt_map_eeprom_read(sizeof(header) + sectors_len, rt_samples, samples_len)) {
    return false;
  }

  int32_t x = 0, y = 0, theta = 0;
  for (uint32_t i = 0; i < header.sample_count; i++) {
    x += rt_samples[i].dx_c001mm;
    y += rt_samples[i].dy_c001mm;
    theta += rt_samples[i].dtheta_e4rad;
  }
  rt_last_x_c001mm = x;
  rt_last_y_c001mm = y;
  rt_last_theta_e4rad = theta;
  rt_sample_count = header.sample_count;
  rt_sector_count = header.sector_count;
  rt_loaded_header = header;
  rt_map_valid = true;
  return true;
}

void rt_map_print(void) {
  if (!rt_map_valid) {
    printf("RTMAP valid=0\n");
    return;
  }
  const rt_map_header_t *h = &rt_loaded_header;
  printf("# RTMAP valid=1 gen=%lu interval_mm=%u samples=%lu sectors=%u length_mm=%lu heading_mrad=%ld wheel_scale_x100=%d wheel_sep_x100=%d flags=0x%04X\n",
         (unsigned long)h->generation, (unsigned)h->sample_interval_mm,
         (unsigned long)h->sample_count, (unsigned)h->sector_count,
         (unsigned long)h->total_length_mm, (long)h->total_heading_mrad,
         (int)h->wheel_scale_x100, (int)h->wheel_separation_x100, (unsigned)h->flags);
  printf("# RT_SECTOR,idx,entry_mm,length_mm,entry_x_cm,entry_y_cm,entry_theta_ddeg,exit_x_cm,exit_y_cm,exit_theta_ddeg,heading_ddeg,radius_mm,chord_mm,samples,slip_count,flags,mean_omega_crads\n");
  for (uint16_t i = 0; i < rt_sector_count; i++) {
    const rt_sector_t *s = &rt_sectors[i];
    printf("RT_SECTOR,%u,%lu,%u,%d,%d,%d,%d,%d,%d,%d,%u,%u,%u,%u,0x%04X,%d\n",
           (unsigned)i, (unsigned long)s->entry_distance_mm, (unsigned)s->length_mm,
           (int)s->entry_x_cm, (int)s->entry_y_cm, (int)s->entry_theta_ddeg,
           (int)s->exit_x_cm, (int)s->exit_y_cm, (int)s->exit_theta_ddeg,
           (int)s->heading_change_ddeg, (unsigned)s->radius_mm, (unsigned)s->chord_mm,
           (unsigned)s->samples, (unsigned)s->slip_count, (unsigned)s->flags,
           (int)s->mean_omega_crads);
  }
  printf("# RT_POINT,idx,x_mm,y_mm,theta_deg,omega_rads\n");
  float x = 0.0f, y = 0.0f, theta = 0.0f;
  for (uint32_t i = 0; i < rt_sample_count; i++) {
    const rt_odometry_sample_t *s = &rt_samples[i];
    x += (float)s->dx_c001mm * 0.01f;
    y += (float)s->dy_c001mm * 0.01f;
    theta += (float)s->dtheta_e4rad * 0.0001f;
    printf("RT_POINT,%lu,%.2f,%.2f,%.3f,%.2f\n", (unsigned long)i,
           (double)x, (double)y, (double)(theta * 180.0f / PI),
           (double)s->omega_crads * 0.01f);
  }
}

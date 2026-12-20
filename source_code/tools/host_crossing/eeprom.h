#ifndef HOST_CROSSING_EEPROM_H
#define HOST_CROSSING_EEPROM_H

#include <stdint.h>

#define DATA_INDEX_GYRO_Z 0
#define DATA_INDEX_WHEEL_SEPARATION 0
#define DATA_INDEX_WHEEL_SCALE 1
#define DATA_INDEX_RC5 2
#define DATA_INDEX_MENU 3
#define DATA_INDEX_LINE_SENSORS_MAX 9
#define DATA_INDEX_LINE_SENSORS_MIM 33
#define DATA_INDEX_LINE_SENSORS_THR 57
#define DATA_INDEX_MARK_SENSORS_MAX 81
#define DATA_INDEX_MARK_SENSORS_MIM 85
#define DATA_INDEX_MARK_SENSORS_THR 89

int16_t *eeprom_get_data(void);
void eeprom_set_data(uint16_t index, int16_t *data, uint16_t length);

#endif

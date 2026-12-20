#ifndef HOST_POSE_FLASH_H
#define HOST_POSE_FLASH_H

#include <stdint.h>

#define FLASH_CR_PROGRAM_X16 0u

void flash_unlock(void);
void flash_lock(void);
void flash_program_word(uint32_t address, uint32_t data);
void flash_erase_sector(uint8_t sector, uint8_t program_size);

#endif /* HOST_POSE_FLASH_H */

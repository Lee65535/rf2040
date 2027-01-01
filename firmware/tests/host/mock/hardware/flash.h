/* SPDX-License-Identifier: MIT
 * Host mock of "hardware/flash.h" (docs/m3-design.md §12.2; M3-S2): the two SDK RAM functions the flash-op
 * callback may call (src/store/rf_flash.c rf_flash_op_cb, §4.1 rule 1). The fwtest defines them over its
 * flash model (fwtest_store: a 2 MB NOR model with power cuts; fwtest_flash_park: a slow op that waits
 * for the I2C traffic served by the park loop). */
#pragma once
#include <stddef.h>
#include <stdint.h>

#define FLASH_PAGE_SIZE   (1u << 8)
#define FLASH_SECTOR_SIZE (1u << 12)

void flash_range_erase(uint32_t flash_offs, size_t count);
void flash_range_program(uint32_t flash_offs, const uint8_t *data, size_t count);

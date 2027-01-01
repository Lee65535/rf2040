// SPDX-License-Identifier: MIT
/* Tag slots (docs/m3-design.md §4.3; M3-S2). See rf_tagstore.h. core0, flash. */
#include "rf_tagstore.h"

#include "rf_flash.h"

static bool slot_of(uint16_t tag_addr, uint16_t *slot)
{
    if (!rf_slot_addr_ok(tag_addr)) return false;
    *slot = (uint16_t)(tag_addr >> 12);
    return *slot < RF_FLASH_SLOT_COUNT;   /* always: a 16-bit TagAddr >> 12 is <= 15 */
}

rf_fl_err_t rf_slot_load(uint16_t tag_addr, uint8_t dst[RF_FLASH_SLOT_SIZE], rf_slot_state_t *st)
{
    uint16_t slot;
    if (dst == (uint8_t *)0 || !slot_of(tag_addr, &slot)) return RF_FL_RANGE;
    return rf_fl_slot_load(&rf_flash_dev, slot, dst, st);
}

rf_fl_err_t rf_slot_program(uint16_t tag_addr, const uint8_t src[RF_FLASH_SLOT_SIZE])
{
    uint16_t slot;
    if (src == (const uint8_t *)0 || !slot_of(tag_addr, &slot)) return RF_FL_RANGE;
    return rf_fl_slot_program(&rf_flash_dev, slot, src);
}

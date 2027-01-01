// SPDX-License-Identifier: MIT
/* Tag slots (docs/m3-design.md §4.3, flash map §1.6, §5.8; M3-S2): 16 headerless raw 4 KB images at
 * RF_FLASH_SLOTS_OFF + TagAddr (TagAddr = n * 0x1000, X_I2C.h:29), integrity from the slot commit log
 * at RF_FLASH_SLOTLOG_OFF (an intent record written BEFORE each slot program: M3-S2 review fix, §4.3
 * said after, which left a never-committed slot unprotected; rf_flash_log.h). core0 (dispatcher flash lane for
 * the program; reads anywhere on core0 outside timed regions). rf_slot_addr_ok, rf_slot_state_t and the
 * pure log logic live in rf_flash_log.h (§15.2); these are the §4.3 signatures over rf_flash_dev.
 *
 *   RF_SLOT_OK      the last commit record's CRC matches the slot (written by rf2040, complete);
 *   RF_SLOT_UNKNOWN no record (never written by rf2040, e.g. a raw image): accepted;
 *   RF_SLOT_TORN    record CRC mismatch (a cut after the intent record, before or inside the slot
 *                   erase / program; or damage after a commit): TAG_START and EpWrite 2 answer NFCStatus
 *                   0x0040 (§4.3, §5.8). */
#ifndef RF_TAGSTORE_H
#define RF_TAGSTORE_H

#include <stdbool.h>
#include <stdint.h>

#include "rf_flash_log.h"

/* XIP no-alloc copy of the slot at TagAddr into dst (4 KB) + its state. RF_FL_RANGE for a TagAddr that
 * is not n * 0x1000 with n < 16. */
rf_fl_err_t rf_slot_load(uint16_t tag_addr, uint8_t dst[RF_FLASH_SLOT_SIZE], rf_slot_state_t *st);
/* rf_flash_log_append(RF_FLASH_SLOTLOG_OFF, {slot, crc32(src)}) first (skipped when the last record already
 * names src), then rf_flash_write_sector(slot) (skipped when the slot already holds src). src in SRAM.
 * The store backend (rf_store.c) runs the same pure call over its beating device. */
rf_fl_err_t rf_slot_program(uint16_t tag_addr, const uint8_t src[RF_FLASH_SLOT_SIZE]);

#endif /* RF_TAGSTORE_H */

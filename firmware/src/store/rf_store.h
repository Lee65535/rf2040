// SPDX-License-Identifier: MIT
/* Storage ops of the dispatcher's flash lane (docs/m3-design.md §3.3, §4.1 rules 4/7/8, §4.2, §4.3,
 * §5.8, §7.1; M3-S2). core0, flash, dispatcher only. Implements the S1 hooks rf_hook_flash_op and
 * rf_hook_slot_read (rf_app_hooks.h) over rf_flash / rf_tagstore / rf_settings and the pure journal.
 *
 * Ops (rf_hook_flash_op; rc = rf_fl_err_t, *nfc_status for an I2C request):
 *   RF_OP_SLOT_PROGRAM   a[0] TagAddr, p = staging (4 KB): rf_slot_program (slot, then its commit
 *                        record). NFCStatus unchanged on success (S11 sets none), 0x0040 on an error.
 *   RF_OP_SETTINGS_SAVE  p = the 32 B settings shadow (rf_settings_t layout, host-edited: magic / seq /
 *                        CRC are ignored): rf_settings_save; on success the sealed record as written
 *                        (seq, CRC) is copied back into the lent shadow, so the host reads what flash
 *                        holds. NFCStatus 0x0001 (DONE, as SettingsCtl 2 / 3) or 0x0040.
 *                        a[0] 1 / 2 (console /msc, p = NULL): read the active record from flash, set
 *                        the USB MSC flag (on / off) and save it, keeping every other field.
 *                        a[0] 3 (rgb save): merge only LED mode, colour, speed and level from
 *                        the lent snapshot into the latest active record.
 *   RF_OP_FAT_FLUSH      a[0] = 4 KB sector index 0..31 of the volume, p = one MSC cache buffer:
 *                        rf_vol_flush_sector (metadata blocks journalled, rule 7 + review fix).
 *                        0x0040 on an error.
 *   RF_OP_FAT_FORMAT     rf_vol_format (journalled Lite-S directory, then block 0).
 *   RF_OP_STORE_BOOT     rf_store_boot: stale-record rule on both logs (§1.6), journal replay (rule 7),
 *                        FAT check and, only when the boot sector is invalid, format (rule 8).
 *   RF_OP_FILE_PROGRAM   M3-S5 (§7.3): a[0] Mode 0x04tt, a[1] record index, p = staging: the record's
 *                        bytes written back into its file (rf_filerec_plan; each touched erase block read
 *                        into the arena, patched, rf_vol_flush_sector). RF_FL_RANGE (0x0040) when the file
 *                        or the record is missing / the record is not inside the file; RF_FL_NOT_READY
 *                        while core1's MSC cache is dirty (msc_dirty) or the arena is the sniffer's.
 * M3-S5 also implements rf_hook_file_read here (FILE-mode TAG_START / SLOT_LOAD, rf_filerec_read through
 * the no-alloc alias; refused while msc_dirty; the rest of the 4 KB image is 0xFF).
 * Multi-step ops beat (rf_status_beat) between their flash ops (§3.3): the store hands the pure layer a
 * device that beats before every erase / program (review fix), so the longest beat gap is ONE flash op
 * (~0.45 s max). Each op runs its steps back to back inside the one dispatcher op [as built, §15.9: no
 * flash continuation] and the request lane waits for the whole op (journalled flush <= 3 ops + a pending
 * replay; EpWrite <= 2 ops, 5 with a commit-log rollover through the spare; STORE_BOOT at boot only).
 * Every write runs inside rf_flash_lane(true) .. (false) (rf_flash.h rule 4).
 *
 * Scratch: the 4 KB journal-replay copy and the format image use the reader arena (rf_arena, owner
 * RF_ARENA_FLASH, §3.5); refused with RF_FL_NOT_READY while a sniff session owns it. */
#ifndef RF_STORE_H
#define RF_STORE_H

#include <stdbool.h>
#include <stdint.h>

#include "rf_flash_log.h"
#include "fat12.h"

#define RF_VOL_SECTORS (RF_FLASH_FAT_SIZE / RF_FLASH_SECTOR)   /* 32 erase sectors */

/* Volume erase sector idx (0..31) <- buf (4 KB, SRAM). Journalled (rf_fl_jflush_*) when idx is 0, 31 or
 * holds any sector below the data area of the geometry on flash (reserved sectors, every FAT copy, the
 * root directory; every block while the volume on flash is not valid): review fix, §4.1 rule 7 named
 * block 0 only, which a host format with 2 FATs / 512 root entries outgrows. Data blocks are written
 * directly: a cut inside one damages the 8 clusters of that erase block (possibly of several files, or a
 * subdirectory's cluster), never the boot sector, FAT or root directory. A sector that already holds buf
 * is not written. A replay armed for another block is applied first (it would be lost otherwise). */
rf_fl_err_t rf_vol_flush_sector(uint32_t idx, const uint8_t *buf);
/* Journal the extra directory sector in block 31 before fat12_format()'s block 0. */
rf_fl_err_t rf_vol_format(void);
/* fat12_check over the volume through the no-alloc alias (rule 8: the format decision). */
bool        rf_vol_valid(fat12_bpb_t *b);

typedef struct {
    rf_fl_boot_report_t log;   /* stale rewrites, journal decision (replayed when RF_JR_REPLAY), each
                                  step's result (the steps run independently; review fix) */
    bool formatted;            /* the volume was formatted (boot sector invalid) */
    bool vol_ok;               /* fat12_check passes at the end */
} rf_store_boot_report_t;
rf_fl_err_t rf_store_boot(rf_store_boot_report_t *rep);

typedef struct {
    uint32_t ops, errors;
    uint32_t slot_programs, settings_saves, flushes, flushes_jrnl, formats, boots;
    uint32_t torn_reads;
    uint32_t replays;          /* a replay armed for another block applied before a journalled flush */
    uint32_t file_reads, file_programs;   /* M3-S5 FILE_TAG records (§7.3) */
    uint32_t file_dirty;       /* FILE read / FILE_PROGRAM refused: msc_dirty set (§7.1 defence in depth) */
} rf_store_stats_t;
const rf_store_stats_t *rf_store_stats(void);
/* final-review finding 6 (§15.20): flash ops that waited for a core1 watchdog feed first (diagnostics) */
uint32_t rf_store_wd_paces(void);
const rf_store_boot_report_t *rf_store_last_boot(void);

#endif /* RF_STORE_H */

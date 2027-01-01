// SPDX-License-Identifier: MIT
/* S1 defaults of the slice hooks (rf_app_hooks.h; docs/m3-design.md §11; M3-S1b). Firmware only (the
 * app image). Each default that a later slice replaces is marked "TODO M3-Sx": that slice deletes the
 * default here and defines the hook in its own file (one definition per hook: a leftover default is a
 * duplicate-symbol link error). The S1 functions that are real (settings read) are marked "S1"; M3-S2
 * moved the store hooks out (rf_store.c, rf_flash_park.c, rf_settings_flash.c) and added the start-gate
 * default rf_hook_flash_allowed; M3-S4 moved the host hooks and the log sink to src/host/host_link.c and
 * the PN532 backend to src/app/rf_pn532_be.c, and added the rf_hook_i2c_disable default, which the S3 + S4
 * merge (§15.12) moved to src/host/i2c_slave.c (rf_i2c_slave_disable). M3-S5 moved rf_hook_file_read to
 * src/store/rf_store.c and the USB hooks (usb_init / usb_task / flash_allowed / cdc_rsp) to
 * src/host/usb_app.c; M3-S6 moved the sniffer hooks to src/sniff/sniff14a.c (no default remains). */
#include <string.h>

#include "pico/stdlib.h"
#include "hardware/regs/addressmap.h"

#include "rf_app_hooks.h"
#include "rf_settings.h"
#include "rf_flash_log.h"   /* RF_FLASH_SLOTS_OFF, rf_fl_dev_t */

/* ---------------------------------------------------------------- read-only flash (S1) */
/* core1's settings reload (SettingsCtl 2) reads flash through the XIP no-cache no-alloc alias (§1.2: no
 * lockout needed for reads; core1 is parked while core0 writes). A read-only device of its own: core1
 * never reaches rf_flash_dev's write functions (check_core1_calls forbids core1 flash writes). */
static const uint8_t *ro_ptr(void *ctx, uint32_t off)
{
    (void)ctx;
    return (const uint8_t *)(XIP_NOCACHE_NOALLOC_BASE + off);
}
static const rf_fl_dev_t s_ro_dev = { .ptr = ro_ptr, .write_sector = 0, .program = 0, .ctx = 0 };

bool rf_hook_settings_read(void *out_settings)
{
    return rf_settings_load_dev(&s_ro_dev, (rf_settings_t *)out_settings) != RF_SET_COPY_NONE;
}

/* ---------------------------------------------------------------- core0 */
/* M3-S2: rf_settings_load (src/store/rf_settings_flash.c), rf_hook_flash_op / rf_hook_slot_read
 * (src/store/rf_store.c), rf_hook_core1_park_init (src/store/rf_flash_park.c). M3-S5: rf_hook_file_read
 * (src/store/rf_store.c, FILE_TAG records §7.3). */

/* M3-S3: rf_hook_mf1_exec (src/app/rf_mf1_exec.c). M3-S4: rf_hook_pn532_be (src/app/rf_pn532_be.c). */

/* M3-S6: rf_hook_sniff_start / _stop / _active / _step (src/sniff/sniff14a.c). */

/* ---------------------------------------------------------------- core1 */
/* M3-S3: rf_hook_i2c_init / _poll / _disable (src/host/i2c_slave.c; _disable joined at the S3 + S4
 * merge, §15.12). M3-S4: rf_hook_host_init / _poll / _rsp, rf_hook_log_sink / _on (src/host/host_link.c). */
/* M3-S5: rf_hook_usb_init / _task, rf_hook_flash_allowed (usb_msc_flash_allowed) and rf_hook_cdc_rsp
 * (src/host/usb_app.c). */

/* M3-S7c /stats: further groups (rf_app_hooks.h). S7 integration (D-S7.1): the default is gone;
 * rf_hook_stats_more is defined beside S7b's stack measurement in src/app/rf_stats_stack.c ("/stats stack"). */

// SPDX-License-Identifier: MIT
/* Settings flash backend (docs/m3-design.md §4.2; M3-S2): the §4.2 rf_settings_load / rf_settings_save
 * over rf_flash_dev (rf_flash.h); the codec, pick and save target are the pure rf_settings.c.
 *
 * rf_settings_load: core0 boot, BEFORE core1 launch (§2.5): a pure XIP read of both copies (no lockout
 * needed), the winner or the defaults, kept as the const snapshot handed to core1
 * (rf_core1_boot_args.settings). It never writes flash.
 * rf_settings_save: core0, dispatcher flash lane (RF_OP_SETTINGS_SAVE): seq = winner + 1, written to
 * the copy that is NOT the current winner (power-fail safe: a cut leaves that copy torn, its CRC fails,
 * the previous winner still wins). The boot snapshot is not changed (core1 got its copy at launch;
 * later changes reach the host through the SETTINGS_SAVE response, §4.2). */
#include "rf_settings.h"
#include "rf_flash.h"

static rf_settings_t s_boot;

const rf_settings_t *rf_settings_load(void)
{
    (void)rf_settings_load_dev(&rf_flash_dev, &s_boot);
    return &s_boot;
}

rf_fl_err_t rf_settings_save(const rf_settings_t *s)
{
    if (s == (const rf_settings_t *)0) return RF_FL_RANGE;
    return rf_settings_save_dev(&rf_flash_dev, s, (rf_settings_t *)0);
}

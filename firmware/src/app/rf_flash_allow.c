// SPDX-License-Identifier: MIT
/* Flash-lane start gate predicate (docs/m3-design.md §4.1 rule 6, §7.1). See rf_flash_allow.h. Pure. */
#include "rf_flash_allow.h"

void rf_fa_init(rf_fa_t *f, uint32_t now_ms)
{
    f->t_init = now_ms;
    f->t_mount = f->t_umount = now_ms;
    f->inited = true;
    f->mounted = f->ever_mounted = f->umounted = f->suspended = f->vbus_low = false;
}

void rf_fa_mount(rf_fa_t *f, uint32_t now_ms)
{
    f->mounted = true;
    f->ever_mounted = true;
    f->umounted = false;
    f->suspended = false;     /* M3-S5 review fix: a configuration is never suspended (a bus reset after a
                               * suspend reaches no tud_resume_cb in TinyUSB 0.18) */
    f->t_mount = now_ms;
}

void rf_fa_umount(rf_fa_t *f, uint32_t now_ms)
{
    f->mounted = false;
    f->umounted = true;
    f->t_umount = now_ms;
}

void rf_fa_suspend(rf_fa_t *f, bool suspended)
{
    f->suspended = suspended;
}

void rf_fa_vbus(rf_fa_t *f, bool low)
{
    f->vbus_low = low;
}

bool rf_fa_allowed(const rf_fa_t *f, uint32_t now_ms)
{
    if (!f->inited) return false;                    /* no USB stack yet: the caller inits at core1 start */
    if (f->vbus_low || f->suspended) return true;
    if (f->mounted) return (uint32_t)(now_ms - f->t_mount) >= RF_FA_MOUNTED_MS;
    if (f->umounted) return (uint32_t)(now_ms - f->t_umount) >= RF_FA_NOHOST_MS;
    return !f->ever_mounted && (uint32_t)(now_ms - f->t_init) >= RF_FA_NOHOST_MS;
}

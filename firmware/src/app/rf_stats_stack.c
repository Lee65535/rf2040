// SPDX-License-Identifier: MIT
/* /stats "stack" group: M3-S7b's painted-stack high-water marks (rf_stack.h, §15.16 D-S7b.3) on M3-S7c's
 * console readout (rf_stats.h, §15.17 D-S7c.5). S7 integration (docs/m3-design.md §15.18, D-S7.1): this
 * file is the definition of rf_hook_stats_more (rf_app_hooks.h); the S1-style default in rf_app_hooks.c is
 * gone.
 *
 * One group, read at print time on the core1 thread (rf_stack_stats: a scan of both painted regions, no
 * lock, no wait; never inside a timed region, since it runs on core1):
 *   /stats stack c0_used=.. c0_size=.. c0_painted=.. c1_used=.. c1_size=.. c1_painted=..
 * in bytes, per rf_stack_core_t: size = usable bytes above the 32 B MPU guard (core0 SCRATCH_Y 4064, core1
 * 8160 in the app), used = high-water (top minus the lowest word that lost the paint; used == size: the
 * guard was reached; 0: never painted), painted = bytes painted at boot (core0 stops 128 B below main()'s
 * SP, so core0's used includes those unpainted bytes; c0_size - c0_painted shows how many).
 * The scan of core0's SCRATCH_Y from core1 reads core0's live stack bank: plain loads, BUSCTRL gives core0
 * priority (§1.2, §2.4 SRAM), and it happens once per /stats request. */
#include <stdbool.h>
#include <stdint.h>

#include "rf_stats.h"
#include "rf_stack.h"
#include "rf_app_hooks.h"

static const char *const s_stack_keys[] = { "c0_used", "c0_size", "c0_painted", "c1_used", "c1_size", "c1_painted" };
static const rf_stats_grp_t s_stack_g = { "stack", s_stack_keys, (uint32_t)(sizeof s_stack_keys / sizeof s_stack_keys[0]) };
_Static_assert(sizeof s_stack_keys / sizeof s_stack_keys[0] <= RF_STATS_N_MAX, "stack group: too many keys");
_Static_assert(RF_STACK_CORES == 2u, "stack group: keys for two cores");

bool rf_hook_stats_more(uint32_t i, struct rf_stats_vals *out)
{
    if (i != 0u || out == (struct rf_stats_vals *)0) {
        return false;
    }
    rf_stack_stats_t st;
    rf_stack_stats(&st);
    out->g = &s_stack_g;
    for (uint32_t c = 0; c < RF_STACK_CORES; c++) {
        out->v[3u * c + 0u] = st.core[c].used;
        out->v[3u * c + 1u] = st.core[c].size;
        out->v[3u * c + 2u] = st.core[c].painted;
    }
    return true;
}

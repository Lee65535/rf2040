// SPDX-License-Identifier: MIT
/* /stats core0 side (rf_stats.h; docs/m3-design.md §15.17, M3-S7c): rf_hook_stats_c0, run by the dispatcher
 * for RF_OP_STATS (rf_dispatch.c). core0, flash, outside every timed region (a dispatcher step). Copies
 * core0's own counters into the buffer core1 lent; core1 formats them (rf_stats_c0_group). */
#include <string.h>

#include "rf_stats.h"
#include "rf_app_hooks.h"

uint32_t rf_hook_stats_c0(void *dst, uint32_t max)
{
    if (dst == (void *)0 || max < sizeof(rf_stats_c0_t)) return 0u;
    rf_stats_c0_t *s = (rf_stats_c0_t *)dst;
    memcpy(&s->disp, rf_dispatch_stats(), sizeof s->disp);
    memcpy(&s->flash, rf_flash_stats(), sizeof s->flash);
    memcpy(&s->store, rf_store_stats(), sizeof s->store);
    memcpy(&s->sniff, rf_sniff_stats(), sizeof s->sniff);
    memcpy(&s->sdec, rf_sniff_dec_stats(), sizeof s->sdec);
    rf_reader_diag_get(&s->reader);
    rf_pers_diag_get(&s->tag);
    s->tag_stats = *rf_dispatch_tag_stats();
    s->magic = RF_STATS_C0_MAGIC;
    return (uint32_t)sizeof(rf_stats_c0_t);
}

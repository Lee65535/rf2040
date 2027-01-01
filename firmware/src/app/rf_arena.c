// SPDX-License-Identifier: MIT
/* Reader buffer arena (docs/m3-design.md §3.5); contract in rf_arena.h. Pure C, core0 only. */
#include "rf_arena.h"

rf_arena_t rf_arena __attribute__((aligned(16384), section(".bss.rf_arena")));

static rf_arena_owner_t s_owner;
static uint32_t s_conflicts;

static int is_reader(rf_arena_owner_t w)
{
    return w == RF_ARENA_A14 || w == RF_ARENA_FEL || w == RF_ARENA_B14 || w == RF_ARENA_V15;
}

bool rf_arena_claim(rf_arena_owner_t who)
{
    if (is_reader(who) && (s_owner == RF_ARENA_SNIFF || s_owner == RF_ARENA_FLASH)) {
        s_conflicts++;
#if defined(RF_ARENA_TRAP) && RF_ARENA_TRAP
        __builtin_trap();
#endif
        return false;
    }
    s_owner = who;
    return true;
}

void rf_arena_release(rf_arena_owner_t who)
{
    if (s_owner == who) {
        s_owner = RF_ARENA_FREE;
    }
}

rf_arena_owner_t rf_arena_owner(void)
{
    return s_owner;
}

uint32_t rf_arena_conflicts(void)
{
    return s_conflicts;
}

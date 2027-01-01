// SPDX-License-Identifier: MIT
#pragma once
#include <assert.h>
#include <stdint.h>

enum { clk_sys };
static inline uint32_t clock_get_hz(unsigned clock)
{
    assert(clock == clk_sys);
    return 13560000u * RF_SYS_PER_FC;
}

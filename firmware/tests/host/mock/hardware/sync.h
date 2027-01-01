/* SPDX-License-Identifier: MIT
 * Host mock of "hardware/sync.h": IRQ masking is modelled as a nesting
 * depth so a test can check that time-critical code runs masked and that
 * every save is matched by a restore. The test defines both variables. */
#pragma once
#include <stdint.h>

extern int g_irq_depth;   /* > 0: IRQs masked */
extern int g_irq_errors;  /* restore_interrupts() with a state that does not match */

static inline uint32_t save_and_disable_interrupts(void)
{
    uint32_t s = (uint32_t)(g_irq_depth > 0);
    g_irq_depth++;
    return s;
}

static inline void restore_interrupts(uint32_t s)
{
    g_irq_depth--;
    if ((g_irq_depth > 0) != (s != 0))
        g_irq_errors++;
}

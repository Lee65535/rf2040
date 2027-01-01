// SPDX-License-Identifier: MIT
/* Stack painting with a high-water readout (docs/m3-design.md §12.3 "Stacks", O-10; M3-S7b). Contract in
 * rf_stack.h. Flash code, app only, never in a timed region. */
#include "rf_stack.h"

static rf_stack_core_t s_core[RF_STACK_CORES];

uint32_t rf_stack_used_bytes(uintptr_t lo, uintptr_t top)
{
    for (uintptr_t p = lo; p + 4u <= top; p += 4u) {
        if (*(const volatile uint32_t *)p != RF_STACK_PAINT_WORD) {
            return (uint32_t)(top - p);
        }
    }
    return 0u;
}

uint32_t rf_stack_paint_core(unsigned core, uintptr_t bottom, uintptr_t top, uintptr_t limit)
{
    if (core >= RF_STACK_CORES) {
        return 0u;
    }
    uintptr_t lo = ((bottom + (RF_STACK_GUARD_BYTES - 1u)) & ~(uintptr_t)(RF_STACK_GUARD_BYTES - 1u)) +
                   RF_STACK_GUARD_BYTES;
    top &= ~(uintptr_t)3u;
    if (lo >= top) {
        return 0u;
    }
    uintptr_t end = limit & ~(uintptr_t)3u;
    if (end > top) {
        end = top;
    }
    uint32_t n = 0u;
    for (uintptr_t p = lo; p < end; p += 4u) {
        *(volatile uint32_t *)p = RF_STACK_PAINT_WORD;
        n += 4u;
    }
    s_core[core].lo = lo;
    s_core[core].top = top;
    s_core[core].size = (uint32_t)(top - lo);
    s_core[core].painted = n;
    s_core[core].used = 0u;
    return n;
}

void rf_stack_stats(rf_stack_stats_t *out)
{
    for (unsigned c = 0; c < RF_STACK_CORES; c++) {
        rf_stack_core_t r = s_core[c];
        if (r.size != 0u) {
            r.used = rf_stack_used_bytes(r.lo, r.top);
        }
        out->core[c] = r;
    }
}

#if defined(RF_FIRMWARE) && RF_FIRMWARE
extern uint32_t __StackBottom[], __StackTop[];   /* SDK section_end.incl: core0's stack in SCRATCH_Y */

void rf_stack_paint_core0(void)
{
    uintptr_t sp;
    __asm volatile ("mov %0, sp" : "=r"(sp));
    /* rf_stack_paint_core's own frame lies below this sp: stop RF_STACK_PAINT_MARGIN short of it (those
     * bytes read as used: the readout is high by at most the margin) */
    (void)rf_stack_paint_core(0u, (uintptr_t)__StackBottom, (uintptr_t)__StackTop, sp - RF_STACK_PAINT_MARGIN);
}

void rf_stack_paint_core1(uint32_t *stack, size_t bytes)
{
    uintptr_t top = (uintptr_t)stack + bytes;
    (void)rf_stack_paint_core(1u, (uintptr_t)stack, top, top);
}
#endif

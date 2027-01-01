// SPDX-License-Identifier: MIT
/* Stack painting with a high-water readout (docs/m3-design.md §1.5 "Stacks", §12.3 "Stacks", O-10; M3-S7b,
 * §15.16 D-S7b.3). App builds only; nothing here runs inside a timed region.
 *
 * Regions (bytes; both ratios):
 *   core0  SCRATCH_Y, __StackBottom .. __StackTop (PICO_STACK_SIZE 0x1000 = 4096)
 *   core1  main.c's s_core1_stack[RF_APP_CORE1_STACK_BYTES / 4] (8192, 32-aligned, multicore_launch_core1_with_stack)
 * Both cores run with PICO_USE_STACK_GUARDS=1: the SDK's MPU guard is the 32-byte block at the bottom of each
 * stack, rounded UP to 32 (runtime_init_per_core_install_stack_guard). The guard has no access rights on
 * its own core, so a read of it from that core faults: painting and scanning start ABOVE it
 * (lo = align32(bottom) + 32), on both cores, so either core may run the readout.
 *
 * Paint: every word of [lo, min(top, limit)) is set to RF_STACK_PAINT_WORD (volatile stores: no memset
 * idiom, and the pattern is not a repeated byte). `limit` is the painter's stack pointer for its own stack
 * (core0 paints its stack at the top of main(), RF_STACK_PAINT_MARGIN below its live SP, since the painting
 * function's own frame lies below that SP; words between `limit` and `top` stay unpainted and count as used,
 * which they are or may be), or `top` for a stack nobody runs on yet (core0 paints
 * core1's stack before multicore_launch_core1_with_stack).
 * Readout: the high-water mark is top minus the address of the LOWEST word of [lo, top) that no longer holds
 * the pattern (a scan up from lo; a used word that happens to hold the pattern can only make the readout
 * lower by the words up to the next changed one, the usual painting caveat). used == size means the paint
 * at lo is gone: the stack reached its guard (the MPU then faults on the next push below it).
 *
 * Pure: no SDK header; the firmware wrappers (RF_FIRMWARE) only add the SP read and the linker symbols, and
 * tests/host/fwtest_stack.c drives rf_stack_paint_core() / rf_stack_stats() on host arrays. */
#ifndef RF_STACK_H
#define RF_STACK_H

#include <stddef.h>
#include <stdint.h>

#define RF_STACK_PAINT_WORD   0x57AC4B1Du   /* not a repeated byte, odd (not an aligned pointer) */
#define RF_STACK_GUARD_BYTES  32u           /* the SDK MPU guard (Armv6-M MPU sub-region) */
#define RF_STACK_CORES        2u
#define RF_STACK_PAINT_MARGIN 128u          /* core0: unpainted bytes below the caller's SP (the painter's frame) */

typedef struct {
    uint32_t size;      /* bytes from lo (above the guard) to top: what the core can use */
    uint32_t used;      /* high-water: bytes from the lowest non-paint word to top (0 = never painted) */
    uint32_t painted;   /* bytes painted at boot */
    uintptr_t lo, top;  /* addresses (lo = align32(bottom) + RF_STACK_GUARD_BYTES); uintptr_t for host tests */
} rf_stack_core_t;

typedef struct { rf_stack_core_t core[RF_STACK_CORES]; } rf_stack_stats_t;

/* Records core `core`'s region [align32(bottom) + 32, top) and paints [lo, min(top, limit)) (limit
 * rounded down to a word). Returns the bytes painted (0 if the region is empty or core >= 2: then nothing
 * is recorded). Call once per core, before the readout. */
uint32_t rf_stack_paint_core(unsigned core, uintptr_t bottom, uintptr_t top, uintptr_t limit);

/* High-water readout of both cores (any core, any time after painting; a few microseconds per KB). A core
 * whose region was never recorded reads as all zero. */
void rf_stack_stats(rf_stack_stats_t *out);

/* The scan itself: bytes from the lowest word of [lo, top) that differs from RF_STACK_PAINT_WORD to top;
 * 0 if every word still holds the pattern. */
uint32_t rf_stack_used_bytes(uintptr_t lo, uintptr_t top);

#if defined(RF_FIRMWARE) && RF_FIRMWARE
/* core0, first statement of the app's main(): SCRATCH_Y (__StackBottom .. __StackTop) below the caller's
 * live frame. */
void rf_stack_paint_core0(void);
/* core0, before multicore_launch_core1_with_stack(stack, bytes): the whole of core1's stack above its
 * guard (the launch then writes its three trampoline words at the top). */
void rf_stack_paint_core1(uint32_t *stack, size_t bytes);
#endif

#endif /* RF_STACK_H */

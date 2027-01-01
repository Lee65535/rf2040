// SPDX-License-Identifier: MIT
/* FR-CLK-1..4 / BEH-CLK-1..5: exact clk_sys = RF_SYS_PER_FC x 13.56 MHz
 * (339 MHz at ratio 25, 135.6 MHz at ratio 10; docs/clk-ratio-design.md)
 * or fatal — never degrade. */
#ifndef RF_CLOCK_H
#define RF_CLOCK_H

#include <stdbool.h>
#include <stdint.h>

#include "rf_ratio.h"

/* clk_sys target in kHz = 13.56 MHz x RF_SYS_PER_FC (behaviors.md units
 * table). Overridable for fault injection (T1.3) only: a value other than
 * RF_SYSCLK_KHZ_NOMINAL never comes up — rf_clock_init() refuses it (if the
 * PLL cannot make it, through the SDK failure path, as before). */
#ifndef RF_SYSCLK_KHZ
#define RF_SYSCLK_KHZ RF_SYSCLK_KHZ_NOMINAL
#endif

/* "13.56 MHz x <N>" for diagnostics (no hand-written MHz figure). */
#define RF_CLOCK_STR_(x) #x
#define RF_CLOCK_STR(x)  RF_CLOCK_STR_(x)
#define RF_SYSCLK_DESC   "13.56 MHz x " RF_CLOCK_STR(RF_SYS_PER_FC)

/* BEH-MET-1 self-check: 10000 ticks of 32/fc, tolerance +-3 us. */
#define RF_MET_CHECK_NFC       32u
#define RF_MET_CHECK_TICKS     10000u
#define RF_MET_CHECK_TOL_US    3u
/* Expected duration from the metronome's clk_sys cycles (TOP + 1 =
 * RF_SYS_PER_FC * 32 per tick: 800 at ratio 25, 320 at ratio 10) converted
 * at the NOMINAL clk_sys (RF_SYSCLK_KHZ_NOMINAL, compile time, rounded) —
 * not at the runtime-reported clock, so a clk_sys that is not exactly
 * 13.56 MHz x RF_SYS_PER_FC fails the check (the timer is clk_ref/XOSC
 * based, independent of clk_sys). Both ratios: 23598.8 -> 23599 us (T1.7). */
#define RF_MET_CHECK_CYC       ((uint64_t)RF_MET_CHECK_TICKS * RF_SYS_PER_FC * RF_MET_CHECK_NFC)
#define RF_MET_CHECK_US \
    ((uint32_t)((RF_MET_CHECK_CYC * 1000u + RF_SYSCLK_KHZ_NOMINAL / 2u) / RF_SYSCLK_KHZ_NOMINAL))
_Static_assert(RF_MET_CHECK_US ==
               (uint32_t)(((uint64_t)RF_MET_CHECK_TICKS * RF_MET_CHECK_NFC * 1000u + RF_FC_KHZ / 2u) /
                          RF_FC_KHZ),
               "metronome self-check must expect the fc-only duration (23599 us)");

/* Returns false if clk_sys = RF_SYSCLK_KHZ_NOMINAL is not exactly
 * achievable (or RF_SYSCLK_KHZ was overridden to anything else) — caller
 * MUST halt (FR-CLK-2 / requirements EXCL-1). Core voltage first: 1.30 V at
 * ratio 25, 1.15 V at ratio 10, >= 10 ms settle (BEH-CLK-3). */
bool rf_clock_init(void);

uint32_t rf_sysclk_hz(void);

/* ~1 kHz-resolution frequency-counter reading of clk_sys: a sanity check
 * only, it cannot prove the clock is "exact" (BEH-CLK-1). */
uint32_t rf_sysclk_measured_khz(void);

/* clk_peri in Hz. After set_sys_clock_khz the SDK leaves clk_peri on
 * PLL_USB at 48 MHz (BEH-CLK-4 note in clock.c). */
uint32_t rf_periclk_hz(void);

#endif /* RF_CLOCK_H */

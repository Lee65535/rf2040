// SPDX-License-Identifier: MIT
/* rf_rx_env.pio word accumulator, protocol-neutral and header-only
 * (docs/m2c-iso15693-design.md §5.2, C3). Pure C, no SDK includes.
 *
 * rf_rx_env word (m2c-felica-design.md §5.1, src/pio/rf_rx_env.pio): bit 31 =
 * kind (1 START, 0 END), bits 30..0 = count since the previous word (or since
 * the enable);
 *   cycles(word) = count_cycles * count + (START ? off_start : off_end)
 * with the PIO program's RF_RX_ENV_COUNT_CYCLES 4, RF_RX_ENV_OFFSET_START 0,
 * RF_RX_ENV_OFFSET_END 9 (tests/host asserts the kind bit / mask against the
 * .pio). Units are SM cycles: clk_sys for the reader meter (PIO0 SM1, /1),
 * tag ticks for the tag meter (PIO0 SM2, /RF_TAG_ENV_CLKDIV).
 *
 * Event time = the prefix sum itself, for both kinds (14B D-S1.1: the PIO
 * documents T_S = R_S - 3 = sum after a START and T_E = R_E + 1 = sum after
 * an END). Origin: the enable = 0. Modulo 2^32.
 *
 * Identity: rf_env_acc_step() is word for word iso14b_env_acc_step() and
 * felica_env_events() (tests/host/test_iso15693_codec.c cross-checks all
 * three). The 14B accumulator is not migrated (O-C.6).
 *
 * Both functions are always_inline [Feas 6]: a plain `static inline` may get
 * an out-of-line .text (flash) copy at -Os that RF_RAMFUNC callers would then
 * call (check_ramfunc failure). */
#ifndef RF_ENV_ACC_H
#define RF_ENV_ACC_H

#include <stdbool.h>
#include <stdint.h>

#define RF_ENV_ACC_WORD_START  0x80000000u   /* == RF_RX_ENV_KIND_START */
#define RF_ENV_ACC_COUNT_MASK  0x7FFFFFFFu   /* == RF_RX_ENV_COUNT_MASK */

#define RF_ENV_ACC_INLINE static inline __attribute__((always_inline))   /* never an out-of-line .text copy */

typedef struct {
    uint32_t sum;                              /* prefix sum (SM cycles), modulo 2^32 */
    uint32_t count_cycles, off_start, off_end; /* RF_RX_ENV_* (4, 0, 9) */
} rf_env_acc_t;

RF_ENV_ACC_INLINE void rf_env_acc_init(rf_env_acc_t *a, uint32_t count_cycles, uint32_t off_start,
                                       uint32_t off_end)
{
    a->sum = 0u;
    a->count_cycles = count_cycles;
    a->off_start = off_start;
    a->off_end = off_end;
}

/* One word: *start = its kind; returns t = the new prefix sum (the event time). */
RF_ENV_ACC_INLINE uint32_t rf_env_acc_step(rf_env_acc_t *a, uint32_t word, bool *start)
{
    const bool st = (word & RF_ENV_ACC_WORD_START) != 0u;
    a->sum += a->count_cycles * (word & RF_ENV_ACC_COUNT_MASK) + (st ? a->off_start : a->off_end);
    *start = st;
    return a->sum;
}

#endif /* RF_ENV_ACC_H */

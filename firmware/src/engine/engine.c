// SPDX-License-Identifier: MIT
/* RF engine transceive (docs/m1-design.md §3.1; architecture.md §5.1).
 * BEH-MET-2: all TX/RX timing from metronome wraps, never CPU cycles.
 * BEH-RF-3: reader modulation = carrier gating per action.
 * FR-ARCH-2: the whole xfer path is SRAM-resident and calls only SRAM
 * functions (rf_metronome_*, rf_field_on/off, rf_capture_reader_*,
 * rf_capture_env_*) and
 * static-inline SDK helpers. NFR-4: every wait is bounded.
 * NFR-5: no heap, no recursion, no division (M0+ divide helpers may live
 * in flash) — only shifts.
 *
 * Clean-room: fresh implementation. */
#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/sync.h"
#include "hardware/timer.h"

#include "rf2040_pins.h"
#include "rf_engine.h"
#include "hal/rf_capture.h"
#include "hal/rf_carrier.h"
#include "hal/rf_metronome.h"

_Static_assert(RF_ENGINE_RX_UNIT_NFC == 32u, "RX tick math below uses >> 5");
_Static_assert(RF_ENGINE_MIN_UNIT_NFC * (uint32_t)RF_SYS_PER_FC >= RF_ENGINE_MIN_UNIT_CYC,
               "per-action work needs >= RF_ENGINE_MIN_UNIT_CYC cycles/tick");
_Static_assert(RF_ENGINE_MIN_UNIT_NFC <= RF_ENGINE_RX_UNIT_NFC,
               "the 14A unit (32/fc) must be a legal TX unit");
/* Overflow bound of the per-action product below (single 32-bit MULS). */
_Static_assert((uint64_t)0xFFFFu * RF_METRONOME_MAX_NFC < ((uint64_t)1u << 32),
               "ticks * unit_nfc must fit 32 bits");

/* Per-wrap timeout: one tick of n/fc is n * 73.75 ns < n / 8 us, plus a
 * margin for the 1 us timer granularity and the poll itself. */
#define WAIT_MARGIN_US 10u
static inline uint32_t __attribute__((always_inline)) tick_timeout_us(uint32_t unit_nfc)
{
    return (unit_nfc >> 3) + WAIT_MARGIN_US;
}

/* Field state straight from hardware (inline, SRAM-safe): carrier.c keeps
 * the carrier PWM slice enabled exactly while the field is on (BEH-RF-1/2).
 * rf_field_is_on() itself is a flash function, so it is not called here.
 * The slice is per board (rf_board.carrier_slice): its CSR address comes
 * from carrier.c's RAM register cache, filled at rf_carrier_init(). Called
 * once per transfer, before the IRQ-masked timed region. */
static inline bool __attribute__((always_inline)) field_is_on_hw(void)
{
    return (*rf_carrier_hw.slice & PWM_CH0_CSR_EN_BITS) != 0u;   /* CSR at +0 */
}

/* Metronome TOP for the NEXT period. PWM TOP is double-buffered: the value
 * written now takes effect at the next wrap, so the tick grid continues
 * phase-continuously (unlike rf_metronome_arm(), which restarts the
 * counter). Same RF_SYS_PER_FC*n - 1 formula as rf_metronome_arm (BEH-MET-1). */
static inline void __attribute__((always_inline)) metronome_set_next_unit(uint32_t n_fc)
{
    pwm_set_wrap(RF_METRONOME_SLICE, (uint16_t)((uint32_t)RF_SYS_PER_FC * n_fc - 1u));
}

static inline bool __attribute__((always_inline)) in_xip(const void *p)
{
    return ((uintptr_t)p >> 28) == 0x1u;   /* 0x1xxxxxxx = flash/XIP */
}

bool rf_engine_init(void)
{
    rf_metronome_init();   /* idempotent: slice configured, stopped */
    return rf_capture_init();
}

#if RF_SYS_PER_FC == 10
/* At r10 a timer read on every poll adds more than a carrier period
 * of jitter under APB contention. Poll the PWM directly in bounded
 * batches. Only PWM wraps advance the waveform; the timer still
 * aborts a stalled metronome. */
static bool __attribute__((noinline)) __time_critical_func(wait_ask)(uint32_t to_us)
{
    const uint32_t mask = 1u << RF_METRONOME_SLICE;
    const uint32_t t0 = timer_hw->timerawl;
    do {
#pragma GCC unroll 8
        for (unsigned i = 0; i < 96u; ++i) {
            if (pwm_hw->intr & mask) {
                pwm_hw->intr = mask;
                return true;
            }
        }
    } while ((uint32_t)(timer_hw->timerawl - t0) <= to_us);
    return false;
}
#endif

static inline bool __attribute__((always_inline)) wait_tx_wrap(uint32_t to_us, bool ask)
{
#if RF_SYS_PER_FC == 10
    if (ask) return wait_ask(to_us);
#else
    (void)ask;
#endif
    return rf_metronome_wait_timeout(to_us);
}

/* Wait `n` wraps; false on the first expired wait. */
static inline bool __attribute__((always_inline)) wait_ticks(uint32_t n, uint32_t to_us, bool ask)
{
    while (n--) {
        if (!wait_tx_wrap(to_us, ask)) {
            return false;
        }
    }
    return true;
}

/* The transceive sequence, instantiated twice (docs/m2c-felica-design.md
 * §4.2, §5.2): ext = ask = env = false is the legacy OOK/period path.
 * With ext = true the modulation and meter are selected at run time
 * from x. The 14A reader now uses OOK with the envelope meter. */
static inline rf_status_t __attribute__((always_inline))
xfer_body(const rf_xfer_t *x, rf_xfer_result_t *r, const bool ext, const bool ask, const bool env)
{
    if (r == NULL) {
        return RF_PARAM;
    }
    r->rx_count = 0;
    r->rx_start_nfc = 0;
    r->overflow = false;
    if (x == NULL || x->tx == NULL || x->tx_len == 0u ||
        /* r10 has 160 cycles per 424 kbit/s Manchester half. The ASK path
         * only writes CC; OOK retains the full per-action budget.
         * tools/m0sim/check_carrier.py checks this path on the actual ELF. */
        (x->unit_nfc < RF_ENGINE_MIN_UNIT_NFC && !(ask && env && x->unit_nfc == 16u)) ||
        x->unit_nfc > RF_METRONOME_MAX_NFC ||
        in_xip(x->tx) || (x->rx_max != 0u && (x->rx_buf == NULL || in_xip(x->rx_buf))) ||
        x->rx_window_nfc > UINT32_MAX - 31u) {
        return RF_PARAM;
    }
    uint64_t total_nfc = (uint64_t)x->rx_delay_nfc + x->rx_window_nfc;
    for (uint32_t i = 0; i < x->tx_len; i++) {
        if (x->tx[i].ticks == 0u || x->tx[i].level > 1u) {
            return RF_PARAM;
        }
        /* ticks <= 65535 (uint16) and unit_nfc <= RF_METRONOME_MAX_NFC
         * (65536/N = 2621 | 6553, checked above): the product is
         * < 2^16 * MAX_NFC < 2^29 (static-asserted < 2^32). 32-bit multiply (single
         * MULS), 64-bit only for the running sum: a 64-bit multiply would
         * call __aeabi_lmul from flash inside this SRAM function. */
        total_nfc += (uint32_t)x->tx[i].ticks * x->unit_nfc;
    }
    if (total_nfc > RF_ENGINE_MAX_XFER_NFC) {
        return RF_PARAM;   /* bounded IRQ-masked time (NFR-4) */
    }
    if (x->tx[x->tx_len - 1u].level != 1u) {
        return RF_PARAM;   /* reader TX must end with the carrier on */
    }
    if (ext && (x->tx_mod > RF_TX_MOD_ASK || x->rx_meter > RF_RX_METER_ENV ||
                (env && x->rx_max != 0u &&
                 (x->rx_env_gap_cyc < RF_ENGINE_ENV_GAP_MIN_CYC ||
                  x->rx_env_gap_cyc > RF_ENGINE_ENV_GAP_MAX_CYC)))) {
        return RF_PARAM;
    }
    if (!field_is_on_hw()) {
        return RF_FIELD_OFF;
    }
    /* Snapshot the active drive pair before the timed loop. Both words
     * can be asymmetric on C2. CC latches at the next carrier wrap. */
    const uint32_t nominal = rf_carrier_hw.cc_nominal;
    volatile uint32_t *const cc = rf_carrier_hw.cc;
    uint32_t ask_delta = 0u;   /* ASK word - nominal word (mod 2^32) */
    if (ask) {
        ask_delta = rf_carrier_hw.cc_ask - nominal;
        /* computed here: GCC would otherwise sink the subtraction past
         * the W0 wait, onto the first edge's path */
        __asm__ volatile("" : "+r"(ask_delta));
        *cc = nominal;
    }

    const uint32_t tx_to = tick_timeout_us(x->unit_nfc);
    const uint32_t rx_to = tick_timeout_us(RF_ENGINE_RX_UNIT_NFC);
    const uint32_t d_ticks = x->rx_delay_nfc >> 5;                 /* floor */
    const uint32_t w_ticks = (x->rx_window_nfc + 31u) >> 5;        /* ceil */
    const bool retarget = (x->unit_nfc != RF_ENGINE_RX_UNIT_NFC);
    rf_status_t st = RF_OK;
    uint8_t level = 1u;          /* field is on */
    bool capturing = false;

    /* Interrupts masked for the whole timed region: an ISR between a wrap
     * and the field write would shift a Miller pause. */
    const uint32_t irq = save_and_disable_interrupts();

    if (!rf_metronome_arm(x->unit_nfc)) {
        st = RF_PARAM;
        goto out;
    }
    /* W0: sync to a wrap so action 0 starts on the grid. */
    if (!wait_tx_wrap(tx_to, ask)) {
        st = RF_TIMEOUT;
        goto out;
    }

    /* ---- TX: one field write per level change, right after a wrap ---- */
    for (uint32_t i = 0; i < x->tx_len; i++) {
        const rf_action_t a = x->tx[i];
        if (a.level != level) {
            if (ask) {
                /* one store; no level branch (level 0 -> mask ~0 -> the
                 * ASK word): the same wait-return -> store path both ways */
                *cc = nominal + (ask_delta & ((uint32_t)a.level - 1u));
            } else if (a.level) {
                rf_field_on();   /* restarts the carrier at phase 0 */
            } else {
                rf_field_off();
            }
            level = a.level;
        }
        uint32_t n = a.ticks;
        if (i + 1u == x->tx_len) {
            /* Last action: wait all but its final tick, then (if needed)
             * stage the RX unit so it latches exactly at W_end. */
            if (!wait_ticks(n - 1u, tx_to, ask)) {
                st = RF_TIMEOUT;
                goto out;
            }
            if (retarget) {
                metronome_set_next_unit(RF_ENGINE_RX_UNIT_NFC);
            }
            n = 1u;
        }
        if (!wait_ticks(n, tx_to, ask)) {
            st = RF_TIMEOUT;
            goto out;
        }
    }
    /* W_end = TX end. The grid now ticks at 32/fc, phase-continuous. */

    /* ---- RX: delay, then capture window ---- */
    if (!wait_ticks(d_ticks, rx_to, false)) {
        st = RF_TIMEOUT;
        goto out;
    }
    r->rx_start_nfc = d_ticks << 5;
    if (x->rx_max != 0u) {
        capturing = env ? rf_capture_env_start(x->rx_buf, x->rx_max, x->rx_env_gap_cyc)
                        : rf_capture_reader_start(x->rx_buf, x->rx_max);
        if (!capturing) {
            r->overflow = true;
            st = RF_OVERFLOW;
            goto out;
        }
    }
    if (!wait_ticks(w_ticks, rx_to, false)) {
        st = RF_TIMEOUT;
        goto out;
    }

out:
    if (capturing) {
        const uint32_t words = env ? rf_capture_env_stop() : rf_capture_reader_stop();
        if (!capture_dma_result(words, x->rx_max, &r->rx_count, &r->overflow) && st == RF_OK) {
            st = RF_OVERFLOW;
        }
    }
    rf_metronome_stop();
    if (ask) {
        *cc = nominal;   /* every exit: carrier back to nominal */
    } else if (level == 0u) {
        rf_field_on();   /* never leave the field in a pause (NFR-4) */
    }
    restore_interrupts(irq);
    return st;
}

/* ASK and/or env meter. Separate SRAM function so the period path
 * below keeps its own code and timing. */
static rf_status_t __attribute__((noinline)) __time_critical_func(xfer_ext)(const rf_xfer_t *x,
                                                                         rf_xfer_result_t *r)
{
    return xfer_body(x, r, true, x->tx_mod == RF_TX_MOD_ASK, x->rx_meter == RF_RX_METER_ENV);
}

rf_status_t __time_critical_func(rf_engine_reader_xfer)(const rf_xfer_t *x, rf_xfer_result_t *r)
{
    if (x != NULL && (x->tx_mod != RF_TX_MOD_OOK || x->rx_meter != RF_RX_METER_PERIOD)) {
        return xfer_ext(x, r);
    }
    return xfer_body(x, r, false, false, false);
}

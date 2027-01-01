// SPDX-License-Identifier: MIT
/* RF engine: paced reader TX + timed RX capture window
 * (docs/m1-design.md §3.1, architecture.md §5.1; BEH-MET-2, BEH-RF-3,
 * BEH-CAP-1, NFR-4). The transceive path runs from SRAM with interrupts
 * masked; every hardware wait is bounded.
 *
 * Timing model (all on ONE unbroken metronome grid, no re-arm after TX):
 *   W0        sync wrap; action 0 starts
 *   ...       action i lasts tx[i].ticks wraps of unit_nfc/fc
 *   W_end     last TX wrap = "TX end" (field stays on: last level must be 1)
 *   W_end + D wraps of 32/fc, D = floor(rx_delay_nfc / 32): capture enable
 *   + ceil(rx_window_nfc / 32) wraps: capture stop
 * If unit_nfc != 32 the PWM TOP is rewritten during the LAST TX tick; TOP
 * is double-buffered and latches at W_end, so the RX grid continues
 * phase-continuously from TX end (no counter restart, no re-arm offset).
 *
 * Error budget (sysclk cycles; 1/fc = N = RF_SYS_PER_FC cycles, 25 at
 * 339 MHz, 10 at 135.6 MHz), estimated from the SRAM code paths (the
 * clk-ratio audit's M0+ cycle model measured wrap -> field edge 58..78 clk,
 * wrap -> capture enable 130..140 clk on main, 132..143 on the board
 * slice), to be confirmed on the scope
 * (test-plan T2.0/T2). CPU work is constant in cycles, so it costs 2.5x
 * more fc at ratio 10:
 *   - every field edge lags its wrap by L_set ~ 25..80 cycles (wrap-flag
 *     poll + rf_field_on/off) = 1..3.2/fc at 25, 2.5..8/fc at 10;
 *     identical for all edges, so pause widths and spacings are exact to
 *     the poll jitter (0..~10 cycles = 0.4/fc at 25, 1/fc at 10; ISO t1
 *     28..40.5/fc holds for the 32/fc pause at both ratios);
 *   - capture enable lags its wrap by L_start ~ 50..145 cycles
 *     (2..5.8/fc at 25, 5..14.5/fc at 10; board slice, m0sim write trace of
 *     rf_engine_reader_xfer: SM enable 132 clk after its wrap at 25x unit
 *     32, 143 at 25x unit 8, 138 at 10x unit 32, i.e. +2/+3/+2 vs main's
 *     130/140/136 from the changed register allocation; docs/board-design.md
 *     "As built");
 *   - hence PICC SOF (cycles from capture enable) =
 *       (FDT - last_pause_end_to_end - rx_start_nfc) * N + L_set - L_start
 *     i.e. a constant bias of about -10..-80 cycles (< 3.2/fc at 25,
 *     < 8/fc at 10) plus +-10 cycles of poll jitter — well inside one
 *     subcarrier period (16/fc = 16 N = 400 | 160 cycles) and the 128/fc
 *     early-open margin used by iso14a_reqa, at both ratios.
 */
#ifndef RF_ENGINE_H
#define RF_ENGINE_H

#include <stdbool.h>
#include <stdint.h>

#include "pico.h"       /* __time_critical_func (firmware-only header) */
#include "rf_types.h"   /* rf_action_t, rf_status_t, rf_status_str() — pure C, shared */
#include "rf_ratio.h"   /* RF_SYS_PER_FC (clk_sys per 1/fc) */

#define RF_ENGINE_RX_UNIT_NFC  32u   /* RX delay/window tick (fixed, 2.36 us) */
/* Upper bound on one xfer's TX + RX time (IRQs are masked throughout):
 * 50 ms = 678000/fc — covers a 256-byte 14A frame (~22 ms) plus FWT-class
 * windows; larger requests are refused with RF_PARAM (NFR-4). */
#define RF_ENGINE_MAX_XFER_NFC  678000u
/* Smallest TX unit: >= RF_ENGINE_MIN_UNIT_CYC cycles per tick leaves room
 * for the per-action work (wrap poll + rf_field_on/off, measured up to
 * ~80 cycles, + the last-tick TOP rewrite). ceil(200 / N) = 8/fc at ratio
 * 25, 20/fc at ratio 10 (14A uses 32/fc: 800 | 320 cycles). */
#define RF_ENGINE_MIN_UNIT_CYC  200u
#define RF_ENGINE_MIN_UNIT_NFC  \
    ((RF_ENGINE_MIN_UNIT_CYC + (uint32_t)RF_SYS_PER_FC - 1u) / (uint32_t)RF_SYS_PER_FC)   /* 8 | 20 */

typedef struct {
    uint32_t           unit_nfc;      /* metronome unit for TX (14A: 32);
                                         RF_ENGINE_MIN_UNIT_NFC..RF_METRONOME_MAX_NFC,
                                         plus 16 for ASK + ENV (FeliCa 424) */
    const rf_action_t *tx;            /* SRAM (read during TX; XIP refused) */
    uint32_t           tx_len;        /* >= 1; ticks >= 1 each; last level = 1 */
    uint32_t           rx_delay_nfc;  /* TX end -> capture enable, 1/fc */
    uint32_t           rx_window_nfc; /* capture duration, 1/fc */
    uint32_t          *rx_buf;        /* raw PIO words (periods or envelope), SRAM */
    uint32_t           rx_max;        /* 0 -> no capture (TX only) */
    /* FeliCa extension (docs/m2c-felica-design.md §4.2/§5.2), at the END so
     * designated initialisers elsewhere keep working: zero = OOK and period meter. */
    uint8_t            tx_mod;        /* RF_TX_MOD_OOK (0): level 0 = field off (14A);
                                         RF_TX_MOD_ASK (1): level 0 = carrier CC =
                                         this board's ASK word (rf_carrier_hw.cc_ask, set by
                                         rf_carrier_init: RF_CARRIER_CC_ASK on a Pico, halves
                                         swapped on a Zero, so each board NET gets the same
                                         waveform), level 1 = rf_carrier_hw.cc_nominal
                                         (*rf_carrier_hw.cc); the field is never switched */
    uint8_t            rx_meter;      /* RF_RX_METER_PERIOD (0): rf_rx_period words;
                                         RF_RX_METER_ENV (1): rf_rx_env words (including 14A),
                                         gap = rx_env_gap_cyc */
    uint16_t           rx_env_gap_cyc;/* env meter gap budget G in clk_sys
                                         (RF_RX_METER_ENV only): RF_ENGINE_ENV_GAP_MIN_CYC..
                                         RF_ENGINE_ENV_GAP_MAX_CYC, else RF_PARAM */
} rf_xfer_t;

#define RF_TX_MOD_OOK       0u
#define RF_TX_MOD_ASK       1u
#define RF_RX_METER_PERIOD  0u
#define RF_RX_METER_ENV     1u
/* Env gap range (§5.1: 2..64/fc): 50..1600 clk_sys at ratio 25, 20..640 at
 * ratio 10. */
#define RF_ENGINE_ENV_GAP_MIN_CYC  RF_CYC_PER_NFC(2u)
#define RF_ENGINE_ENV_GAP_MAX_CYC  RF_CYC_PER_NFC(64u)

typedef struct {
    uint32_t rx_count;        /* words captured */
    uint32_t rx_start_nfc;    /* capture enable, 1/fc after TX end (actual,
                                 = 32 * floor(rx_delay_nfc / 32)) */
    bool     overflow;        /* buffer full, or DMA failed (rx_count == 0) */
} rf_xfer_result_t;

/* Capture HAL (PIO programs, DMA) + metronome. Flash; call once at boot. */
bool rf_engine_init(void);

/* Reader transceive (SRAM). tx_mod == OOK and rx_meter == PERIOD use
 * the legacy path. Other combinations, including 14A's OOK and ENV, use
 * a separate instantiation of the same sequence (the dispatch test runs
 * before the IRQ-masked timed region; docs/m2c-felica-design.md §15 D-S3-5):
 *   ASK: one CC store per level change instead of rf_field_on/off; CC = NOMINAL is written
 *        before the timed region and on EVERY exit path (OK, TIMEOUT, PARAM
 *        after the start); the field must already be on (else RF_FIELD_OFF)
 *        and is never switched;
 *   ENV: rf_capture_env_start/stop(rx_env_gap_cyc) instead of the period
 *        meter, at the same grid points (rx_start_nfc semantics unchanged).
 * tx_mod or rx_meter > 1 -> RF_PARAM; ENV with rx_max != 0 and a gap outside
 * RF_ENGINE_ENV_GAP_MIN/MAX_CYC -> RF_PARAM.
 * Returns RF_OK when the timed sequence ran
 * (whatever was received — interpreting rx words is the caller's job),
 * RF_FIELD_OFF if the carrier is off, RF_PARAM on a bad descriptor,
 * RF_TIMEOUT if any metronome wait expired (field is left ON, capture and
 * metronome stopped), RF_OVERFLOW when DMA cannot arm or complete reliably
 * (zero usable words). A full, valid capture sets overflow but leaves
 * the engine status RF_OK for diagnostic decoding. *r is always written. */
rf_status_t __time_critical_func(rf_engine_reader_xfer)(const rf_xfer_t *x, rf_xfer_result_t *r);

#endif /* RF_ENGINE_H */

// SPDX-License-Identifier: MIT
/* ISO 14443B reader binding (docs/m2c-iso14b-design.md §10; contract and decisions in
 * iso14b_reader_rf.h). Firmware only, flash: glues the pure codec (iso14b_pcd_encode,
 * iso14b_env_acc_*, iso14b_rx_decode) and the SRAM engine transceive.
 *
 * Written fresh for rf2040 (contract §0: no donor; nothing from GPL readers or any lib/rfal). */
#include <string.h>

#include "iso14b_reader_rf.h"
#include "engine/rf_engine.h"
#include "hal/rf_capture.h"
#include "app/rf_arena.h"           /* buffers: arena member b14 (docs/m3-design.md §3.5) */

/* S1 open items (§15 S1 "Open", Integration "S4 API"): the static asserts that need rf_engine.h. */
_Static_assert(ISO14B_PCD_TX_UNIT_NFC == RF_ENGINE_RX_UNIT_NFC,
               "14B reader TX unit (1/4 etu) = the engine's 32/fc RX grid");
_Static_assert(ISO14B_WIRE_MAX == ISO14B_FRAME_MAX, "S1 codec frame bound = S2 ISO14B_FRAME_MAX");
_Static_assert(RF_CYC_PER_NFC(ISO14B_ENV_GAP_NFC) >= RF_ENGINE_ENV_GAP_MIN_CYC &&
                   RF_CYC_PER_NFC(ISO14B_ENV_GAP_NFC) <= RF_ENGINE_ENV_GAP_MAX_CYC &&
                   RF_CYC_PER_NFC(ISO14B_ENV_GAP_NFC) <= 0xFFFFu,
               "env gap inside the engine's range (rx_env_gap_cyc is 16 bits)");
_Static_assert(sizeof(iso14b_env_ev_t) == 8u, "8 B per event (D-I.1)");
/* the longest frame's TX plus the delay leaves room for a window (TX <= 256 * 40 + 96 units) */
_Static_assert((ISO14B_PCD_SOF_LOW_Q_MAX + ISO14B_PCD_SOF_HIGH_Q_MAX + ISO14B_PCD_EOF_Q_MAX + 1u +
                ISO14B_WIRE_MAX * (40u + ISO14B_PCD_EGT_Q_MAX)) * ISO14B_PCD_TX_UNIT_NFC +
                       ISO14B_RD_DELAY_NFC < RF_ENGINE_MAX_XFER_NFC,
               "a 256-byte frame + rx_delay fits the engine bound");

/* M3 (docs/m3-design.md §3.5): the action, word and event buffers are the reader arena's b14 member
 * (per-transfer scratch, claimed at every entry), in every build. */
#define s_tx (rf_arena.b14.tx)
#define s_rx (rf_arena.b14.rx)
#define s_ev (rf_arena.b14.ev)
static iso14b_reader_rf_diag_t s_diag;
static const iso14b_pcd_t s_pcd = { iso14b_rf_xfer, NULL };

const iso14b_reader_rf_diag_t *iso14b_reader_rf_last(void)
{
    return &s_diag;
}

const iso14b_pcd_t *iso14b_reader_rf_pcd(void)
{
    return &s_pcd;
}

/* capture-enable cycles -> 1/fc after T_end (0 stays 0 = none) [O-S4.3] */
static uint32_t after_tend(uint32_t cyc, uint32_t rx_start_nfc)
{
    if (cyc == 0u) {
        return 0u;
    }
    return ISO14B_RD_TERM_NFC + rx_start_nfc + cyc / (uint32_t)RF_SYS_PER_FC;
}

rf_status_t iso14b_rf_xfer(void *ctx, const uint8_t *wire, uint32_t n, uint32_t wait_nfc, uint8_t *rx,
                           uint32_t rx_max, uint32_t *rx_len)
{
    return iso14b_rf_xfer_ex(ctx, wire, n, wait_nfc, rx, rx_max, rx_len, NULL);
}

rf_status_t iso14b_rf_xfer_ex(void *ctx, const uint8_t *wire, uint32_t n, uint32_t wait_nfc, uint8_t *rx,
                              uint32_t rx_max, uint32_t *rx_len, const iso14b_pcd_tx_t *tx)
{
    (void)ctx;
    memset(&s_diag, 0, sizeof s_diag);
    s_diag.xfer = RF_PARAM;
    s_diag.decode = RF_NORESP;
    if (rx_len != NULL) {
        *rx_len = 0;
    }
    if (wire == NULL || rx_len == NULL || (rx == NULL && rx_max != 0u) || n == 0u || n > ISO14B_WIRE_MAX) {
        return RF_PARAM;
    }
    if (!rf_arena_claim(RF_ARENA_B14)) {
        return RF_PARAM;   /* a sniff session / FILE_PROGRAM holds the arena (§3.5) */
    }

    /* ---- TX: NRZ-L / 10 % ASK actions, 1/4 etu unit ---- */
    const size_t na = iso14b_pcd_encode(wire, n, tx, s_tx, ISO14B_PCD_ACTIONS_MAX);
    if (na == 0u) {
        return RF_PARAM;
    }
    uint32_t units = 0;
    for (size_t i = 0; i < na; i++) {
        units += s_tx[i].ticks;
    }
    const uint32_t tx_nfc = units * ISO14B_PCD_TX_UNIT_NFC;

    /* ---- RX delay / window (§2.4), clamped to the engine bound ---- */
    const uint32_t delay = ISO14B_RD_DELAY_NFC;
    uint32_t window = iso14b_rd_window_nfc(wait_nfc, rx_max);
    if (!iso14b_rd_clamp_window(tx_nfc, delay, RF_ENGINE_MAX_XFER_NFC, &window)) {
        return RF_PARAM;
    }
    const uint32_t gap = RF_CYC_PER_NFC(ISO14B_ENV_GAP_NFC);
    s_diag.tx_nfc = tx_nfc;
    s_diag.delay_nfc = delay;
    s_diag.window_nfc = window;
    s_diag.gap_eff_cyc = rf_capture_env_gap_eff_cycles(gap);

    rf_xfer_t x = {
        .unit_nfc = ISO14B_PCD_TX_UNIT_NFC,
        .tx = s_tx,
        .tx_len = (uint32_t)na,
        .rx_delay_nfc = delay,
        .rx_window_nfc = window,
        .rx_buf = s_rx,
        .rx_max = window != 0u ? ISO14B_RD_RX_WORDS : 0u,
        .tx_mod = RF_TX_MOD_ASK,
        .rx_meter = RF_RX_METER_ENV,
        .rx_env_gap_cyc = (uint16_t)gap,
    };
    rf_xfer_result_t res;
    const rf_status_t st = rf_engine_reader_xfer(&x, &res);
    s_diag.xfer = st;
    s_diag.rx_words = res.rx_count;
    s_diag.overflow = res.overflow;
    s_diag.rx_start_nfc = res.rx_start_nfc;
    if (st != RF_OK) {
        return st;                                  /* 1. engine status */
    }
    if (window == 0u || res.rx_count == 0u) {
        return RF_NORESP;                           /* 2. nothing captured */
    }

    /* ---- RX: words -> events (origin = capture enable) -> one PICC frame ---- */
    const uint32_t nw = res.rx_count <= ISO14B_RD_RX_WORDS ? res.rx_count : ISO14B_RD_RX_WORDS;
    iso14b_env_acc_t acc;
    iso14b_env_acc_init(&acc, rf_capture_env_count_cycles(), rf_capture_env_offset_start(),
                        rf_capture_env_offset_end());
    /* TX and DMA are finished. Expand toward the unread tail of s_rx
     * in ascending order (layout checked in rf_arena.h). */
    iso14b_env_events(&acc, s_rx, nw, s_ev);
    const iso14b_rx_cfg_t cfg = {
        .cycles_per_fc = RF_SYS_PER_FC,
        .gap_cyc = s_diag.gap_eff_cyc,
        .lock_periods = 0,
        .egt_max_etu = 0,
    };
    uint32_t len = 0;
    const rf_status_t ds = iso14b_rx_decode(s_ev, nw, &cfg, rx, rx_max, &len, &s_diag.info);
    s_diag.decode = ds;
    s_diag.len = len;
    s_diag.lock_nfc = after_tend(s_diag.info.lock_cyc, res.rx_start_nfc);
    s_diag.sof_nfc = after_tend(s_diag.info.sof_cyc, res.rx_start_nfc);
    s_diag.eof_nfc = after_tend(s_diag.info.eof_cyc, res.rx_start_nfc);
    if (res.overflow) {
        return RF_OVERFLOW;                         /* 3. words were lost [O-S4.2] */
    }
    if (ds == RF_OK || ds == RF_OVERFLOW) {
        *rx_len = len;                              /* RF_OVERFLOW: len == rx_max */
    }
    return ds;                                      /* 4. decode status */
}

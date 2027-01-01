// SPDX-License-Identifier: MIT
/* FeliCa reader binding (docs/m2c-felica-design.md §10; contract and decisions in
 * felica_reader_rf.h). Firmware only, flash: glues the pure codec (felica_pcd_encode,
 * felica_env_events / felica_env_decode via felica_pcd_frames) and the SRAM engine transceive.
 *
 * Written fresh for rf2040 (contract §0: all radio code is new; nothing from RFAL/ST25R). */
#include <string.h>

#include "felica_reader_rf.h"
#include "felica_codec.h"
#include "app/rf_arena.h"           /* buffers: arena member fel (docs/m3-design.md §3.5) */
#include "engine/rf_engine.h"
#include "hal/rf_capture.h"

_Static_assert(FELICA_HALF_NFC == RF_ENGINE_RX_UNIT_NFC,
               "FeliCa TX unit (one half) = the engine's 32/fc RX grid");
_Static_assert(RF_CYC_PER_NFC(FELICA_ENV_GAP_NFC) >= RF_ENGINE_ENV_GAP_MIN_CYC &&
                   RF_CYC_PER_NFC(FELICA_ENV_GAP_NFC) <= RF_ENGINE_ENV_GAP_MAX_CYC &&
                   RF_CYC_PER_NFC(FELICA_ENV_GAP_NFC) <= 0xFFFFu,
               "env gap inside the engine's range (rx_env_gap_cyc is 16 bits)");

/* M3 (docs/m3-design.md §3.5): the action, word and event buffers and felica_pcd's Polling scratch are the
 * reader arena's fel member (per-transfer scratch, claimed at every entry), in every build. */
#define s_tx (rf_arena.fel.tx)
#define s_rx (rf_arena.fel.rx)
#define s_ev (rf_arena.fel.ev)
static felica_reader_rf_diag_t s_diag;
static const felica_pcd_t s_pcd = { felica_rf_xfer, NULL, rf_arena.fel.poll_resp };

const felica_reader_rf_diag_t *felica_reader_rf_last(void)
{
    return &s_diag;
}

const felica_pcd_t *felica_reader_rf_pcd(void)
{
    return &s_pcd;
}

rf_status_t felica_rf_xfer(void *ctx, const felica_pcd_req_t *rq, felica_pcd_resp_t *resp,
                           uint32_t max, uint32_t *n)
{
    (void)ctx;
    memset(&s_diag, 0, sizeof s_diag);
    s_diag.xfer = RF_PARAM;
    if (n != NULL) {
        *n = 0;
    }
    if (rq == NULL || rq->pkt == NULL || n == NULL || (resp == NULL && max != 0u)) {
        return RF_PARAM;
    }
    if (!rf_arena_claim(RF_ARENA_FEL)) {
        return RF_PARAM;   /* a sniff session / FILE_PROGRAM holds the arena (§3.5) */
    }

    /* ---- TX: Manchester / 10 % ASK actions ---- */
    const size_t na = felica_pcd_encode(rq->pkt, FELICA_PREAMBLE_BYTES, s_tx, FELICA_PCD_ACTIONS_MAX);
    if (na == 0u) {
        return RF_PARAM;
    }
    uint32_t halves = 0;
    for (size_t i = 0; i < na; i++) {
        halves += s_tx[i].ticks;
    }
    const uint32_t half_nfc = rq->rate424 ? FELICA_HALF_NFC / 2u : FELICA_HALF_NFC;
    const uint32_t tx_nfc = halves * half_nfc;

    /* ---- RX window: counted from the command end = TX end - half_nfc [O-S4.1] ---- */
    const uint32_t delay = rq->rx_open_nfc > half_nfc ? rq->rx_open_nfc - half_nfc : 0u;
    if ((uint64_t)tx_nfc + delay > RF_ENGINE_MAX_XFER_NFC) {
        return RF_PARAM;
    }
    uint32_t window = rq->rx_window_nfc;
    const uint32_t room = RF_ENGINE_MAX_XFER_NFC - tx_nfc - delay;
    if (window > room) {
        window = room;   /* capped: bounded IRQ-masked time (NFR-4, §2.2) */
    }
    const uint32_t gap = RF_CYC_PER_NFC(FELICA_ENV_GAP_NFC);
    s_diag.tx_nfc = tx_nfc;
    s_diag.delay_nfc = delay;
    s_diag.window_nfc = window;
    s_diag.gap_eff_cyc = rf_capture_env_gap_eff_cycles(gap);

    rf_xfer_t x = {
        .unit_nfc = half_nfc,
        .tx = s_tx,
        .tx_len = (uint32_t)na,
        .rx_delay_nfc = delay,
        .rx_window_nfc = window,
        .rx_buf = s_rx,
        .rx_max = window != 0u ? FELICA_RD_RX_WORDS : 0u,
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
        return st;
    }
    if (window == 0u || res.rx_count == 0u) {
        return RF_NORESP;
    }

    /* ---- RX: words -> events -> frames ---- */
    const felica_env_cfg_t cfg = {
        .count_cycles = rf_capture_env_count_cycles(),
        .off_start = rf_capture_env_offset_start(),
        .off_end = rf_capture_env_offset_end(),
        .gap_cyc = s_diag.gap_eff_cyc,
        .cycles_per_fc = RF_SYS_PER_FC,
        .min_preamble_bits = FELICA_RX_MIN_PREAMBLE_BITS,
        .rate424 = rq->rate424,
    };
    const uint32_t nw = res.rx_count <= FELICA_RD_RX_WORDS ? res.rx_count : FELICA_RD_RX_WORDS;
    const uint32_t ne = felica_env_events(s_rx, nw, &cfg, s_ev, FELICA_RD_RX_WORDS);
    s_diag.events = ne;
    /* event time 0 = capture enable = command end + half_nfc + rx_start_nfc */
    const uint32_t t0 = res.rx_start_nfc + half_nfc;
    const uint32_t k = felica_pcd_frames(s_ev, ne, &cfg, t0, rq->polling, resp, max, &s_diag.first_nfc);
    s_diag.frames = k;
    *n = k;
    if (res.overflow) {
        return RF_OVERFLOW;   /* words were lost: the status says so, the frames stay readable */
    }
    return k != 0u ? RF_OK : RF_NORESP;
}

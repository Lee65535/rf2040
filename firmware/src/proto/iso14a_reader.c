// SPDX-License-Identifier: MIT
/* ISO/IEC 14443-3 Type A reader transport (docs/m1-design.md §3.4,
 * docs/m2a-design.md §7; behaviors.md §6.1-§6.3, BEH-14A; BEH-CAP-1/5).
 * Firmware only: glues the pure codec (iso14a.c), the engine (SRAM
 * transceive) and the pure RX decoder (rx_decode.c) into the bit-level
 * iso14a_pcd transport; iso14a_reqa() (M1 API) is a thin wrapper over the
 * same transfer. The app runs iso14a_reader_xfer from SRAM.
 *
 * Clean-room: written from the public ISO/IEC 14443 framing. */
#include <string.h>

#include "rf2040_pins.h"
#include "iso14a_reader.h"
#include "app/rf_arena.h"           /* TX actions and RX words: arena member a14 (docs/m3-design.md §3.5) */
#include "engine/rf_engine.h"
#include "engine/rx_decode.h"
#include "hal/rf_capture.h"
#include "rf_env_acc.h"

#define BIT_NFC        ISO14A_BIT_NFC   /* one 106 kbit/s bit = 128/fc */
#define ATQA_BITS       18u   /* 2 bytes + 2 odd parity bits */
/* Open the capture one bit before the nominal PICC SOF (FDT tolerance and
 * engine bias, see rf_engine.h); keep it open for SOF + the expected bits
 * + EOF + 2 bits of margin: window = 128 + wait + (bits + 4) * 128 (for
 * ATQA: 23 bits = 2944/fc, the M1 window). */
#define RX_EARLY_NFC   BIT_NFC
#define RX_EXTRA_BITS  4u

/* C2 nfca10 default (docs/c2-bench-2026-12-21.md). Bridge individual
 * carrier peaks but preserve the 8/fc quiet part of a subcarrier cycle. */
#define ENV_GAP_NFC 3u

/* Per-transfer scratch in the shared arena (docs/m3-design.md §3.5). */
#define TX_MAX_ACTIONS ISO14A_RD_TX_ACTIONS
#define RX_MAX_WORDS   ISO14A_RD_RX_WORDS
#define REQA_RX_BITS   64u

#define s_tx (rf_arena.a14.tx)
#define s_rx (rf_arena.a14.rx)
static iso14a_reader_diag_t s_diag;
static iso14a_pcd_t s_pcd = { iso14a_reader_xfer, NULL };

/* In place: one START per 16/fc subcarrier period, whether the load
 * raises or lowers the tap amplitude. The two cases differ in phase,
 * which rf_rx14a_decode fits from the SOF. Ignore carrier already present
 * at enable (the nominal SOF is still at least 128/fc away). Both START
 * and END count toward the time from enable. A dropped word invalidates
 * the time base, so never decode a broken START/END sequence. */
static rf_status_t envelope_starts(uint32_t nw, uint32_t *ne)
{
    rf_env_acc_t acc;
    rf_env_acc_init(&acc, rf_capture_env_count_cycles(), rf_capture_env_offset_start(),
                    rf_capture_env_offset_end());
    *ne = 0u;
    for (uint32_t i = 0u; i < nw; ++i) {
        bool start;
        const uint32_t t = rf_env_acc_step(&acc, s_rx[i], &start);
        if (start != ((i & 1u) == 0u)) {
            return RF_FRAMEERR;
        }
        if (start && t > RF_CYC_PER_NFC(8u)) {
            s_rx[(*ne)++] = t;
        }
    }
    return RF_OK;
}

size_t iso14a_build_short_frame(uint8_t cmd7, rf_action_t *out, size_t max,
                                uint32_t *tail_nfc)
{
    uint8_t bits[1];
    const uint8_t data = (uint8_t)(cmd7 & 0x7Fu);
    /* short frame: 7 data bits, LSB first, no parity (ISO/IEC 14443-3) */
    if (iso14a_frame_bits(&data, 7u, false, bits, 8u) != 7u) {
        return 0;
    }
    return iso14a_miller_encode(bits, 7u, out, max, tail_nfc);
}

const iso14a_reader_diag_t *iso14a_reader_last(void)
{
    return &s_diag;
}

iso14a_pcd_t *iso14a_reader_pcd(void)
{
    return &s_pcd;
}

rf_status_t RF_APP_RAMFUNC(iso14a_reader_xfer)(void *ctx, const iso14a_pcd_tx_t *tx, iso14a_pcd_rx_t *rx)
{
    (void)ctx;
    memset(&s_diag, 0, sizeof s_diag);
    if (rx != NULL) {
        rx->nbits = 0;
        rx->coll_bit = -1;
    }
    if (tx == NULL || rx == NULL || tx->bits == NULL || tx->nbits == 0u ||
        tx->nbits > ISO14A_MAX_FRAME_BITS || tx->fdt_n > RF_ENGINE_MAX_XFER_NFC / BIT_NFC ||
        (tx->rx_max_bits != 0u && (rx->bits == NULL || rx->max_bits == 0u))) {
        return RF_PARAM;
    }
    if (!rf_arena_claim(RF_ARENA_A14)) {
        return RF_PARAM;   /* a sniff session / FILE_PROGRAM holds the arena (§3.5) */
    }

    uint32_t tail_nfc = 0;
    const size_t na = iso14a_miller_encode(tx->bits, tx->nbits, s_tx, TX_MAX_ACTIONS, &tail_nfc);
    if (na == 0u) {
        return RF_PARAM;
    }
    uint64_t tx_nfc = 0;
    for (size_t i = 0; i < na; i++) {
        tx_nfc += (uint64_t)s_tx[i].ticks * ISO14A_TICK_FC;
    }

    /* FDT is counted from the end of the last PCD pause (behaviors §6.2);
     * the engine counts from TX end, tail_nfc later. "Last bit" = last
     * framed bit on air (a parity bit for whole-byte frames). */
    const bool last_one = iso14a_last_bit(tx->bits, tx->nbits);
    const uint32_t fdt = iso14a_fdt_nfc(tx->fdt_n, last_one);
    const uint32_t lead = tail_nfc + RX_EARLY_NFC;
    const uint32_t delay = (fdt > lead) ? fdt - lead : 0u;
    if (tx_nfc + delay > RF_ENGINE_MAX_XFER_NFC) {
        return RF_PARAM;
    }
    uint64_t window = 0;
    if (tx->rx_max_bits != 0u) {
        window = (uint64_t)BIT_NFC + tx->rx_wait_nfc +
                 ((uint64_t)tx->rx_max_bits + RX_EXTRA_BITS) * BIT_NFC;
        const uint64_t room = RF_ENGINE_MAX_XFER_NFC - tx_nfc - delay;
        if (window > room) {
            window = room;   /* capped: bounded IRQ-masked time (NFR-4) */
        }
    }

    rf_xfer_t x = {
        .rx_meter = RF_RX_METER_ENV,
        .rx_env_gap_cyc = RF_CYC_PER_NFC(ENV_GAP_NFC),
        .unit_nfc = ISO14A_TICK_FC,
        .tx = s_tx,
        .tx_len = (uint32_t)na,
        .rx_delay_nfc = delay,
        .rx_window_nfc = (uint32_t)window,
        .rx_buf = s_rx,
        .rx_max = window != 0u ? RX_MAX_WORDS : 0u,
    };
    rf_xfer_result_t res;
    const rf_status_t st = rf_engine_reader_xfer(&x, &res);
    s_diag.xfer = st;
    s_diag.rx_words = res.rx_count;
    s_diag.overflow = res.overflow || res.rx_count >= RX_MAX_WORDS;
    s_diag.rx_start_nfc = res.rx_start_nfc;
    if (st != RF_OK) {
        return st;
    }
    if (window == 0u) {
        return RF_OK;   /* TX only */
    }
    if (s_diag.overflow) {
        return RF_OVERFLOW;   /* never decode a truncated capture */
    }
    if (res.rx_count == 0u) {
        return RF_NORESP;
    }

    /* Capture length actually used by the engine: whole 32/fc ticks. */
    const uint32_t win_ticks = (uint32_t)((window + RF_ENGINE_RX_UNIT_NFC - 1u) / RF_ENGINE_RX_UNIT_NFC);
    rf_rx_cfg_t cfg = {
        .cycles_per_fc = RF_SYS_PER_FC,
        .halfbit_min_edges = 2u,   /* provisional until T4 */
        .end_cycle = win_ticks * RF_ENGINE_RX_UNIT_NFC * RF_SYS_PER_FC,
    };
    uint32_t ne;
    s_diag.decode = envelope_starts(res.rx_count, &ne);
    if (s_diag.decode != RF_OK) {
        return s_diag.decode;
    }

    rf_rx14a_info_t info;
    const rf_status_t ds = rf_rx14a_decode(s_rx, ne, &cfg, rx->bits, rx->max_bits, &info);
    s_diag.decode = ds;
    s_diag.nbits = info.nbits;
    s_diag.sof_cycle = info.sof_cycle;
    if (ds == RF_OK || ds == RF_COLLISION) {
        /* last pause end -> SOF = (TX end - tail) .. capture enable .. SOF */
        s_diag.fdt_meas_nfc = tail_nfc + res.rx_start_nfc + info.sof_cycle / RF_SYS_PER_FC;
    }
    switch (ds) {
    case RF_OK:
        rx->nbits = info.nbits;
        return RF_OK;
    case RF_COLLISION:
        rx->nbits = info.nbits;
        rx->coll_bit = info.coll_bit;
        return RF_COLLISION;
    case RF_PARAM:
        return RF_OVERFLOW;   /* more bits than rx->max_bits */
    default:
        return ds;            /* RF_NORESP, RF_FRAMEERR */
    }
}

rf_status_t iso14a_reqa(bool wupa, uint8_t atqa[2])
{
    if (atqa == NULL) {
        memset(&s_diag, 0, sizeof s_diag);
        return RF_PARAM;
    }
    /* short frame: the 7 framed bits are the command's 7 data bits */
    const uint8_t cmd = (uint8_t)((wupa ? ISO14A_WUPA : ISO14A_REQA) & 0x7Fu);
    uint8_t rxb[(REQA_RX_BITS + 7u) / 8u] = { 0 };
    const iso14a_pcd_tx_t tx = {
        .bits = &cmd,
        .nbits = 7u,
        .fdt_n = ISO14A_FDT_N_SHORT,
        .rx_wait_nfc = 0u,
        .rx_max_bits = ATQA_BITS,
    };
    iso14a_pcd_rx_t rx = { .bits = rxb, .max_bits = REQA_RX_BITS, .nbits = 0, .coll_bit = -1 };
    const rf_status_t st = iso14a_reader_xfer(NULL, &tx, &rx);
    if (st != RF_OK && st != RF_COLLISION) {
        return st;
    }
    if (rx.nbits != ATQA_BITS) {
        return RF_FRAMEERR;
    }

    uint8_t bytes[2];
    size_t nbytes = 0, extra = 0;
    rf_status_t us = iso14a_unframe(rxb, rx.nbits, bytes, sizeof bytes, &nbytes, &extra);
    if (us == RF_PARAM || nbytes != 2u || extra != 0u) {
        return RF_FRAMEERR;
    }
    /* ATQA is sent LSB byte first (ISO/IEC 14443-3), e.g. 44 00. */
    atqa[0] = bytes[0];
    atqa[1] = bytes[1];
    if (st == RF_COLLISION) {
        return RF_COLLISION;   /* bits OR'ed by several PICCs; atqa filled */
    }
    return us;   /* RF_OK or RF_PARITYERR */
}

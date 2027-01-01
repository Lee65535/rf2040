// SPDX-License-Identifier: MIT
/* ISO/IEC 15693 reader binding (docs/m2c-iso15693-design.md §10, §2.4): iso15693_vcd's injected transport
 * (iso15693_vcd_xfer_fn) over the SRAM engine transceive rf_engine_reader_xfer(). The .c is firmware only
 * (flash; the engine's timed region is SRAM with IRQs masked inside the engine only). The timing rules
 * below are pure static-inline functions with no SDK include, shared with tests/host (air15693,
 * fwtest_iso15693_reader_rf).
 *
 * One transfer (iso15693_rf_xfer):
 *   1. n > 0: iso15693_pcd_encode(wire, n, NULL) (1-of-4, 100 % ASK OOK actions on the 32/fc unit); n == 0:
 *      iso15693_pcd_encode_eof(NULL) (a lone EOF after ISO15693_PCD_EOF_LEAD_Q units of carrier), into a static
 *      SRAM rf_action_t[ISO15693_PCD_ACTIONS_MAX]. The EOF pause rises ISO15693_RD_EOF_TAIL_NFC before the end
 *      of the actions (S1 O-S1.1: 4 + (4 - pause_q) units), so T_end (the EOF rise) = end - that tail;
 *   2. engine xfer: unit_nfc 32, tx_mod ISO15693_RD_TX_MOD (OOK), rx_meter RF_RX_METER_ENV, requested gap
 *      RF_CYC_PER_NFC(ISO15693_ENV_GAP_NFC); rx_delay ISO15693_RD_RX_DELAY_NFC (from the end of the actions,
 *      4064/fc for a 128-cycle pause or 4032/fc for 96; capture opens at T_end + 4192/fc in either case);
 *      window iso15693_rd_window_nfc(wait, rx_max) (§2.4: the latest answer start for the wait kind, minus
 *      the window start, + the high-rate frame of min(rx_max, ISO15693_RD_RX_MAX) bytes + 128/fc);
 *      ISO15693_WAIT_NONE: rx_delay = window = rx_max = 0 (TX only). TX + delay + window >
 *      RF_ENGINE_MAX_XFER_NFC: the WRITE wait's window is clamped down to the largest answer that fits, at
 *      least ISO15693_RD_WRITE_ANS_MIN bytes [R-2] (iso15693_rd_window_fit: an iso15693_vcd_raw option-0
 *      Write Multiple with a large rx_max, n_tx + n_rx > 97); otherwise RF_PARAM, nothing sent (cannot
 *      happen for a 1-of-4 request <= ISO15693_WIRE_MAX bytes);
 *   3. iso15693_rx_starts in place on the word buffer (the meter formula from rf_capture_env_count_cycles /
 *      _offset_start / _offset_end, merge 2/fc), then iso15693_rx_decode(cycles_per_fc RF_SYS_PER_FC).
 * Status precedence (§5.3, binding): the engine status (RF_FIELD_OFF, RF_TIMEOUT, RF_PARAM); WAIT_NONE ->
 * RF_OK (*rx_len 0); no word captured -> RF_NORESP; capture buffer full -> RF_OVERFLOW (*rx_len 0; the
 * words that fit are still decoded into the diag); else the decode status: RF_OK with *rx_len bytes (CRC
 * included, not checked: iso15693_vcd does), RF_OVERFLOW with *rx_len = rx_max, RF_NORESP / RF_FRAMEERR /
 * RF_COLLISION with *rx_len 0.
 * Argument errors (wait > ISO15693_WAIT_NONE, NULL rx_len, wire NULL with n > 0, rx NULL on a waiting
 * xfer (even with rx_max 0), n > ISO15693_WIRE_MAX, a frame the encoder refuses) -> RF_PARAM before anything is
 * sent.
 *
 * Buffers (SRAM, not reentrant; since M3 the reader arena's v15 member, docs/m3-design.md §3.5): actions 520 x 4 B, ISO15693_RD_RX_WORDS words (32 KB at the default
 * 8192: words(n) = 128 (n + 1) + 2, so a 56-byte answer needs 7298).
 *
 * As built (contract §15 "S4"): [O-S4.1] the window start and rx_delay are derived from the EOF tail of the
 * configured pause width (§2.3's 4064 is the pause_q 4 value); [O-S4.2] a capture overflow still decodes the
 * captured START times (diag only) and returns RF_OVERFLOW; [O-S4.3] diag times are 1/fc after T_end (the
 * VCD EOF pause rise); [O-S4.4] WAIT_NONE returns RF_OK (the VCD's stay-quiet success, O-S2.8). Review fix
 * [R-2]: the WRITE window is clamped (iso15693_rd_window_fit) instead of RF_PARAM. */
#ifndef ISO15693_READER_RF_H
#define ISO15693_READER_RF_H

#include <stdbool.h>
#include <stdint.h>

#include "iso15693_codec.h"
#include "iso15693_frame.h"
#include "iso15693_vcd.h"
#include "rf_types.h"

#ifndef ISO15693_RD_RX_WORDS
#define ISO15693_RD_RX_WORDS 8192u
#endif
/* answer bytes (flags + data + CRC) one window is sized for (§2.4; == ISO15693_VCD_RX_MAX, O-S2.6) */
#ifndef ISO15693_RD_RX_MAX
#define ISO15693_RD_RX_MAX 56u
#endif
/* carrier before the first SOF after iso15693_rf_field_on() (>= 1 ms [std-check]) */
#ifndef ISO15693_RD_FIELD_GUARD_US
#define ISO15693_RD_FIELD_GUARD_US 2000u
#endif
/* reader TX modulation (§4.3): OOK = 100 % ASK (conformant); RF_TX_MOD_ASK (1) = the shared CC pair, 9.9 %
 * at 25 x fc, a bench option only */
#ifndef ISO15693_RD_TX_MOD
#define ISO15693_RD_TX_MOD 0u   /* RF_TX_MOD_OOK (rf_engine.h is firmware-only) */
#endif

/* The VCD EOF pause rises this long before the end of the actions (O-S1.1): the 4-unit terminator plus
 * the unused rest of the pause slot (4 - pause_q units). */
#define ISO15693_RD_EOF_TAIL_NFC \
    ((ISO15693_PCD_TERM_Q + ISO15693_Q_PER_SLOT - ISO15693_PCD_PAUSE_Q) * ISO15693_PCD_TX_UNIT_NFC)   /* 128 or 160 */
/* The window opens 128/fc before t1min after the EOF rise (§2.4) [O-S4.1]. */
#define ISO15693_RD_OPEN_NFC (ISO15693_T1_MIN_NFC - 128u)                                             /* 4192 */
/* rx_delay from the end of the actions (§2.3: 4064 = 4320 - 128 terminator - 128 margin). */
#ifndef ISO15693_RD_RX_DELAY_NFC
#define ISO15693_RD_RX_DELAY_NFC (ISO15693_RD_OPEN_NFC - ISO15693_RD_EOF_TAIL_NFC)
#endif
_Static_assert(ISO15693_RD_RX_DELAY_NFC % 32u == 0u, "rx_delay on the engine's 32/fc RX grid (§10)");
_Static_assert(ISO15693_RD_RX_DELAY_NFC + ISO15693_RD_EOF_TAIL_NFC == ISO15693_RD_OPEN_NFC,
               "the capture opens at T_end + t1min - 128/fc");
_Static_assert(ISO15693_RD_EOF_TAIL_NFC != 128u || ISO15693_RD_RX_DELAY_NFC == 4064u, "§2.3: 4064 with pause_q 4");
_Static_assert(ISO15693_RD_RX_MAX >= 12u && 128u * (ISO15693_RD_RX_MAX + 1u) + 2u <= ISO15693_RD_RX_WORDS,
               "the RX arena holds the longest answer (words(n) = 128 (n + 1) + 2)");
_Static_assert(ISO15693_RD_RX_MAX == ISO15693_VCD_RX_MAX, "O-S2.6: the VCD sizes its windows by the binding's cap");
_Static_assert(ISO15693_RD_TX_MOD <= 1u, "ISO15693_RD_TX_MOD: 0 (OOK) or 1 (ASK)");
_Static_assert(ISO15693_RD_FIELD_GUARD_US >= 1000u && ISO15693_RD_FIELD_GUARD_US <= 100000u,
               "field guard 1..100 ms");

/* engine bound (= RF_ENGINE_MAX_XFER_NFC, asserted in the .c where rf_engine.h is visible) */
#define ISO15693_RD_MAX_XFER_NFC 678000u

/* VICC high-rate frame of n bytes (SOF + n bytes + EOF, §2.4): 4096 (n + 1). */
static inline uint32_t iso15693_rd_frame_nfc(uint32_t nbytes)
{
    return 4096u * (nbytes + 1u);
}

/* Latest answer start after the EOF rise (§2.4 T_last): T1 -> t1max; WRITE -> 20 ms + 32/fc. */
static inline uint32_t iso15693_rd_last_nfc(uint32_t wait)
{
    return wait == ISO15693_WAIT_WRITE ? ISO15693_WRITE_MAX_NFC + 32u : ISO15693_T1_MAX_NFC;
}

/* RX window (§2.4), counted from the capture enable (T_end + ISO15693_RD_OPEN_NFC):
 * (T_last - OPEN) + frame(min(rx_max, ISO15693_RD_RX_MAX)) + 128; WAIT_NONE (and any unknown kind) -> 0.
 * T1: frame + 320 (the window ends >= 896/fc after the latest last pulse: the EOF's 24-nc tail). */
static inline uint32_t iso15693_rd_window_nfc(uint32_t wait, uint32_t rx_max)
{
    if (wait != ISO15693_WAIT_T1 && wait != ISO15693_WAIT_WRITE) {
        return 0u;
    }
    const uint32_t n = rx_max < ISO15693_RD_RX_MAX ? rx_max : ISO15693_RD_RX_MAX;
    return (iso15693_rd_last_nfc(wait) - ISO15693_RD_OPEN_NFC) + iso15693_rd_frame_nfc(n) + 128u;
}

/* The engine's bound: tx + delay + window <= cap (no wrap). */
static inline bool iso15693_rd_fits(uint32_t tx_nfc, uint32_t delay_nfc, uint32_t window_nfc)
{
    return (uint64_t)tx_nfc + delay_nfc + window_nfc <= ISO15693_RD_MAX_XFER_NFC;
}

/* [R-2] The WRITE wait's window is clamped down to what fits the engine bound, never below an answer of
 * ISO15693_RD_WRITE_ANS_MIN bytes on the wire (an option-0 write-alike answer: flags + error code + CRC). */
#define ISO15693_RD_WRITE_ANS_MIN 4u

/* [R-2] The window an xfer of tx_nfc + delay_nfc uses (iso15693_rf_xfer, air15693): *window =
 * iso15693_rd_window_nfc(wait, rx_max) if tx + delay + it fits the engine bound. Else, for the WRITE wait only
 * (its 20 ms T_last takes 40 % of the bound), the window for the largest answer of k < min(rx_max,
 * ISO15693_RD_RX_MAX) bytes that fits, provided k >= ISO15693_RD_WRITE_ANS_MIN: an answer that starts by
 * T_last still fits if it is at most k bytes long, and a longer one fits if it starts early enough (a VICC
 * answers a write-alike in <= 4 bytes). false (RF_PARAM) otherwise: never for a 1-of-4 request <=
 * ISO15693_WIRE_MAX bytes (T1: static assert below; WRITE: k >= 33 at 64 bytes). WAIT_NONE / unknown: window 0. */
static inline bool iso15693_rd_window_fit(uint32_t wait, uint32_t rx_max, uint32_t tx_nfc, uint32_t delay_nfc,
                                          uint32_t *window)
{
    const uint32_t w = iso15693_rd_window_nfc(wait, rx_max);
    *window = w;
    if (iso15693_rd_fits(tx_nfc, delay_nfc, w)) {
        return true;
    }
    if (wait != ISO15693_WAIT_WRITE) {
        return false;
    }
    /* frame(k) = 4096 (k + 1) <= the bound - tx - delay - (T_last - OPEN) - 128 */
    const uint64_t fixed = (uint64_t)tx_nfc + delay_nfc + iso15693_rd_window_nfc(wait, 0u) - iso15693_rd_frame_nfc(0u);
    if (fixed + iso15693_rd_frame_nfc(ISO15693_RD_WRITE_ANS_MIN) > ISO15693_RD_MAX_XFER_NFC) {
        return false;
    }
    const uint32_t k = (uint32_t)((ISO15693_RD_MAX_XFER_NFC - fixed) >> 12) - 1u;   /* < min(rx_max, 56) here */
    *window = iso15693_rd_window_nfc(wait, k);
    return true;
}

/* §2.4 / §10 static checks: the worst xfers fit the engine bound */
_Static_assert(1024u + 4096u * ISO15693_WIRE_MAX + 512u + ISO15693_RD_RX_DELAY_NFC +
                       (ISO15693_T1_MAX_NFC - ISO15693_RD_OPEN_NFC) + 4096u * (ISO15693_RD_RX_MAX + 1u) + 128u <=
                   ISO15693_RD_MAX_XFER_NFC,
               "a 64-byte request + a 56-byte answer (T1) fits the engine bound");
_Static_assert(1024u + 4096u * 17u + 512u + ISO15693_RD_RX_DELAY_NFC +
                       (ISO15693_WRITE_MAX_NFC + 32u - ISO15693_RD_OPEN_NFC) + 4096u * 5u + 128u ==
                   (ISO15693_PCD_PAUSE_Q == 3u ? 362848u : 362880u),
               "§2.4: total length of Write Single Block (option 0) at the selected pause width");
_Static_assert(1024u + 4096u * ISO15693_WIRE_MAX + 512u + ISO15693_RD_RX_DELAY_NFC +
                       (ISO15693_WRITE_MAX_NFC + 32u - ISO15693_RD_OPEN_NFC) +
                       4096u * (ISO15693_RD_WRITE_ANS_MIN + 1u) + 128u <=
                   ISO15693_RD_MAX_XFER_NFC,
               "[R-2] a 64-byte request with the WRITE wait fits a write-alike answer");

/* What happened in the last iso15693_rf_xfer() (demo / bench diagnostics). */
typedef struct {
    rf_status_t xfer;          /* engine status (RF_OK if the timed sequence ran; RF_PARAM before) */
    rf_status_t decode;        /* iso15693_rx_decode status (RF_NORESP if not run) */
    uint32_t    tx_nfc;        /* action list length, 1/fc (T_end = tx_nfc - ISO15693_RD_EOF_TAIL_NFC) */
    uint32_t    delay_nfc;     /* rx_delay_nfc passed to the engine (from the end of the actions) */
    uint32_t    window_nfc;    /* rx_window_nfc passed to the engine */
    uint32_t    rx_start_nfc;  /* capture enable after the end of the actions (engine, actual) */
    uint32_t    rx_words;      /* PIO words captured */
    uint32_t    starts;        /* START times after the merge */
    bool        overflow;      /* capture buffer full */
    uint32_t    len;           /* bytes decoded (also on errors) */
    /* [O-S4.3] 1/fc after T_end (the VCD EOF rise); 0 = not reached */
    uint32_t    sof_nfc;       /* grid anchor: the VICC SOF burst's first fs period */
    uint32_t    eof_nfc;       /* end of the VICC EOF */
    uint32_t    viol_bit;      /* first Manchester violation (bit index), UINT32_MAX if none */
    iso15693_rx_info_t info;   /* raw decoder info (clk_sys after the capture enable) */
} iso15693_reader_rf_diag_t;

const iso15693_reader_rf_diag_t *iso15693_reader_rf_last(void);

/* iso15693_vcd_xfer_fn over the engine (ctx unused). Needs rf_engine_init() and the carrier ON
 * (RF_FIELD_OFF otherwise). See the header comment for the contract. */
rf_status_t iso15693_rf_xfer(void *ctx, const uint8_t *wire, uint32_t n, uint32_t wait, uint8_t *rx,
                             uint32_t rx_max, uint32_t *rx_len);
/* iso15693_vcd_delay_fn: busy wait, IRQs on (ctx unused). */
void iso15693_rf_delay(void *ctx, uint32_t us);
/* Reader instance bound to iso15693_rf_xfer / iso15693_rf_delay (static, never NULL). */
iso15693_vcd_t *iso15693_reader_rf_vcd(void);
/* rf_field_on() + ISO15693_RD_FIELD_GUARD_US busy wait (IRQs on). Returns rf_field_is_on(). */
bool iso15693_rf_field_on(void);

#endif /* ISO15693_READER_RF_H */

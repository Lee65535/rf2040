// SPDX-License-Identifier: MIT
/* ISO 14443B reader binding (docs/m2c-iso14b-design.md §10, §2.4): iso14b_pcd's injected transport
 * (iso14b_pcd_xfer_fn) over the SRAM engine transceive rf_engine_reader_xfer(). Firmware only for the
 * .c (flash; the engine's timed region is SRAM with IRQs masked inside the engine only). The timing
 * rules below are pure static-inline functions with no SDK include, shared with tests/host (air14b,
 * fwtest_iso14b_reader_rf).
 *
 * One transfer (iso14b_rf_xfer):
 *   1. iso14b_pcd_encode(wire, n, NULL): 10 % ASK NRZ-L actions on the 32/fc unit into a static SRAM
 *      buffer sized for a 256-byte frame (ISO14B_PCD_ACTIONS_MAX, 10 KB). The actions end with ONE
 *      32/fc level-1 terminator: the PCD EOF rise (T_end) is ISO14B_RD_TERM_NFC before the end of the
 *      actions (S1 O-S1.1);
 *   2. engine xfer: unit_nfc 32, tx_mod RF_TX_MOD_ASK, rx_meter RF_RX_METER_ENV, requested gap
 *      G = RF_CYC_PER_NFC(ISO14B_ENV_GAP_NFC); rx_delay = ISO14B_RD_DELAY_NFC (864/fc = TR0min - 32 -
 *      128, counted from the end of the actions, i.e. the window opens 128/fc before T_end + TR0min,
 *      §2.4); window = iso14b_rd_window_nfc(wait_nfc, rx_max) clamped so that TX + delay + window <=
 *      RF_ENGINE_MAX_XFER_NFC (iso14b_rd_clamp_window; RF_PARAM if TX + delay alone exceed it);
 *   3. words -> iso14b_env_acc events (meter formula from rf_capture_env_count_cycles() /
 *      _offset_start() / _offset_end(), origin = capture enable) into a parallel static event array
 *      (ISO14B_RD_RX_WORDS x 8 B, D-I.1) -> iso14b_rx_decode(cycles_per_fc = RF_SYS_PER_FC, gap_cyc =
 *      the meter's EFFECTIVE gap rf_capture_env_gap_eff_cycles(G), lock / EGT defaults).
 * Status precedence (§5.3, binding): the engine status (RF_FIELD_OFF, RF_TIMEOUT, RF_PARAM); no word
 * captured (or a zero window) -> RF_NORESP; capture buffer full -> RF_OVERFLOW (the words that fit
 * are still decoded into the diag; *rx_len 0); else the decode status: RF_OK with *rx_len bytes
 * (CRC_B included, not checked: iso14b_pcd does), RF_OVERFLOW with *rx_len = rx_max (more bytes than
 * rx_max), RF_NORESP (no TR1 lock) / RF_FRAMEERR with *rx_len 0.
 * Argument errors (NULL wire / rx_len, rx NULL with rx_max > 0, n 0 or > ISO14B_WIRE_MAX, a frame the
 * encoder refuses) -> RF_PARAM before anything is sent.
 *
 * The reader arena's b14 member uses 64 KiB at the default 8192 words.
 * TX actions and RX words occupy separate halves until conversion to
 * events (§5.1: ~16 words per etu, an ATQB <= 3.5 k words; 8192 words
 * guarantee a 38-byte answer). -DISO14B_RD_RX_WORDS=... changes it.
 *
 * As built (contract §15 "S4"): [O-S4.1] the window rule for ISO14B_WAIT_ATQB uses the 15-byte
 * ATQB+CRC frame whatever rx_max is (iso14b_pcd_detect passes a 16-byte buffer); other waits use
 * min(rx_max, ISO14B_FRAME_MAX) bytes. [O-S4.2] a capture overflow still decodes the captured words
 * (diag only) and returns RF_OVERFLOW. [O-S4.3] diag times are 1/fc after T_end (the PCD EOF rise). */
#ifndef ISO14B_READER_RF_H
#define ISO14B_READER_RF_H

#include <stdbool.h>
#include <stdint.h>

#include "iso14b_codec.h"
#include "iso14b_frame.h"
#include "iso14b_pcd.h"
#include "rf_types.h"

#ifndef ISO14B_RD_RX_WORDS
#define ISO14B_RD_RX_WORDS 8192u
#endif
/* Reader wait cap (§2.3): FWT(fwi) above this reads as RF_NORESP (§14.6: CHINA_II announces FWI 8 =
 * 77 ms; an IRQ-enabled long wait is a follow-up). */
#ifndef ISO14B_RD_WAIT_CAP_NFC
#define ISO14B_RD_WAIT_CAP_NFC 135600u   /* 10 ms */
#endif

/* The reader TX terminator (one 32/fc level-1 unit after the EOF, O-S1.1). */
#define ISO14B_RD_TERM_NFC  ISO14B_PCD_TX_UNIT_NFC
/* rx_delay from the end of the actions (§2.4): TR0min - terminator - 128/fc early margin. */
#define ISO14B_RD_DELAY_NFC (ISO14B_TR0_MIN_NFC - ISO14B_RD_TERM_NFC - ISO14B_ETU_NFC)   /* 864 */
_Static_assert(ISO14B_RD_DELAY_NFC == 864u, "rx_delay = TR0min - 32 - 128 (§2.4)");
_Static_assert(ISO14B_RD_RX_WORDS >= 1024u, "the capture must hold at least an ATQB-class answer");

/* Longest PICC frame of n bytes on the air (§2.4): SOF max 14 etu, 12 etu per character (EGT 2),
 * EOF max 11 etu. */
static inline uint32_t iso14b_rd_frame_nfc(uint32_t nbytes)
{
    return (14u + 12u * nbytes + 11u) * ISO14B_ETU_NFC;
}

/* RX window before the engine clamp (§2.4): wait_nfc == ISO14B_WAIT_ATQB -> FWT_ATQB + the 15-byte
 * ATQB frame [O-S4.1]; otherwise min(wait_nfc, ISO14B_RD_WAIT_CAP_NFC) + the rx_max-byte frame
 * (rx_max capped at ISO14B_FRAME_MAX). */
static inline uint32_t iso14b_rd_window_nfc(uint32_t wait_nfc, uint32_t rx_max)
{
    if (wait_nfc == ISO14B_WAIT_ATQB) {
        return ISO14B_FWT_ATQB_NFC + iso14b_rd_frame_nfc(ISO14B_ATQB_MAX + 2u);
    }
    const uint32_t w = wait_nfc < ISO14B_RD_WAIT_CAP_NFC ? wait_nfc : ISO14B_RD_WAIT_CAP_NFC;
    const uint32_t n = rx_max < ISO14B_FRAME_MAX ? rx_max : ISO14B_FRAME_MAX;
    return w + iso14b_rd_frame_nfc(n);
}

/* Clamp a window so that tx + delay + window <= cap (the engine's IRQ-masked bound,
 * RF_ENGINE_MAX_XFER_NFC). Returns false (window untouched) if tx + delay alone exceed cap. */
static inline bool iso14b_rd_clamp_window(uint32_t tx_nfc, uint32_t delay_nfc, uint32_t cap_nfc,
                                          uint32_t *window_nfc)
{
    if ((uint64_t)tx_nfc + delay_nfc > cap_nfc) {
        return false;
    }
    const uint32_t room = cap_nfc - tx_nfc - delay_nfc;
    if (*window_nfc > room) {
        *window_nfc = room;
    }
    return true;
}

/* What happened in the last iso14b_rf_xfer() (demo / bench diagnostics). */
typedef struct {
    rf_status_t xfer;          /* engine status (RF_OK if the timed sequence ran; RF_PARAM before) */
    rf_status_t decode;        /* iso14b_rx_decode status (RF_NORESP if not run) */
    uint32_t    tx_nfc;        /* action list length, 1/fc (T_end = tx_nfc - ISO14B_RD_TERM_NFC) */
    uint32_t    delay_nfc;     /* rx_delay_nfc passed to the engine (from the end of the actions) */
    uint32_t    window_nfc;    /* rx_window_nfc passed to the engine (after the clamp) */
    uint32_t    rx_start_nfc;  /* capture enable after the end of the actions (engine, actual) */
    uint32_t    gap_eff_cyc;   /* G_eff used by the meter and the decoder */
    uint32_t    rx_words;      /* PIO words captured */
    bool        overflow;      /* capture buffer full */
    uint32_t    len;           /* bytes decoded (also on errors) */
    /* [O-S4.3] 1/fc after T_end (the PCD EOF rise); 0 = not reached */
    uint32_t    lock_nfc;      /* first START of the locked TR1 run */
    uint32_t    sof_nfc;       /* TR1 -> SOF flip */
    uint32_t    eof_nfc;       /* end of the PICC EOF */
    iso14b_rx_info_t info;     /* raw decoder info (clk_sys after the capture enable) */
} iso14b_reader_rf_diag_t;

const iso14b_reader_rf_diag_t *iso14b_reader_rf_last(void);

/* iso14b_pcd_xfer_fn over the engine (ctx unused). Needs rf_engine_init() and the carrier ON
 * (RF_FIELD_OFF otherwise). See the header comment for the contract. */
rf_status_t iso14b_rf_xfer(void *ctx, const uint8_t *wire, uint32_t n, uint32_t wait_nfc, uint8_t *rx,
                           uint32_t rx_max, uint32_t *rx_len);

/* M3 (docs/m3-design.md §3.8): iso14b_rf_xfer with the PCD TX framing (SOF low/high, EGT, EOF in 1/4 etu;
 * 0 fields -> the §2.3 build defaults) passed to iso14b_pcd_encode. tx == NULL is iso14b_rf_xfer
 * (which is exactly iso14b_rf_xfer_ex(..., NULL)); out-of-range fields -> RF_PARAM (encoder rejects). */
rf_status_t iso14b_rf_xfer_ex(void *ctx, const uint8_t *wire, uint32_t n, uint32_t wait_nfc, uint8_t *rx,
                              uint32_t rx_max, uint32_t *rx_len, const iso14b_pcd_tx_t *tx);

/* Reader instance bound to iso14b_rf_xfer (static, never NULL). */
const iso14b_pcd_t *iso14b_reader_rf_pcd(void);

#endif /* ISO14B_READER_RF_H */

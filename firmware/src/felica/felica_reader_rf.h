// SPDX-License-Identifier: MIT
/* FeliCa reader binding (docs/m2c-felica-design.md §10): felica_pcd's injected transport
 * (felica_pcd_xfer_fn) over the SRAM engine transceive rf_engine_reader_xfer(). Firmware only
 * (flash; the engine's timed region is SRAM with IRQs masked inside the engine only).
 *
 * One transfer:
 *   1. felica_pcd_encode(rq->pkt, FELICA_PREAMBLE_BYTES): 10 % ASK actions on a 32/fc (212) or 16/fc (424) unit into a
 *      static SRAM buffer sized for a 255-byte packet (FELICA_PCD_ACTIONS_MAX);
 *   2. engine xfer: unit_nfc = half_nfc, tx_mod RF_TX_MOD_ASK, rx_meter RF_RX_METER_ENV, requested gap
 *      G = RF_CYC_PER_NFC(FELICA_ENV_GAP_NFC) clk_sys. The RX window of rq is counted from the
 *      COMMAND END (end of the last CRC bit, §2.1), which is one half before the end of the
 *      actions (the encoder's terminating H half, §15 O-S1.3); the engine counts from the end of
 *      the actions, so rx_delay = rx_open_nfc - half_nfc (0 if smaller) [O-S4.1]. The window is capped
 *      so that TX + delay + window <= RF_ENGINE_MAX_XFER_NFC (RF_PARAM if TX + delay alone exceed
 *      it) [§2.2];
 *   3. words -> events (felica_env_events) with the meter formula from rf_capture_env_count_cycles()
 *      / _offset_start() / _offset_end() and gap_cyc = the meter's EFFECTIVE gap G_eff =
 *      rf_capture_env_gap_eff_cycles(G) = 12 + 4 * rf_rx_env_gap_counts(G) (§15 I-1);
 *   4. frames: felica_pcd_frames() (felica_env_decode loop until RF_NORESP); Polling slots from
 *      each frame's first_cyc, the capture enable lying rx_start_nfc + half_nfc after the command end
 *      (felica_pcd_slot_of(): slot interval with the RD_EARLY margin, §15 O-S4.3).
 * Status precedence (iso14a_reader.c): the engine status (RF_FIELD_OFF, RF_TIMEOUT, RF_PARAM);
 * no word captured -> RF_NORESP; capture buffer full -> RF_OVERFLOW (resp / *n still hold the
 * frames decoded from the words that were captured; felica_pcd treats the status as the result);
 * no frame at all -> RF_NORESP; else RF_OK with the per-frame statuses in resp[i].st.
 * Argument errors (NULL rq / pkt / n, resp NULL with max > 0, a packet the encoder refuses) ->
 * RF_PARAM before anything is sent.
 *
 * Buffers (SRAM, not reentrant; since M3 the reader arena's fel member, docs/m3-design.md §3.5, together
 * with felica_pcd's Polling scratch): FELICA_RD_RX_WORDS raw words (16 KB at 4096) and as many
 * events (8 B each, 32 KB at 4096) [O-S4.2]. A word pair per envelope run and at most one run per
 * bit (preamble zeros included) is ~390 words for one 18-byte Polling answer (47 preamble bits;
 * tests/host/fwtest_felica_reader_rf.c: 16 answers make 6197 words), so 4096 words hold ~10
 * answers (10 decoded there), NOT the 16 the contract's §10 sizing claimed [D-S4.1]; a fuller
 * Polling returns RF_OVERFLOW with the frames that fit. -DFELICA_RD_RX_WORDS=... raises it. */
#ifndef FELICA_READER_RF_H
#define FELICA_READER_RF_H

#include <stdbool.h>
#include <stdint.h>

#include "felica_pcd.h"
#include "rf_types.h"

#ifndef FELICA_RD_RX_WORDS
#define FELICA_RD_RX_WORDS 4096u
#endif

/* What happened in the last felica_rf_xfer() (demo / bench diagnostics). */
typedef struct {
    rf_status_t xfer;          /* engine status (RF_OK if the timed sequence ran) */
    uint32_t    tx_nfc;        /* action list length, 1/fc (command end = tx_nfc - half_nfc) */
    uint32_t    delay_nfc;     /* rx_delay_nfc passed to the engine (from the end of the actions) */
    uint32_t    window_nfc;    /* rx_window_nfc passed to the engine (after the cap) */
    uint32_t    rx_start_nfc;  /* capture enable after the end of the actions (engine, actual) */
    uint32_t    gap_eff_cyc;   /* G_eff used by the meter and the decoder */
    uint32_t    rx_words;      /* PIO words captured */
    uint32_t    events;        /* felica_env_events() count */
    uint32_t    frames;        /* entries put into resp[] */
    uint32_t    first_nfc;     /* first frame's first preamble transition after the command end (0 = none) */
    bool        overflow;      /* capture buffer full */
} felica_reader_rf_diag_t;

const felica_reader_rf_diag_t *felica_reader_rf_last(void);

/* felica_pcd_xfer_fn over the engine (ctx unused). Needs rf_engine_init() and the carrier ON
 * (RF_FIELD_OFF otherwise). See the header comment for the contract. */
rf_status_t felica_rf_xfer(void *ctx, const felica_pcd_req_t *rq, felica_pcd_resp_t *resp,
                           uint32_t max, uint32_t *n);

/* Reader instance bound to felica_rf_xfer (static, never NULL). */
const felica_pcd_t *felica_reader_rf_pcd(void);

#endif /* FELICA_READER_RF_H */

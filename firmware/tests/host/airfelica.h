// SPDX-License-Identifier: MIT
/* Virtual FeliCa air for host tests (docs/m2c-felica-design.md §13, slice S4): a
 * felica_pcd_xfer_fn that runs the reader stack against 1..AIRFELICA_MAX_CARDS felica_card images
 * through the REAL codecs and the reader binding's frame collection:
 *
 *   felica_pcd (command packet)
 *     -> felica_pcd_encode (reader TX actions, 32/fc unit)
 *     -> synthfelica_actions_halves -> synthfelica_pcd_edges (tag ENV falling edges, jitter /
 *        drift) -> synthfelica_pause_words (rf_rx_pause.pio words, 2w + 5) -> prefix sums
 *     -> per card: felica_tag_dec_start / _step / _idle (O-S1.9 refeed rule, as the engine)
 *        -> felica_tag_dec_result -> felica_process (that card bound, its own field session)
 *        -> T_tx = felica_tag_poll_tick(t_end, slot) (Polling) or felica_tag_turn_tick(t_end,
 *           t_end + process time) (other commands), the engine's pure timing rules
 *        -> felica_picc_halves (tag TX halves, 47-zero preamble)
 *     -> bursts on the reader's capture axis (cards answering in the same slot are merged by
 *        OR of their load-on halves: a collision; optional corruption of one slot's frame)
 *     -> synthfelica_env_words (rf_rx_env.pio words with the real RF_RX_ENV formula and G_eff)
 *     -> felica_env_events -> felica_pcd_frames (felica_env_decode loop + slot assignment: the
 *        same code felica_reader_rf.c runs) -> felica_pcd_resp_t[].
 *
 * The reader-side capture timing models the engine as felica_reader_rf.c drives it: rx_delay =
 * rx_open - 32 (command end = TX end - 32/fc, O-S1.3), capture enable at 32 * floor(delay / 32)
 * after the end of the actions, window capped at RF_ENGINE_MAX_XFER_NFC, length 32 * ceil(window
 * / 32). Ticks: 5 per 1/fc (both ratios); capture cycles: RF_SYS_PER_FC per 1/fc, i.e.
 * RF_SYS_PER_TAG_TICK per tick. Test-only, pure. */
#ifndef AIRFELICA_H
#define AIRFELICA_H

#include <stdbool.h>
#include <stdint.h>

#include "felica_card.h"
#include "felica_codec.h"
#include "felica_pcd.h"
#include "synthfelica.h"

#define AIRFELICA_MAX_CARDS 4u

typedef struct {
    felica_card_t    card;
    felica_session_t sess;
    uint8_t          slot;       /* the card's Polling slot (taken modulo TSN + 1) */
    uint8_t          present;    /* in the field */
    /* last transfer, per card */
    rf_status_t      rx_st;      /* its tag decoder's status for the command (RF_NORESP: nothing) */
    int32_t          tend_err;   /* decoder t_end - true command end, ticks */
    uint8_t          answered;   /* felica_process gave a response */
    uint32_t         tx_tick;    /* its answer's first half (tag ticks, synth time axis) */
} airfelica_card_t;

typedef struct {
    airfelica_card_t     cards[AIRFELICA_MAX_CARDS];
    uint32_t             ncards;
    synthfelica_env_cfg_t env;   /* reader-RX comparator + meter model (gap_cyc = G_eff) */
    synthfelica_pcd_cfg_t pcd;   /* reader -> tag edge model (start_tick, jitter, drift) */
    uint32_t             proc_ticks;   /* modelled felica_process time for non-Polling answers */
    int                  corrupt_slot; /* Polling: this slot's answer has one bit flipped (-1: none) */
    /* last transfer */
    uint32_t             xfers;
    uint32_t             words, events, frames;
    uint32_t             t0_nfc;       /* command end -> capture enable */
    uint32_t             first_nfc;    /* felica_pcd_frames' first frame transition */
    uint32_t             window_nfc;   /* after the cap */
    uint8_t              last_cmd[FELICA_PKT_MAX];
    uint32_t             last_cmd_len; /* as sent (rq->pkt[0]) */
    uint32_t             early;        /* answers that would start before the capture enable */
} airfelica_t;

/* Defaults: no cards, synthfelica env / pcd defaults (G = the meter's G_eff for 4/fc), start
 * tick 1000, proc 2000 ticks, no corruption. */
void airfelica_init(airfelica_t *a);

/* Add a card (felica_defaults with this IDm; FELICA_IMG_PROTECT cleared) answering Polling in
 * `slot`. Returns its index, -1 if full. */
int airfelica_add_card(airfelica_t *a, const uint8_t idm[8], uint8_t slot);

/* felica_pcd_xfer_fn (ctx = airfelica_t *). Statuses as felica_reader_rf.c: RF_PARAM for bad
 * arguments / packets, RF_NORESP when nothing decodes, else RF_OK with per-frame statuses. */
rf_status_t airfelica_xfer(void *ctx, const felica_pcd_req_t *rq, felica_pcd_resp_t *resp,
                           uint32_t max, uint32_t *n);

#endif /* AIRFELICA_H */

// SPDX-License-Identifier: MIT
/* Virtual ISO 14443B air for host tests (docs/m2c-iso14b-design.md §13, slice S4): an
 * iso14b_pcd_xfer_fn that runs the reader stack against 1..AIR14B_MAX_CARDS iso14b_picc instances
 * through the REAL codecs and the firmware's pure timing rules:
 *
 *   iso14b_pcd (wire frame incl. CRC_B)
 *     -> iso14b_pcd_encode (reader TX actions, 32/fc unit; the EOF rises one unit before the end)
 *     -> synth14b_actions_q -> synth14b_tag_words (tag env meter words, ticks; jitter / drift /
 *        glitches from the tag model)
 *     -> per card: iso14b_env_acc_step -> iso14b_tag_dec_edge / _idle, fed as the §11 engine feeds
 *        it (edges at their push ticks, _idle every 40 ticks, "now" read before the edge) -> CRC_B
 *        check -> iso14b_picc_prepare (CRC stripped) -> commit for every prepared frame (the engine's
 *        order: kind NONE commit(false) at the EOF, an answer commit(true) once "sent")
 *        -> t_tx = iso14b_tag_schedule(t_eof_rise, now at DONE, the §2.4 deadline) (the engine's
 *        pure rule, iso14b_tag_engine.h) -> CRC_B -> iso14b_picc_chips;
 *     -> the reader capture as iso14b_reader_rf.c drives the engine: rx_delay ISO14B_RD_DELAY_NFC
 *        from the end of the actions, capture enable at 32 * floor(delay / 32), window
 *        iso14b_rd_window_nfc(wait, rx_max) clamped by iso14b_rd_clamp_window to the engine bound,
 *        length 32 * ceil(window / 32) (iso14b_reader_rf.h, the binding's own pure rules);
 *     -> the answers on the capture axis (cards answering at the same instant are merged by OR of
 *        their load-on chips: a collision), cut at the window end -> synth14b_rd_words (reader env
 *        meter words, clk_sys of the build's ratio, comparator model from the rd config)
 *     -> iso14b_env_acc_step -> iso14b_rx_decode (cycles_per_fc RF_SYS_PER_FC, G_eff) with the
 *        binding's status precedence (no word -> RF_NORESP, > ISO14B_RD_RX_WORDS words ->
 *        RF_OVERFLOW, else the decode status; RF_OK / RF_OVERFLOW set *rx_len).
 * Per transfer it records, per card, the tag decoder's EOF-rise error, the answer's first chip
 * after the TRUE PCD EOF rise (1/fc) and whether it lay inside the capture window. Ticks: 5 per
 * 1/fc (both ratios); capture cycles: RF_SYS_PER_FC per 1/fc. Test-only, pure. */
#ifndef AIR14B_H
#define AIR14B_H

#include <stdbool.h>
#include <stdint.h>

#include "iso14b_codec.h"
#include "iso14b_frame.h"
#include "iso14b_pcd.h"
#include "iso14b_picc.h"
#include "synth14b.h"

#define AIR14B_MAX_CARDS 4u

typedef struct {
    iso14b_card_t card;
    iso14b_picc_t picc;
    uint8_t       present;     /* in the field */
    /* last transfer */
    rf_status_t   rx_st;       /* its tag decoder status (RF_NORESP: nothing decoded) */
    int32_t       rise_err;    /* decoder t_eof_rise - true EOF rise, ticks */
    uint8_t       answered;    /* an answer went out */
    uint8_t       late;        /* an answer was due but the §2.4 deadline had passed */
    uint32_t      tx_nfc;      /* first chip after the true PCD EOF rise, 1/fc (rounded down) */
    uint32_t      tx_ticks;    /* the same in ticks */
    uint8_t       in_window;   /* the whole answer lay inside the capture window */
} air14b_card_t;

typedef struct {
    air14b_card_t     cards[AIR14B_MAX_CARDS];
    uint32_t          ncards;
    synth14b_tag_cfg_t tag;    /* reader -> tag air (start_tick, jitter, drift, polarity of nothing) */
    synth14b_rd_cfg_t  rd;     /* tag -> reader air (comparator mode / polarity, skew, jitter) */
    uint32_t          corrupt_answer;  /* nonzero: invert ISO14B_CHIPS_PER_ETU chips of the merged answer
                                        * from this chip index (1-based): one bit's phase */
    /* last transfer */
    uint32_t          xfers;
    uint32_t          tx_nfc, delay_nfc, window_nfc, rx_start_nfc;
    uint32_t          words;
    uint32_t          answers;  /* cards that answered */
    uint32_t          early;    /* answers starting before the capture enable (never expected) */
    uint32_t          cut;      /* answers not entirely inside the window */
    rf_status_t       decode;   /* iso14b_rx_decode status (RF_NORESP if not run) */
    uint8_t           last_cmd[ISO14B_FRAME_MAX];
    uint32_t          last_cmd_len;   /* as sent (wire incl. CRC) */
    uint32_t          last_wait;
} air14b_t;

/* Defaults: no cards, synth14b_tag_defaults / synth14b_rd_defaults (dense, present = load off),
 * no corruption. */
void air14b_init(air14b_t *a);

/* Add a card (a copy of *card, PICC seeded with seed). Returns its index, -1 if full. The copy's
 * ctx (CHINA_II: the UID pointer) is kept as is. */
int air14b_add_card(air14b_t *a, const iso14b_card_t *card, uint32_t seed);

/* A PICC seed (searched from `from`) for which card answers a REQB/WUPB with 2^n_exp slots in
 * `slot` (1..2^n_exp), as the first draw after iso14b_picc_init. */
uint32_t air14b_seed_for_slot(const iso14b_card_t *card, uint8_t n_exp, uint8_t slot, uint32_t from);

/* iso14b_pcd_xfer_fn (ctx = air14b_t *): statuses as iso14b_reader_rf.c. */
rf_status_t air14b_xfer(void *ctx, const uint8_t *wire, uint32_t n, uint32_t wait_nfc, uint8_t *rx,
                        uint32_t rx_max, uint32_t *rx_len);

#endif /* AIR14B_H */

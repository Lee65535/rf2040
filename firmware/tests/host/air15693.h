// SPDX-License-Identifier: MIT
/* Virtual ISO/IEC 15693 air for host tests (docs/m2c-iso15693-design.md §13, slice S4): an
 * iso15693_vcd_xfer_fn that runs the reader stack (iso15693_vcd) against 1..AIR15693_MAX_CARDS iso15693_vicc
 * instances through the REAL codecs and the firmware's pure timing rules:
 *
 *   iso15693_vcd (wire request incl. CRC, or n = 0: a lone EOF)
 *     -> iso15693_pcd_encode / _encode_eof (reader TX actions, 32/fc unit; 1-of-256 _encode256 when use256 is
 *        set: a synthesiser-only request, the reader never sends it)
 *     -> synth15693_actions_pauses -> per card: synth15693_tag_words (tag env words, ticks; that card's pause
 *        edge jitter, meter seed)
 *     -> rf_env_acc_step -> iso15693_tag_dec_start, _idle right after it (D-S1.3), _edge at each word's push
 *        tick, _idle every AIR15693_IDLE_STEP ticks while the FIFO is empty ("now" read before the word, as the
 *        §11 loop) -> CRC (iso14b_crc_ok, C2) -> iso15693_vicc_prepare / _prepare_eof -> commit / commit_eof
 *        for every good-CRC frame / lone EOF, frame_error for a bad CRC or a decoder ERR after an SOF (the §11
 *        discipline, O-S2.1); a NOW answer: iso15693_tag_schedule(t_eof_rise, now at the decision) (the
 *        engine's pure rule, iso15693_tag_engine.h: t1 after the EOF rise, never moved, late -> dropped) ->
 *        CRC appended -> iso15693_vicc_chips (high or low rate);
 *     -> the reader capture as iso15693_reader_rf.c drives the engine: rx_delay ISO15693_RD_RX_DELAY_NFC from
 *        the end of the actions (a multiple of 32/fc: the capture enable), window
 *        iso15693_rd_window_fit(wait, rx_max, ...) (the WRITE window clamped to the bound [R-2], else
 *        RF_PARAM), WAIT_NONE -> TX only (RF_OK, nothing captured);
 *     -> every answer on the capture axis at its card's t_tx (+ the card's extra_ticks), cut at the window
 *        end; same-instant answers sum their load (collision) -> synth15693_rd_words (reader env words, clk_sys
 *        of the build's ratio, comparator model from rd)
 *     -> iso15693_rx_starts (merge 2/fc) -> iso15693_rx_decode with the binding's status precedence (no word
 *        -> RF_NORESP, more than ISO15693_RD_RX_WORDS words -> RF_OVERFLOW with *rx_len 0, else the decode
 *        status; RF_OK / RF_OVERFLOW set *rx_len).
 * A fresh tag decoder per transfer and card (the engine restarts the env meter and the decoder after every
 * frame, TX and lone EOF); the VCD and the cards share one time scale (reader / tag clock drift is S1's codec
 * domain, test_iso15693_codec). Per transfer it records, per card, the decoder's EOF-rise error, whether it
 * answered (and at which rate), the answer's first chip after the TRUE VCD EOF rise (ticks) and whether the
 * whole answer lay inside the capture window. Ticks: 5 per 1/fc (both ratios). Test-only, pure. */
#ifndef AIR15693_H
#define AIR15693_H

#include <stdbool.h>
#include <stdint.h>

#include "iso15693_codec.h"
#include "iso15693_frame.h"
#include "iso15693_generic.h"
#include "iso15693_vcd.h"
#include "iso15693_vicc.h"
#include "synth15693.h"

#define AIR15693_MAX_CARDS 4u
#define AIR15693_IDLE_STEP 40u   /* ticks between _idle calls while no word is pending */

typedef struct {
    iso15693_card_t card;
    iso15693_vicc_t v;
    uint8_t         mem[ISO15693_GENERIC_MEM];
    uint8_t         present;      /* in the field */
    synth15693_tag_cfg_t tag;     /* VCD -> this card (pause edge jitter, meter seed; drift_ppm must stay 0) */
    int32_t         extra_ticks;  /* added to its answer start (a later comparator / load switch) */
    /* last transfer */
    iso15693_dec_res_t dec;       /* decoder final result (ISO15693_DEC_MORE: none) */
    int32_t         rise_err;     /* decoder t_eof_rise - true EOF rise, ticks */
    uint8_t         answered;     /* an answer went out */
    uint8_t         low;          /* ... at the low data rate */
    uint8_t         late;         /* an answer was due but its t1 had passed at the decision */
    uint32_t        tx_ticks;     /* first chip after the true VCD EOF rise, ticks */
    uint8_t         in_window;    /* the whole answer lay inside the capture window */
    uint8_t         ans[ISO15693_VICC_WIRE_MAX];   /* the answer (wire incl. CRC) */
    uint32_t        ans_len;
    /* totals */
    uint32_t        frames, lone_eofs, answers, crc_err, frame_err;
} air15693_card_t;

typedef struct {
    air15693_card_t   cards[AIR15693_MAX_CARDS];
    uint32_t          ncards;
    synth15693_rd_cfg_t rd;       /* tag -> reader air (comparator mode / polarity, skew, jitter); lead / tail
                                     are set per transfer */
    uint8_t           use256;     /* requests (n > 0) go out in 1-of-256 */
    /* last transfer */
    uint32_t          xfers;
    uint32_t          tx_nfc, delay_nfc, window_nfc;
    uint32_t          words;
    uint32_t          answers;    /* cards that answered */
    uint32_t          early;      /* answers starting before the capture enable (never expected) */
    uint32_t          cut;        /* answers not entirely inside the window */
    rf_status_t       decode;     /* iso15693_rx_decode status (RF_NORESP if not run) */
    uint32_t          last_wait;
    uint32_t          last_n;
    /* totals since air15693_init, over every answer: first chip - true EOF rise - the card's extra_ticks
     * (ticks), and the windows */
    uint32_t          tot_answers, tot_early, tot_cut;
    int32_t           tot_tx_min, tot_tx_max;
    /* delay calls (iso15693_vcd_delay_fn) */
    uint32_t          delays, last_delay_us;
} air15693_t;

/* Defaults: no cards, synth15693_rd_defaults (dense, toggle polarity), 1-of-4 requests. */
void air15693_init(air15693_t *a);

/* Add a generic card (iso15693_generic_card from fid, memory filled with i * 7 + c), present, default tag air
 * (synth15693_tag_defaults, meter seed per card). Returns its index, -1 if full. */
int air15693_add_card(air15693_t *a, const uint8_t fid[8]);

/* Bind an iso15693_vcd_t to this air (xfer, delay, ctx). */
void air15693_bind(air15693_t *a, iso15693_vcd_t *v);

/* iso15693_vcd_xfer_fn / iso15693_vcd_delay_fn (ctx = air15693_t *): statuses as iso15693_reader_rf.c. */
rf_status_t air15693_xfer(void *ctx, const uint8_t *wire, uint32_t n, uint32_t wait, uint8_t *rx, uint32_t rx_max,
                          uint32_t *rx_len);
void air15693_delay(void *ctx, uint32_t us);

#endif /* AIR15693_H */

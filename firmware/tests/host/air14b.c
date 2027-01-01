// SPDX-License-Identifier: MIT
/* Virtual ISO 14443B air (air14b.h). Test-only, pure. Written fresh for rf2040. */
#include <string.h>

#include "air14b.h"
#include "iso14b_cmd.h"
#include "iso14b_reader_rf.h"    /* the binding's pure window / delay rules */
#include "iso14b_tag_engine.h"   /* the engine's pure TR0 / deadline rules */

#define CPF  ((uint32_t)RF_SYS_PER_FC)
#define SPT  ((uint32_t)RF_SYS_PER_TAG_TICK)   /* clk_sys per tag tick */
#define AIR_MAX_XFER_NFC 678000u   /* = RF_ENGINE_MAX_XFER_NFC (rf_engine.h is firmware-only) */
#define MAXQ 16384u
#define MAXTW 32768u
#define MAXRW 65536u
#define CHIPS_MAX ISO14B_PICC_CHIPS_MAX(ISO14B_PICC_TX_MAX + 2u)

static rf_action_t s_act[ISO14B_PCD_ACTIONS_MAX];
static uint8_t s_q[MAXQ];
static uint32_t s_tw[MAXTW];
static iso14b_env_ev_t s_tev[MAXTW];
static uint32_t s_rw[MAXRW];
static iso14b_env_ev_t s_rev[MAXRW];
static uint32_t s_cw[ISO14B_PICC_WORDS_MAX(ISO14B_PICC_TX_MAX + 2u)];
static uint8_t s_ch[AIR14B_MAX_CARDS][CHIPS_MAX];
static uint32_t s_nch[AIR14B_MAX_CARDS];
static uint8_t s_merged[CHIPS_MAX + 64u];

void air14b_init(air14b_t *a)
{
    memset(a, 0, sizeof(*a));
    synth14b_tag_defaults(&a->tag);
    synth14b_rd_defaults(&a->rd);
}

int air14b_add_card(air14b_t *a, const iso14b_card_t *card, uint32_t seed)
{
    if (a->ncards >= AIR14B_MAX_CARDS)
        return -1;
    air14b_card_t *c = &a->cards[a->ncards];
    memset(c, 0, sizeof(*c));
    c->card = *card;
    iso14b_picc_init(&c->picc, &c->card, seed);
    c->present = 1;
    return (int)a->ncards++;
}

uint32_t air14b_seed_for_slot(const iso14b_card_t *card, uint8_t n_exp, uint8_t slot, uint32_t from)
{
    const uint8_t req[3] = { ISO14B_CMD_REQB, 0x00, (uint8_t)(n_exp & 7u) };
    for (uint32_t s = from; s < from + 100000u; s++) {
        iso14b_picc_t p;
        iso14b_picc_init(&p, card, s);
        iso14b_ans_t ans;
        iso14b_picc_prepare(&p, req, 3, &ans);
        const uint32_t r = ans.kind == ISO14B_ANS_ATQB ? 1u : ans.slot;
        if (r == slot)
            return s;
    }
    return 0;
}

/* The EOF (bytes final): CRC_B check, then prepare (CRC stripped); a NONE answer is committed at
 * once (the engine's order). Returns true if an answer is due. */
static bool on_eof(air14b_card_t *c, iso14b_tag_dec_t *d, const uint8_t *buf, iso14b_ans_t *ans)
{
    uint32_t len = 0;
    (void)iso14b_tag_dec_result(d, &len, NULL);
    if (len < 3u || !iso14b_crc_ok(buf, len)) {
        c->rx_st = RF_CRCERR;
        return false;
    }
    c->rx_st = RF_OK;
    iso14b_picc_prepare(&c->picc, buf, len - 2u, ans);
    if (ans->kind == ISO14B_ANS_NONE) {
        iso14b_picc_commit(&c->picc, ans, false);
        return false;
    }
    return true;
}

static bool dec_final(iso14b_dec_res_t r)
{
    return r == ISO14B_DEC_DONE || r == ISO14B_DEC_ERR;
}

/* One card's tag side: decode the PCD frame from the shared env events as the §11 engine does (the
 * edges at their push ticks, _idle every 40 ticks in between), run the PICC. Returns true with chips
 * in s_ch[i] / s_nch[i] and *t_tx (ticks, synth axis) when it answers. */
static bool card_rx(air14b_t *a, uint32_t i, uint32_t nw, uint32_t end_tick, uint32_t true_rise,
                    uint32_t *t_tx)
{
    air14b_card_t *c = &a->cards[i];
    (void)a;
    uint8_t buf[ISO14B_PICC_RX_MAX];
    iso14b_tag_dec_t d;
    iso14b_tag_dec_start(&d, NULL, buf, sizeof buf);
    iso14b_dec_res_t r = ISO14B_DEC_MORE;
    uint32_t now = 0;
    bool have = false;
    iso14b_ans_t ans;
    ans.kind = ISO14B_ANS_NONE;
    for (uint32_t k = 0; k <= nw && !dec_final(r); k++) {
        const iso14b_env_ev_t *e = k < nw ? &s_tev[k] : NULL;
        const uint32_t push = e ? (e->start ? e->t + 2u : e->t - 3u) : end_tick;
        while ((int32_t)(push - (now + 40u)) >= 0 && !dec_final(r)) {
            now += 40u;
            r = iso14b_tag_dec_idle(&d, now);
            if (r == ISO14B_DEC_EOF) {
                if (!on_eof(c, &d, buf, &ans))
                    return false;
                have = true;
            }
        }
        if (dec_final(r) || e == NULL)
            break;
        if ((int32_t)(push - now) > 0)
            now = push;
        r = iso14b_tag_dec_edge(&d, e->start ? e->t : e->t - ISO14B_TAG_ENV_GAP_TICKS, e->start != 0);
        if (r == ISO14B_DEC_EOF) {
            if (!on_eof(c, &d, buf, &ans))
                return false;
            have = true;
        }
    }
    if (r != ISO14B_DEC_DONE) {
        if (r == ISO14B_DEC_ERR)
            c->rx_st = RF_FRAMEERR;
        if (have)
            iso14b_picc_commit(&c->picc, &ans, false);
        return false;
    }
    uint32_t t_rise = 0;
    (void)iso14b_tag_dec_result(&d, NULL, &t_rise);
    c->rise_err = (int32_t)(t_rise - true_rise);
    if (!have)
        return false;
    const uint32_t fwi = (uint32_t)(c->card.proto[2] >> 4);
    const bool atqb = ans.kind == ISO14B_ANS_ATQB;
    if (!iso14b_tag_schedule(t_rise, now, iso14b_tag_deadline_ticks(atqb, fwi), t_tx)) {
        c->late = 1;
        iso14b_picc_commit(&c->picc, &ans, false);
        return false;
    }
    uint8_t out[ISO14B_PICC_TX_MAX + 2u];
    memcpy(out, ans.buf, ans.len);
    iso14b_crc_append(out, ans.len);
    const uint32_t nchips = iso14b_picc_chips(out, ans.len + 2u, NULL, s_cw, sizeof s_cw / sizeof s_cw[0]);
    if (nchips == 0u || nchips > CHIPS_MAX) {
        iso14b_picc_commit(&c->picc, &ans, false);
        return false;
    }
    synth14b_unpack(s_cw, nchips, s_ch[i]);
    s_nch[i] = nchips;
    iso14b_picc_commit(&c->picc, &ans, true);
    c->answered = 1;
    c->tx_ticks = *t_tx - true_rise;
    c->tx_nfc = c->tx_ticks / RF_TAG_TICKS_PER_FC_RATIO;
    return true;
}

rf_status_t air14b_xfer(void *ctx, const uint8_t *wire, uint32_t n, uint32_t wait_nfc, uint8_t *rx,
                        uint32_t rx_max, uint32_t *rx_len)
{
    air14b_t *a = ctx;
    if (rx_len)
        *rx_len = 0;
    a->decode = RF_NORESP;
    if (!a || !wire || !rx_len || (!rx && rx_max) || n == 0u || n > ISO14B_WIRE_MAX)
        return RF_PARAM;
    a->xfers++;
    a->answers = a->early = a->cut = a->words = 0;
    a->last_cmd_len = n;
    a->last_wait = wait_nfc;
    memcpy(a->last_cmd, wire, n);

    /* ---- reader TX + the binding's window ---- */
    const size_t na = iso14b_pcd_encode(wire, n, NULL, s_act, ISO14B_PCD_ACTIONS_MAX);
    if (na == 0u)
        return RF_PARAM;
    const uint32_t nq = synth14b_actions_q(s_act, (uint32_t)na, s_q, MAXQ);
    if (nq == 0u)
        return RF_PARAM;
    a->tx_nfc = nq * ISO14B_PCD_TX_UNIT_NFC;
    a->delay_nfc = ISO14B_RD_DELAY_NFC;
    uint32_t window = iso14b_rd_window_nfc(wait_nfc, rx_max);
    if (!iso14b_rd_clamp_window(a->tx_nfc, a->delay_nfc, AIR_MAX_XFER_NFC, &window))
        return RF_PARAM;
    a->window_nfc = window;
    a->rx_start_nfc = 32u * (a->delay_nfc / 32u);
    const uint32_t cap_nfc = 32u * ((window + 31u) / 32u);

    /* ---- the air to the tags ---- */
    uint32_t end_tick = 0;
    const uint32_t ntw = synth14b_tag_words(&a->tag, s_q, nq, s_tw, MAXTW, NULL, &end_tick);
    if (ntw == 0u)
        return RF_PARAM;
    iso14b_env_acc_t acc;
    iso14b_env_acc_init(&acc, a->tag.m.count_cycles, a->tag.m.off_start, a->tag.m.off_end);
    for (uint32_t k = 0; k < ntw; k++)
        iso14b_env_acc_step(&acc, s_tw[k], &s_tev[k]);
    /* the true EOF rise: the start of the terminator unit (the last Q) */
    const uint32_t true_rise = (uint32_t)synth14b_tag_q_time(&a->tag, nq - 1u);

    uint32_t t_tx[AIR14B_MAX_CARDS];
    uint32_t who[AIR14B_MAX_CARDS], nwho = 0;
    for (uint32_t i = 0; i < a->ncards; i++) {
        air14b_card_t *c = &a->cards[i];
        c->rx_st = RF_NORESP;
        c->rise_err = 0;
        c->answered = c->late = c->in_window = 0;
        c->tx_nfc = c->tx_ticks = 0;
        if (!c->present)
            continue;
        if (card_rx(a, i, ntw, end_tick, true_rise, &t_tx[i]))
            who[nwho++] = i;
    }
    a->answers = nwho;
    if (nwho == 0u || cap_nfc == 0u || rx_max == 0u)
        return RF_NORESP;   /* the capture sees the unmodulated carrier only: no word */

    /* ---- the answers on the capture axis (cycles after the capture enable) ---- */
    /* capture enable = the end of the actions + rx_start = true rise + 32/fc + rx_start */
    const int64_t en_cyc = (int64_t)(ISO14B_RD_TERM_NFC + a->rx_start_nfc) * CPF;
    const int64_t cap_cyc = (int64_t)cap_nfc * CPF;
    int64_t first = INT64_MAX;
    for (uint32_t j = 0; j < nwho; j++) {
        const int64_t s = (int64_t)a->cards[who[j]].tx_ticks * SPT - en_cyc;
        if (s < first)
            first = s;
    }
    if (first < 0) {
        a->early++;
        first = 0;   /* not expected (TR0 >= 1024 / fc > the 896 / fc to the enable): counted */
    }
    /* merge on the chip grid of the earliest answer (same-instant answers align exactly) */
    const int64_t chip_cyc = (int64_t)ISO14B_CHIP_NFC * CPF;
    uint32_t nm = 0;
    memset(s_merged, 0, sizeof s_merged);
    for (uint32_t j = 0; j < nwho; j++) {
        const uint32_t i = who[j];
        const int64_t s = (int64_t)a->cards[i].tx_ticks * SPT - en_cyc;
        const uint32_t off = (uint32_t)((s - first + chip_cyc / 2) / chip_cyc);
        for (uint32_t k = 0; k < s_nch[i] && off + k < sizeof s_merged; k++)
            s_merged[off + k] |= s_ch[i][k];
        if (off + s_nch[i] > nm)
            nm = off + s_nch[i];
        a->cards[i].in_window = s >= 0 && s + (int64_t)s_nch[i] * chip_cyc <= cap_cyc;
        if (!a->cards[i].in_window)
            a->cut++;
    }
    /* one etu of chips inverted: the bit's subcarrier phase flips (a single chip is tolerated) */
    for (uint32_t k = 0; a->corrupt_answer && k < ISO14B_CHIPS_PER_ETU; k++)
        if (a->corrupt_answer + k <= nm)
            s_merged[a->corrupt_answer - 1u + k] ^= 1u;
    /* cut at the window end */
    if (first >= cap_cyc)
        return RF_NORESP;
    const uint32_t fit = (uint32_t)((cap_cyc - first) / chip_cyc);
    const uint32_t nuse = nm < fit ? nm : fit;
    synth14b_rd_cfg_t rd = a->rd;
    rd.lead_cyc = (uint32_t)first;
    const int64_t tail = cap_cyc - first - (int64_t)nuse * chip_cyc;
    rd.tail_cyc = tail > 0 ? (uint32_t)tail : 0u;
    const uint32_t nrw = synth14b_rd_words(&rd, s_merged, nuse, s_rw, MAXRW, NULL, NULL);
    a->words = nrw;
    if (nrw == 0u)
        return RF_NORESP;
    const uint32_t nuse_w = nrw < ISO14B_RD_RX_WORDS ? nrw : ISO14B_RD_RX_WORDS;
    iso14b_env_acc_init(&acc, rd.m.count_cycles, rd.m.off_start, rd.m.off_end);
    for (uint32_t k = 0; k < nuse_w; k++)
        iso14b_env_acc_step(&acc, s_rw[k], &s_rev[k]);
    const iso14b_rx_cfg_t cfg = { RF_SYS_PER_FC, rd.m.gap_cyc, 0, 0 };
    uint32_t len = 0;
    const rf_status_t ds = iso14b_rx_decode(s_rev, nuse_w, &cfg, rx, rx_max, &len, NULL);
    a->decode = ds;
    if (nrw > ISO14B_RD_RX_WORDS)
        return RF_OVERFLOW;
    if (ds == RF_OK || ds == RF_OVERFLOW)
        *rx_len = len;
    return ds;
}

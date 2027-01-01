// SPDX-License-Identifier: MIT
/* Virtual ISO/IEC 15693 air (see air15693.h). Test-only. Written fresh for rf2040 (§0: no donor). */
#include "air15693.h"

#include <string.h>

#include "iso15693_reader_rf.h"   /* the binding's pure rules: rx_delay, window, engine bound */
#include "iso15693_tag_engine.h"  /* the engine's pure rule: t1 schedule */
#include "iso14b_frame.h"         /* CRC (C2) */
#include "rf_env_acc.h"
#include "rf_ratio.h"

#define CPF    ((int64_t)RF_SYS_PER_FC)
#define CPT    ((int64_t)RF_SYS_PER_TAG_TICK)
#define TPF    RF_TAG_TICKS_PER_FC_RATIO
#define ORIGIN 1000u             /* tag env prefix-sum origin (the decoder's first _idle) */
#define MAXW   32768u
#define MAXP   1200u
#define MAXC   (ISO15693_VICC_CHIPS(ISO15693_VICC_WIRE_MAX_LOW, 1) + 64u)

static rf_action_t s_act[2u * ISO15693_WIRE_MAX + 16u > ISO15693_PCD_ACTIONS_MAX ? 2u * ISO15693_WIRE_MAX + 16u
                                                                                  : ISO15693_PCD_ACTIONS_MAX];
static uint32_t s_fl[MAXP], s_wd[MAXP];
static uint32_t s_tw[MAXW], s_et[MAXW];
static uint8_t s_es[MAXW];
static uint32_t s_rw[MAXW];
static uint32_t s_cw[AIR15693_MAX_CARDS][ISO15693_VICC_WORDS_MAX];
static uint8_t s_ch[AIR15693_MAX_CARDS][MAXC];

void air15693_init(air15693_t *a)
{
    memset(a, 0, sizeof *a);
    synth15693_rd_defaults(&a->rd);
    a->tot_tx_min = INT32_MAX;
    a->tot_tx_max = INT32_MIN;
}

int air15693_add_card(air15693_t *a, const uint8_t fid[8])
{
    if (a->ncards >= AIR15693_MAX_CARDS)
        return -1;
    const uint32_t i = a->ncards++;
    air15693_card_t *c = &a->cards[i];
    memset(c, 0, sizeof *c);
    iso15693_generic_card(&c->card, c->mem, fid);
    for (uint32_t k = 0; k < ISO15693_GENERIC_MEM; k++)
        c->mem[k] = (uint8_t)(k * 7u + i);
    (void)iso15693_vicc_init(&c->v, &c->card);
    c->present = 1;
    synth15693_tag_defaults(&c->tag);
    c->tag.m.seed = 0x1234u + 77u * i;
    return (int)i;
}

void air15693_bind(air15693_t *a, iso15693_vcd_t *v)
{
    memset(v, 0, sizeof *v);
    v->xfer = air15693_xfer;
    v->delay = air15693_delay;
    v->ctx = a;
}

void air15693_delay(void *ctx, uint32_t us)
{
    air15693_t *a = ctx;
    a->delays++;
    a->last_delay_us = us;
}

typedef struct {
    iso15693_dec_res_t res;
    rf_status_t st;
    uint32_t len, t_rise, fin_now;
    int eofs;
} tag_out_t;

/* §11 loop order on one card's word stream (see air15693.h) */
static tag_out_t tag_decode(const synth15693_meter_t *m, uint32_t nw, uint32_t end, uint8_t *buf, uint32_t max)
{
    tag_out_t o;
    memset(&o, 0, sizeof o);
    rf_env_acc_t acc;
    rf_env_acc_init(&acc, m->count_cycles, m->off_start, m->off_end);
    acc.sum = ORIGIN;
    for (uint32_t i = 0; i < nw; i++) {
        bool st;
        s_et[i] = rf_env_acc_step(&acc, s_tw[i], &st);
        s_es[i] = st;
    }
    iso15693_tag_dec_t d;
    iso15693_tag_dec_start(&d, NULL, buf, max);
    uint32_t now = ORIGIN;
    iso15693_dec_res_t r = iso15693_tag_dec_idle(&d, now);
    int fin = 0;
#define NOTE(rr) do { iso15693_dec_res_t r_ = (rr); if (r_ == ISO15693_DEC_EOF) o.eofs++; \
        else if (r_ != ISO15693_DEC_MORE) { fin = 1; o.fin_now = now; r = r_; } } while (0)
    NOTE(r);
    for (uint32_t i = 0; i < nw && !fin; i++) {
        /* a word is readable at its push tick: START prefix sum + 2, END - 3 (G_eff after the fall) */
        const uint32_t push = s_es[i] ? s_et[i] + 2u : s_et[i] - 3u;
        while ((int32_t)(push - (now + AIR15693_IDLE_STEP)) >= 0 && !fin) {
            now += AIR15693_IDLE_STEP;
            NOTE(iso15693_tag_dec_idle(&d, now));
        }
        if (fin)
            break;
        if ((int32_t)(push - now) > 0)
            now = push;
        NOTE(iso15693_tag_dec_edge(&d, s_es[i] ? s_et[i] : s_et[i] - m->gap_cyc, s_es[i] != 0));
    }
    while ((int32_t)(end + ORIGIN + 20000u - now) > 0 && !fin) {
        now += AIR15693_IDLE_STEP;
        NOTE(iso15693_tag_dec_idle(&d, now));
    }
#undef NOTE
    o.res = fin ? r : ISO15693_DEC_MORE;
    o.st = iso15693_tag_dec_result(&d, &o.len, &o.t_rise, NULL);
    return o;
}

rf_status_t air15693_xfer(void *ctx, const uint8_t *wire, uint32_t n, uint32_t wait, uint8_t *rx, uint32_t rx_max,
                          uint32_t *rx_len)
{
    air15693_t *a = ctx;
    if (rx_len != NULL)
        *rx_len = 0;
    a->xfers++;
    a->answers = a->early = a->cut = a->words = 0;
    a->decode = RF_NORESP;
    a->last_wait = wait;
    a->last_n = n;
    const bool tx_only = wait == ISO15693_WAIT_NONE;
    /* the binding's argument rules */
    if (rx_len == NULL || wait > ISO15693_WAIT_NONE || n > ISO15693_WIRE_MAX || (n != 0u && wire == NULL) ||
        (!tx_only && rx == NULL))
        return RF_PARAM;

    /* ---- VCD TX ---- */
    size_t na;
    if (n == 0u)
        na = iso15693_pcd_encode_eof(NULL, s_act, sizeof s_act / sizeof s_act[0]);
    else if (a->use256)
        na = iso15693_pcd_encode256(wire, n, s_act, sizeof s_act / sizeof s_act[0]);
    else
        na = iso15693_pcd_encode(wire, n, NULL, s_act, ISO15693_PCD_ACTIONS_MAX);
    if (na == 0u)
        return RF_PARAM;
    uint32_t total = 0;
    const uint32_t np = synth15693_actions_pauses(s_act, (uint32_t)na, s_fl, s_wd, MAXP, &total);
    if (np == 0u)
        return RF_PARAM;
    const uint32_t delay = tx_only ? 0u : ISO15693_RD_RX_DELAY_NFC;
    uint32_t window = 0u;
    const bool fits = tx_only || iso15693_rd_window_fit(wait, rx_max, total, delay, &window);   /* [R-2] */
    a->tx_nfc = total;
    a->delay_nfc = delay;
    a->window_nfc = window;
    if (!fits)
        return RF_PARAM;
    for (uint32_t i = 0; i < np; i++) {
        s_fl[i] *= TPF;
        s_wd[i] *= TPF;
    }
    const int64_t rise_off = (int64_t)s_fl[np - 1u] + s_wd[np - 1u];   /* true EOF rise, VCD ticks */
    const int64_t cap_en = (int64_t)(total + delay) * TPF;              /* capture enable, VCD ticks */
    const int64_t cap_end_cyc = (int64_t)window * CPF;                  /* window end after cap_en, cycles */

    /* ---- every card in the field ---- */
    synth15693_src_t src[AIR15693_MAX_CARDS];
    uint32_t ns = 0;
    int64_t t_max = 0;
    for (uint32_t ci = 0; ci < a->ncards; ci++) {
        air15693_card_t *c = &a->cards[ci];
        c->dec = ISO15693_DEC_MORE;
        c->answered = c->low = c->late = c->in_window = 0;
        c->rise_err = 0;
        c->tx_ticks = 0;
        c->ans_len = 0;
        if (!c->present)
            continue;
        uint32_t end = 0;
        const uint32_t nw = synth15693_tag_words(&c->tag, s_fl, s_wd, np, total * TPF, s_tw, MAXW, NULL, &end);
        if (nw == 0u)
            continue;
        uint8_t in[ISO15693_VICC_RX_MAX];
        const tag_out_t o = tag_decode(&c->tag.m, nw, end, in, sizeof in);
        c->dec = o.res;
        iso15693_ans_t ans;
        ans.kind = ISO15693_ANS_NONE;
        if (o.res == ISO15693_DEC_DONE) {
            c->frames++;
            if (o.len < 3u || !iso14b_crc_ok(in, o.len)) {
                c->crc_err++;
                iso15693_vicc_frame_error(&c->v);
                continue;
            }
            iso15693_vicc_prepare(&c->v, in, o.len - 2u, &ans);
        } else if (o.res == ISO15693_DEC_LONE_EOF) {
            c->lone_eofs++;
            iso15693_vicc_prepare_eof(&c->v, &ans);
        } else {
            if (o.res == ISO15693_DEC_ERR) {
                c->frame_err++;
                iso15693_vicc_frame_error(&c->v);
            }
            continue;
        }
        c->rise_err = (int32_t)((int64_t)(o.t_rise - ORIGIN) - (synth15693_tag_time(&c->tag, (uint32_t)rise_off)));
        bool sent = false;
        uint32_t t_tx = 0;
        if (ans.kind == ISO15693_ANS_NOW) {
            if (iso15693_tag_schedule(o.t_rise, o.fin_now, &t_tx)) {
                const uint32_t al = ans.len;
                iso14b_crc_append(ans.buf, al);
                const uint32_t nc =
                    iso15693_vicc_chips(ans.buf, al + 2u, ans.low_rate != 0u, s_cw[ci], ISO15693_VICC_WORDS_MAX);
                if (nc != 0u) {
                    sent = true;
                    c->answered = 1;
                    c->low = ans.low_rate;
                    c->answers++;
                    memcpy(c->ans, ans.buf, al + 2u);
                    c->ans_len = al + 2u;
                    a->answers++;
                    synth15693_unpack(s_cw[ci], nc, s_ch[ci]);
                    /* first chip on the VCD axis (ticks from the action start) */
                    const int64_t tx_vcd = (int64_t)(t_tx - ORIGIN) - (int64_t)c->tag.start_tick + c->extra_ticks;
                    c->tx_ticks = (uint32_t)(tx_vcd - rise_off);
                    const int32_t rel = (int32_t)(tx_vcd - rise_off) - c->extra_ticks;
                    a->tot_answers++;
                    if (rel < a->tot_tx_min)
                        a->tot_tx_min = rel;
                    if (rel > a->tot_tx_max)
                        a->tot_tx_max = rel;
                    if (!tx_only) {
                        int64_t off = (tx_vcd - cap_en) * CPT;
                        uint32_t k0 = 0;
                        if (off < 0) {
                            a->early++;
                            a->tot_early++;
                            k0 = (uint32_t)((-off + (int64_t)ISO15693_VICC_CHIP_NFC * CPF - 1) /
                                            ((int64_t)ISO15693_VICC_CHIP_NFC * CPF));
                            off += (int64_t)k0 * ISO15693_VICC_CHIP_NFC * CPF;
                        }
                        uint32_t k1 = nc;
                        while (k1 > k0 && synth15693_rd_chip_time(&a->rd, (int32_t)off, k1 - k0) > cap_end_cyc)
                            k1--;
                        c->in_window = k0 == 0u && k1 == nc;
                        if (!c->in_window) {
                            a->cut++;
                            if (!ans.low_rate)
                                a->tot_cut++;
                        }
                        if (k1 > k0) {
                            src[ns].chips = s_ch[ci] + k0;
                            src[ns].nchips = k1 - k0;
                            src[ns].offset_cyc = (int32_t)off;
                            const int64_t e = synth15693_rd_chip_time(&a->rd, (int32_t)off, k1 - k0);
                            if (e > t_max)
                                t_max = e;
                            ns++;
                        }
                    }
                }
            } else {
                c->late = 1;
            }
        }
        if (o.res == ISO15693_DEC_DONE)
            iso15693_vicc_commit(&c->v, in, o.len - 2u, &ans, sent);
        else
            iso15693_vicc_commit_eof(&c->v, &ans, sent);
    }
    if (tx_only)
        return RF_OK;   /* the binding: TX only, nothing captured */

    /* ---- reader capture ---- */
    synth15693_rd_cfg_t rs = a->rd;
    rs.lead_cyc = 0;
    rs.noise_n = 0;
    rs.tail_cyc = cap_end_cyc > t_max ? (uint32_t)(cap_end_cyc - t_max) : 0u;
    uint32_t rw = 0;
    if (ns > 0u)
        rw = synth15693_rd_words(&rs, src, ns, s_rw, MAXW, NULL, NULL);
    a->words = rw;
    if (rw == 0u)
        return RF_NORESP;
    if (rw > ISO15693_RD_RX_WORDS)
        return RF_OVERFLOW;
    const uint32_t nst = iso15693_rx_starts(s_rw, rw, rs.m.count_cycles, rs.m.off_start, rs.m.off_end,
                                            RF_CYC_PER_NFC(2u));
    const iso15693_rx_cfg_t rc = { (uint32_t)RF_SYS_PER_FC, 0, 0 };
    iso15693_rx_info_t info;
    uint32_t len = 0;
    const rf_status_t ds = iso15693_rx_decode(s_rw, nst, &rc, rx, rx_max, &len, &info);
    a->decode = ds;
    if (ds == RF_OK || ds == RF_OVERFLOW)
        *rx_len = len;
    return ds;
}

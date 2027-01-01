// SPDX-License-Identifier: MIT
/* Virtual FeliCa air (airfelica.h). Test-only, pure. Written fresh for rf2040. */
#include <string.h>

#include "airfelica.h"
#include "felica_tag_engine.h"   /* felica_tag_poll_tick / felica_tag_turn_tick (pure inlines) */

#define CPF  ((uint32_t)RF_SYS_PER_FC)
#define SPT  ((uint32_t)RF_SYS_PER_TAG_TICK)         /* clk_sys per tag tick */
#define HC   (FELICA_HALF_NFC * CPF)                  /* one half in capture cycles */
#define MAXW 16384u
#define AIR_MAX_XFER_NFC 678000u   /* = RF_ENGINE_MAX_XFER_NFC (rf_engine.h is firmware-only) */

static rf_action_t s_act[FELICA_PCD_ACTIONS_MAX];
static uint8_t s_pcd_h[2u * 8u * (FELICA_WIRE_MAX + 8u)];
static uint32_t s_edge[4096], s_pw[4096], s_q[4096];
static uint32_t s_words[MAXW];
static felica_env_ev_t s_ev[MAXW];
static uint8_t s_cmd[FELICA_PKT_MAX];
static uint8_t s_resp[FELICA_RESP_MAX];
static uint32_t s_hw[FELICA_PICC_WORDS_MAX];
static uint8_t s_th[AIRFELICA_MAX_CARDS][FELICA_PICC_HALVES_MAX];
static uint8_t s_merged[AIRFELICA_MAX_CARDS][FELICA_PICC_HALVES_MAX + 64u];

void airfelica_init(airfelica_t *a)
{
    memset(a, 0, sizeof(*a));
    synthfelica_env_defaults(&a->env);
    a->pcd.start_tick = 1000u;
    a->pcd.jitter = 0;
    a->pcd.drift_ppm = 0;
    a->pcd.seed = 7u;
    a->proc_ticks = 2000u;
    a->corrupt_slot = -1;
}

int airfelica_add_card(airfelica_t *a, const uint8_t idm[8], uint8_t slot)
{
    if (a->ncards >= AIRFELICA_MAX_CARDS)
        return -1;
    airfelica_card_t *c = &a->cards[a->ncards];
    memset(c, 0, sizeof(*c));
    felica_defaults(&c->card, idm);   /* IDm = idm with the top nibble cleared (system index 0) */
    c->card.flags &= (uint8_t)~FELICA_IMG_PROTECT;
    c->slot = slot;
    c->present = 1;
    return (int)a->ncards++;
}

/* One tag decoder run over the edge list (the engine's loop: step per edge, idle at the end, the
 * first completed frame). */
static rf_status_t tag_decode(const uint32_t *t, uint32_t n, uint32_t *len, uint32_t *t_end)
{
    felica_tag_dec_t d;
    felica_tag_dec_start(&d, NULL, s_cmd, sizeof s_cmd);
    felica_dec_res_t r = FELICA_DEC_MORE;
    for (uint32_t i = 0; i < n && r == FELICA_DEC_MORE; i++) {
        r = felica_tag_dec_step(&d, t[i]);
    }
    if (r == FELICA_DEC_MORE && n > 0u)
        r = felica_tag_dec_idle(&d, t[n - 1u] + 20u * FELICA_BIT_TICKS);
    if (r == FELICA_DEC_MORE)
        return RF_NORESP;
    return felica_tag_dec_result(&d, len, t_end);
}

typedef struct {
    uint32_t start, nh;      /* capture cycles, halves */
    const uint8_t *h;
    uint32_t slot;
} burst_t;

static uint8_t half_at(const burst_t *b, uint32_t t)
{
    if (t < b->start)
        return 0;
    const uint32_t k = (t - b->start) / HC;
    return k < b->nh ? b->h[k] : 0u;
}

rf_status_t airfelica_xfer(void *ctx, const felica_pcd_req_t *rq, felica_pcd_resp_t *resp,
                           uint32_t max, uint32_t *n)
{
    airfelica_t *a = ctx;
    if (n)
        *n = 0;
    if (!a || !rq || !rq->pkt || !n || (!resp && max))
        return RF_PARAM;
    a->xfers++;
    a->words = a->events = a->frames = 0;
    a->early = 0;
    a->last_cmd_len = rq->pkt[0];
    memcpy(a->last_cmd, rq->pkt, rq->pkt[0]);

    /* ---- reader TX ---- */
    const size_t na = felica_pcd_encode(rq->pkt, FELICA_PREAMBLE_BYTES, s_act, FELICA_PCD_ACTIONS_MAX);
    if (na == 0u)
        return RF_PARAM;
    const uint32_t nh = synthfelica_actions_halves(s_act, (uint32_t)na, s_pcd_h, sizeof s_pcd_h);
    if (nh < 2u || s_pcd_h[nh - 1u] != 1u)
        return RF_PARAM;
    const uint32_t tx_nfc = nh * FELICA_HALF_NFC;

    /* ---- engine capture model (felica_reader_rf.c) ---- */
    const uint32_t delay = rq->rx_open_nfc > FELICA_HALF_NFC ? rq->rx_open_nfc - FELICA_HALF_NFC : 0u;
    if (tx_nfc + delay > AIR_MAX_XFER_NFC)
        return RF_PARAM;
    uint32_t window = rq->rx_window_nfc;
    if (window > AIR_MAX_XFER_NFC - tx_nfc - delay)
        window = AIR_MAX_XFER_NFC - tx_nfc - delay;
    a->window_nfc = window;
    const uint32_t rx_start = 32u * (delay / 32u);
    a->t0_nfc = rx_start + FELICA_HALF_NFC;                       /* command end -> enable */
    const uint32_t cap_cyc = 32u * ((window + 31u) / 32u) * CPF;

    /* ---- reader -> tag ---- */
    const uint32_t ne_tag = synthfelica_pcd_edges(&a->pcd, s_pcd_h, nh, s_edge, 4096u);
    synthfelica_pause_words(s_edge, ne_tag, s_pw, s_q);
    const uint32_t end_true = a->pcd.start_tick + (nh - 1u) * FELICA_HALF_TICKS;   /* drift 0 */
    uint32_t clen = 0, t_end = 0;
    const rf_status_t rs = tag_decode(s_q, ne_tag, &clen, &t_end);
    const uint8_t tsn = felica_poll_tsn(s_cmd);
    const bool poll = rs == RF_OK && s_cmd[1] == 0x00u;

    /* ---- cards ---- */
    burst_t b[AIRFELICA_MAX_CARDS];
    uint32_t nb = 0;
    for (uint32_t i = 0; i < a->ncards; i++) {
        airfelica_card_t *c = &a->cards[i];
        c->rx_st = rs;
        c->answered = 0;
        c->tend_err = (int32_t)(t_end - end_true);
        if (!c->present || rs != RF_OK)
            continue;
        felica_init(&c->card);
        const uint8_t rl = felica_process(s_cmd, s_resp, &c->sess);
        (void)felica_take_events();
        if (rl == 0u)
            continue;
        c->answered = 1;
        const uint32_t slot = poll ? (uint32_t)c->slot % ((uint32_t)tsn + 1u) : 0u;
        c->tx_tick = poll ? felica_tag_poll_tick(t_end, slot) : felica_tag_turn_tick(t_end, t_end + a->proc_ticks);
        const uint32_t nhw = felica_picc_halves(s_resp, FELICA_PICC_PREAMBLE_BITS, s_hw, FELICA_PICC_WORDS_MAX);
        if (nhw == 0u)
            continue;
        synthfelica_unpack(s_hw, nhw, s_th[i]);
        if (poll && (int)slot == a->corrupt_slot) {
            const uint32_t k = 2u * (FELICA_PICC_PREAMBLE_BITS + 16u + 8u * 3u + 2u);  /* a bit of byte 3 */
            const uint8_t x = s_th[i][k];
            s_th[i][k] = s_th[i][k + 1u];
            s_th[i][k + 1u] = x;                  /* still valid Manchester: a CRC error */
        }
        const int64_t start = (int64_t)(c->tx_tick - end_true) * SPT - (int64_t)a->t0_nfc * CPF;
        if (start < 0) {
            a->early++;
            continue;
        }
        b[nb].start = (uint32_t)start;
        b[nb].nh = nhw;
        b[nb].h = s_th[i];
        b[nb].slot = slot;
        nb++;
    }

    /* ---- the air: sort, merge overlapping answers (OR of load-on), clip to the capture ---- */
    for (uint32_t i = 1; i < nb; i++)
        for (uint32_t j = i; j > 0 && b[j].start < b[j - 1].start; j--) {
            burst_t t = b[j];
            b[j] = b[j - 1];
            b[j - 1] = t;
        }
    synthfelica_burst_t sb[AIRFELICA_MAX_CARDS];
    uint32_t ns = 0;
    for (uint32_t i = 0; i < nb;) {
        uint32_t j = i + 1, end = b[i].start + b[i].nh * HC;
        while (j < nb && b[j].start < end) {
            const uint32_t e2 = b[j].start + b[j].nh * HC;
            if (e2 > end)
                end = e2;
            j++;
        }
        uint32_t nhm = (end - b[i].start + HC - 1u) / HC;
        if (nhm > FELICA_PICC_HALVES_MAX + 64u)
            nhm = FELICA_PICC_HALVES_MAX + 64u;
        for (uint32_t k = 0; k < nhm; k++) {
            const uint32_t t = b[i].start + k * HC + HC / 2u;
            uint8_t on = 0;
            for (uint32_t m = i; m < j; m++)
                on |= half_at(&b[m], t);
            s_merged[ns][k] = on;
        }
        if (b[i].start < cap_cyc) {
            uint32_t fit = (cap_cyc - b[i].start) / HC;
            sb[ns].start_cyc = b[i].start;
            sb[ns].halves = s_merged[ns];
            sb[ns].nhalves = nhm < fit ? nhm : fit;
            if (sb[ns].nhalves)
                ns++;
        }
        i = j;
    }

    /* ---- reader RX: env meter words -> events -> frames ---- */
    uint32_t endc = 0;
    const uint32_t nw = synthfelica_env_words(&a->env, sb, ns, s_words, MAXW, &endc, NULL);
    a->words = nw;
    if (nw == 0u)
        return RF_NORESP;
    const felica_env_cfg_t cfg = {
        .count_cycles = a->env.count_cycles,
        .off_start = a->env.off_start,
        .off_end = a->env.off_end,
        .gap_cyc = a->env.gap_cyc,
        .cycles_per_fc = CPF,
        .min_preamble_bits = FELICA_RX_MIN_PREAMBLE_BITS,
    };
    const uint32_t ne = felica_env_events(s_words, nw, &cfg, s_ev, MAXW);
    a->events = ne;
    const uint32_t k = felica_pcd_frames(s_ev, ne, &cfg, a->t0_nfc, rq->polling, resp, max, &a->first_nfc);
    a->frames = k;
    *n = k;
    return k ? RF_OK : RF_NORESP;
}

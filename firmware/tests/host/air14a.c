// SPDX-License-Identifier: MIT
/* Virtual air for ISO/IEC 14443 Type A (see air14a.h). Test-only.
 * Clean-room: written from ISO/IEC 14443-2/-3 (public) and the contracts
 * of the pure firmware modules it drives. */
#include "air14a.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "rx_decode.h"
#include "synth14a.h"
#include "synth14a_tag.h"

#define MAX_PAUSES   (2u * (ISO14A_MAX_FRAME_BITS + 4u))   /* splits double them */
#define MAX_ACTIONS  (2u * (ISO14A_MAX_FRAME_BITS + 3u) + 1u)
#define MAX_HALVES   (2u * (ISO14A_PICC_RESP_MAX_BITS + 2u))
#define TAG_BITS_B   ((ISO14A_MAX_FRAME_BITS + 7u) / 8u)
#define ENGINE_MAX_XFER_NFC 678000u  /* RF_ENGINE_MAX_XFER_NFC (rf_engine.h) */
#define RX_UNIT_NFC  32u          /* RF_ENGINE_RX_UNIT_NFC: capture delay/length grid */
#define BIT_NFC      128.0
#define HALF_NFC     64.0

typedef struct {
    int      tag;
    uint32_t pw_kind;     /* RF_TAG_PW_* of the answer's FDT reference */
    double   start;       /* reader time of the first subcarrier half */
    double   halfbit;     /* half-bit duration on the reader clock */
    double   last_pause;  /* reader time of the tag's last_pause_tick (decoder) */
    double   en_lat;      /* TX-enable latency (in start, excluded from the FDT check) */
    uint32_t nbits;
    uint32_t nhalves;
    uint32_t n;           /* FDT n used */
    bool     fixed;
    uint8_t  bits[TAG_BITS_B];
    uint8_t  halves[MAX_HALVES];
} answer_t;

typedef struct {
    uint32_t t;
    int      src;          /* tag index, -1 = noise */
} edge_t;

/* ISO/IEC 14443-3 FDT (PCD->PICC), written out independently of
 * iso14a_fdt_nfc so the oracle does not share the code under test */
static double iso_fdt(uint32_t n, bool last_bit_one)
{
    return 128.0 * (double)n + (last_bit_one ? 84.0 : 20.0);
}

static uint32_t urand(air14a_t *a, uint32_t n)
{
    return n ? synth14a_rand(&a->rng) % n : 0u;
}

static uint32_t getbit(const uint8_t *b, uint32_t i)
{
    return ((uint32_t)b[i >> 3] >> (i & 7u)) & 1u;
}

static double tag_rate(const air14a_tag_t *t)   /* tag ticks per reader 1/fc */
{
    return (double)RF_TAG_TICKS_PER_FC * (1.0 + (double)t->drift_ppm * 1e-6);
}

/* reader time -> tag tick (mod 2^32) */
static uint32_t tag_tick(const air14a_tag_t *t, double time)
{
    double el = (time - t->t_en) * tag_rate(t);
    return t->tb_origin + (uint32_t)(uint64_t)llround(el);
}

/* tag tick -> reader time (inverse of tag_tick, elapsed < 2^32 ticks) */
static double tag_time(const air14a_tag_t *t, uint32_t tick)
{
    return t->t_en + (double)(uint32_t)(tick - t->tb_origin) / tag_rate(t);
}

void air14a_init(air14a_t *a, const air14a_cfg_t *cfg)
{
    memset(a, 0, sizeof *a);
    if (cfg)
        a->cfg = *cfg;
    if (a->cfg.gap_min_nfc == 0)
        a->cfg.gap_min_nfc = 1172u;
    a->rng = a->cfg.seed ? a->cfg.seed : 0x2545F491u;
    a->rng_end = (a->rng ^ 0x5EEDE7D5u) | 1u;
    a->rng_en = (a->rng ^ 0x7E1A7E1Au) | 1u;
}

air14a_tag_t *air14a_add_tag(air14a_t *a, const iso14a_picc_cfg_t *cfg, int32_t drift_ppm,
                             uint32_t tb_origin)
{
    if (!a || !cfg || a->ntags >= AIR14A_MAX_TAGS)
        return NULL;
    air14a_tag_t *t = &a->tags[a->ntags];
    memset(t, 0, sizeof *t);
    if (!iso14a_picc_init(&t->picc, cfg))
        return NULL;
    t->drift_ppm = drift_ppm;
    t->present = true;
    t->t_en = a->now;
    t->tb_origin = tb_origin;
    t->q = tb_origin;
    t->tb = tb_origin;
    t->last_frame = a->now;
    a->ntags++;
    return t;
}

void air14a_field_reset(air14a_t *a)
{
    for (uint32_t k = 0; k < a->ntags; k++)
        iso14a_picc_reset(&a->tags[k].picc);
}

/* Tag engine idle rule: after RF_TAG_IDLE_RESET_MS without a frame the PICC
 * is reset and the session (pause meter + time base) restarted. */
static void idle_check(air14a_t *a, air14a_tag_t *t, double time)
{
    if (time - t->last_frame >= (double)AIR14A_IDLE_RESET_NFC) {
        iso14a_picc_reset(&t->picc);
        t->last_frame = time;
        t->t_en = time;
        t->tb_origin = synth14a_rand(&a->rng);
        t->q = t->tb_origin;
        t->tb = t->tb_origin;
    }
}

void air14a_idle(air14a_t *a, uint32_t nfc)
{
    a->now += (double)nfc;
    for (uint32_t k = 0; k < a->ntags; k++)
        idle_check(a, &a->tags[k], a->now);
}

/* uniform in [0, 1) from the pause-end stream */
static double end_u01(air14a_t *a)
{
    return (double)(synth14a_rand(&a->rng_end) >> 8) / 16777216.0;
}

static uint32_t end_urand(air14a_t *a, uint32_t n)
{
    return n ? synth14a_rand(&a->rng_end) % n : 0u;
}

/* Modelled rf_tag_rx_pause_end() result for a pause whose true end is
 * reader time `end`: absolute tag tick (see air14a.h). */
static uint32_t end_measure(air14a_t *a, const air14a_tag_t *t, double end)
{
    const double lmin = AIR14A_END_LAT_MIN_TICKS;   /* clk_sys -> ticks */
    const double lmax = AIR14A_END_LAT_MAX_TICKS;
    const double el = (end - t->t_en) * tag_rate(t) + lmin + (lmax - lmin) * end_u01(a);
    int32_t j = 0;
    if (a->cfg.end_jitter)
        j = (int32_t)end_urand(a, 2u * a->cfg.end_jitter + 1u) - (int32_t)a->cfg.end_jitter;
    return t->tb_origin + (uint32_t)(uint64_t)(int64_t)floor(el) + (uint32_t)j;
}

/* One tag hears the PCD frame (S = reader time of the SOF pause start).
 * Returns true and fills *ans when the tag answers. */
static bool tag_hear(air14a_t *a, int k, const iso14a_pcd_tx_t *tx, double S, bool lb,
                     answer_t *ans)
{
    air14a_tag_t *t = &a->tags[k];
    static uint32_t ticks[MAX_PAUSES], rel[MAX_PAUSES], words[MAX_PAUSES], qrel[MAX_PAUSES],
        T[MAX_PAUSES], prim[MAX_PAUSES], E[MAX_PAUSES];
    static double nom[MAX_PAUSES];
    static bool E_ok[MAX_PAUSES];
    static rf_action_t act[2u * (ISO14A_MAX_FRAME_BITS + 3u) + 1u];

    idle_check(a, t, S);
    t->last_frame = S;

    synth14a_tag_cfg_t sc = {
        .start_tick = tag_tick(t, S),
        .jitter = a->cfg.pause_jitter,
        .drift_ppm = t->drift_ppm,
        .split_pm = a->cfg.split_pm,
        .seed = synth14a_rand(&a->rng),
        .split_late = a->cfg.split_late,
    };
    uint32_t n = synth14a_tag_pauses(&sc, tx->bits, tx->nbits, ticks, MAX_PAUSES);
    if (n == 0) {
        a->st.model_errors++;
        return false;
    }
    /* pause ends: nominal starts on the reader clock (+ pause_nfc), primary
     * reports = the split_pm = 0 run of the same seed (synth14a_tag.h) */
    synth14a_tag_cfg_t sc0 = sc;
    sc0.split_pm = 0;
    const uint32_t n0 = synth14a_tag_pauses(&sc0, tx->bits, tx->nbits, prim, MAX_PAUSES);
    uint32_t nn = 0;
    {
        size_t na = iso14a_miller_encode(tx->bits, tx->nbits, act, sizeof act / sizeof act[0], NULL);
        uint64_t pos = 0;
        for (size_t i = 0; i < na; i++) {
            if (act[i].level == 0 && nn < MAX_PAUSES)
                nom[nn++] = S + (double)ISO14A_TICK_FC * (double)pos;
            pos += act[i].ticks;
        }
    }
    if (n0 == 0 || nn != n0) {
        a->st.model_errors++;
        return false;
    }
    {
        const double pw = a->cfg.pause_nfc > 0.0 ? a->cfg.pause_nfc : 32.0;
        uint32_t j = 0;
        bool first_saw_rise = false;   /* first report of this split pause probed to the rise */
        for (uint32_t i = 0; i < n; i++) {
            const bool primary = j < n0 && ticks[i] == prim[j];
            if (primary)
                j++;
            const double end = nom[j - 1u] + pw;
            const bool split_next = primary && i + 1u < n && !(j < n0 && ticks[i + 1u] == prim[j]);
            E_ok[i] = true;
            if (split_next) {
                /* first report of a split pause: stale spike end (probe
                 * fault model, voided by the re-report) / final rise (the
                 * qualified probe rejected the spike) / nothing */
                const uint32_t r = end_urand(a, 3u);
                first_saw_rise = r == 1u;
                if (r == 0u) {
                    E[i] = ticks[i + 1u] - 4u;
                    const uint32_t wst = E[i] - ticks[i];
                    a->st.stale_ends++;
                    if (rf_tag_pw_plausible(wst))
                        a->st.stale_plausible++;
                } else if (r == 1u)
                    E[i] = end_measure(a, t, end);
                else
                    E_ok[i] = false;
            } else if (!primary && first_saw_rise) {
                E_ok[i] = false;   /* the pin is already high at the re-report's probe */
            } else {
                E[i] = end_measure(a, t, end);
            }
            if (E_ok[i] && a->cfg.end_fail_pm && end_urand(a, 1000u) < a->cfg.end_fail_pm) {
                if (end_urand(a, 2u))
                    E_ok[i] = false;                            /* CPU late / timeout */
                else
                    E[i] = end_measure(a, t, end + 128.0);     /* saw the next pause */
            }
        }
    }
    /* continuous time base: words relative to the previous quantised event */
    for (uint32_t i = 0; i < n; i++)
        rel[i] = ticks[i] - t->q;
    synth14a_tag_words(rel, n, words, qrel);
    /* firmware tag engine: T_k = sum of rf_tag_interval_ticks(word), mod 2^32 */
    for (uint32_t i = 0; i < n; i++) {
        t->tb += rf_tag_interval_ticks(words[i]);
        T[i] = t->tb;
        if (T[i] != t->q + qrel[i])
            a->st.model_errors++;
    }
    t->q = t->tb;

    /* frame segmentation like the engine: >= 288/fc of silence ends a frame */
    const uint32_t eof_ticks = RF_TAG14A_EOF_SILENCE_NFC * RF_TAG_TICKS_PER_FC;
    uint32_t s0 = 0;
    bool answered = false;
    a->last.tag_status[k] = RF_NORESP;
    while (s0 < n) {
        uint32_t s1 = s0 + 1;
        while (s1 < n && T[s1] - T[s1 - 1] < eof_ticks)
            s1++;
        if (s0 != 0 || s1 != n)
            a->st.tag_segments++;

        uint8_t dbits[TAG_BITS_B];
        memset(dbits, 0, sizeof dbits);
        rf_tag14a_info_t info;
        memset(&info, 0, sizeof info);
        rf_tag14a_cfg_t tc = {0, 0, 0, 0};   /* firmware defaults (tag_engine.c s_cfg) */
        rf_status_t ds;
        if (s1 - s0 > RF_TAG_MAX_PAUSES) {
            ds = RF_OVERFLOW;                 /* engine drops the frame */
        } else {
            ds = rf_tag14a_decode(&T[s0], s1 - s0, &tc, dbits, ISO14A_MAX_FRAME_BITS, &info);
            if (ds == RF_NORESP) {            /* engine: lone pause / SOF only, not a frame */
                a->last.tag_status[k] = ds;
                s0 = s1;
                continue;
            }
        }
        t->frames++;
        a->st.tag_frames++;
        a->last.tag_status[k] = ds;
        if (ds != RF_OK) {
            t->rx_errors++;
            a->st.tag_rx_err++;
        } else {
            bool same = info.nbits == tx->nbits && info.last_bit_one == lb;
            for (uint32_t i = 0; same && i < tx->nbits; i++)
                same = getbit(dbits, i) == getbit(tx->bits, i);
            if (!same)
                a->st.tag_rx_mismatch++;
        }

        iso14a_picc_resp_t resp;
        iso14a_picc_rx(&t->picc, dbits, ds == RF_OK ? info.nbits : 0u, ds, &resp);
        answered = false;
        if (resp.nbits != 0) {
            /* schedule exactly like tag_engine.c: "now" = silence detected
             * (T_last + 288/fc + push latency) + processing time, then the
             * engine's own rf_tag14a_answer_tick() (rf_tag_engine.h) */
            uint32_t proc_ticks, proc;   /* ticks; 1/fc (rounded up) */
            if (resp.fixed_n) {
                const uint32_t cyc = a->cfg.fixed_cyc ? a->cfg.fixed_cyc : AIR14A_FIXED_N_CYC;
                proc_ticks = RF_TICKS_CEIL_OF_CYC(cyc);
                proc = RF_NFC_CEIL_OF_CYC(cyc);
            } else {
                proc = t->proc_nfc + urand(a, a->cfg.proc_rand_nfc + 1u);
                proc_ticks = proc * RF_TAG_TICKS_PER_FC;
            }
            const uint32_t now = T[s1 - 1] + eof_ticks + RF_TAG_PUSH_LATENCY_TICKS + proc_ticks;
            /* the engine's pause-width tracker over this frame's reports */
            rf_tag_pw_t pw;
            rf_tag_pw_reset(&pw);
            for (uint32_t i = s0; i < s1; i++) {
                rf_tag_pw_pause(&pw, T[i], RF_TAG14A_MERGE_NFC * RF_TAG_TICKS_PER_FC);
                if (E_ok[i])
                    rf_tag_pw_end(&pw, E[i]);
            }
            uint32_t wkind = 0;
            const uint32_t width = rf_tag_pw_width(&pw, info.last_pause_tick, &wkind);
            uint32_t ttx = 0, nn = 0;
            if (proc > AIR14A_NOW_VALID_NFC ||
                !rf_tag14a_answer_tick(info.last_pause_tick, width, info.last_bit_one, resp.fdt_n,
                                       resp.fixed_n, now, RF_TAG_TX_LEAD_TICKS, &ttx, &nn)) {
                t->late++;
                a->st.late++;
                s0 = s1;
                continue;
            }
            ans->tag = k;
            ans->pw_kind = wkind;
            /* TX-enable latency, clk_sys of the tag's CPU -> reader 1/fc */
            ans->en_lat = ((double)AIR14A_TX_EN_LAT_MIN_CYC +
                           (double)(synth14a_rand(&a->rng_en) %
                                     (AIR14A_TX_EN_LAT_MAX_CYC - AIR14A_TX_EN_LAT_MIN_CYC + 1u))) /
                          ((double)AIR14A_CYCLES_PER_FC * (1.0 + (double)t->drift_ppm * 1e-6));
            ans->start = tag_time(t, ttx) + t->skew_nfc + ans->en_lat;
            ans->last_pause = tag_time(t, info.last_pause_tick);
            ans->halfbit = HALF_NFC / (1.0 + (double)t->drift_ppm * 1e-6);
            ans->nbits = resp.nbits;
            ans->n = nn;
            ans->fixed = resp.fixed_n;
            memset(ans->bits, 0, sizeof ans->bits);
            for (uint32_t i = 0; i < resp.nbits && i < ISO14A_MAX_FRAME_BITS; i++)
                ans->bits[i >> 3] |= (uint8_t)(getbit(resp.bits, i) << (i & 7u));
            uint32_t hw[(MAX_HALVES + 31u) / 32u];
            ans->nhalves = iso14a_manchester_halves(resp.bits, resp.nbits, hw,
                                                    sizeof hw / sizeof hw[0]);
            if (ans->nhalves != 2u * (resp.nbits + 2u)) {
                a->st.model_errors++;
                s0 = s1;
                continue;
            }
            for (uint32_t h = 0; h < ans->nhalves; h++)
                ans->halves[h] = (uint8_t)((hw[h >> 5] >> (h & 31u)) & 1u);
            answered = true;
        }
        s0 = s1;
    }
    if (answered)
        t->answered++;
    return answered;
}

static int cmp_edge(const void *x, const void *y)
{
    const edge_t *a = x, *b = y;
    if (a->t != b->t)
        return a->t < b->t ? -1 : 1;
    return (a->src > b->src) - (a->src < b->src);
}

rf_status_t air14a_xfer(void *ctx, const iso14a_pcd_tx_t *tx, iso14a_pcd_rx_t *rx)
{
    air14a_t *a = ctx;
    if (!a || !tx || !rx || !tx->bits || tx->nbits == 0 || tx->nbits > ISO14A_MAX_FRAME_BITS)
        return RF_PARAM;
    memset(&a->last, 0, sizeof a->last);
    a->last.truth_coll = -1;
    a->last.rx_coll = -1;
    a->st.xfers++;
    rx->nbits = 0;
    rx->coll_bit = -1;

    /* ---- PCD frame on the reader clock ---- */
    static rf_action_t act[MAX_ACTIONS];
    uint32_t tail = 0;
    size_t na = iso14a_miller_encode(tx->bits, tx->nbits, act, MAX_ACTIONS, &tail);
    if (na == 0)
        return RF_PARAM;
    uint64_t pos = 0, last_end = 0, last_start = 0;
    for (size_t i = 0; i < na; i++) {
        if (act[i].level == 0)
            last_start = pos;
        pos += act[i].ticks;
        if (act[i].level == 0)
            last_end = pos;
    }
    const double S = a->now + (double)a->cfg.gap_min_nfc + (double)urand(a, a->cfg.gap_rand_nfc + 1u);
    /* last pause: nominal start on the 32/fc Miller grid (what the tags'
     * meters timestamp), end = start + modelled width t1 (ISO FDT reference) */
    const double pause_w = a->cfg.pause_nfc > 0.0 ? a->cfg.pause_nfc : 32.0;
    const double Ls = S + (double)ISO14A_TICK_FC * (double)last_start;
    const double L = Ls + pause_w;   /* end of last pause */
    const double txend = S + (double)ISO14A_TICK_FC * (double)pos;
    if ((uint64_t)tail != (pos - last_end) * ISO14A_TICK_FC ||
        (last_end - last_start) * ISO14A_TICK_FC != 32u)   /* Miller pause = one 32/fc action */
        a->st.model_errors++;
    const bool lb = iso14a_last_bit(tx->bits, tx->nbits);
    const uint32_t fdt = iso14a_fdt_nfc(tx->fdt_n, lb);   /* as the binding computes it */
    const double a_exp = L + iso_fdt(tx->fdt_n, lb);      /* oracle */

    /* ---- reader capture window (firmware binding, m2a-design §7) ----
     * as iso14a_reader_xfer(): RF_PARAM (nothing sent) if TX + delay exceed
     * the engine bound, the window is capped to the remaining room. */
    const uint64_t tx_nfc = pos * ISO14A_TICK_FC;
    const uint32_t lead = tail + 128u;
    const uint32_t rx_delay = fdt > lead ? fdt - lead : 0u;
    if (tx_nfc + rx_delay > ENGINE_MAX_XFER_NFC) {
        a->last.status = RF_PARAM;
        return RF_PARAM;
    }
    const uint32_t d_q = (rx_delay / RX_UNIT_NFC) * RX_UNIT_NFC;   /* engine: whole 32/fc */
    uint64_t window = 0;
    if (tx->rx_max_bits != 0) {
        window = 128u + (uint64_t)tx->rx_wait_nfc + ((uint64_t)tx->rx_max_bits + 4u) * 128u;
        const uint64_t room = ENGINE_MAX_XFER_NFC - tx_nfc - rx_delay;
        if (window > room)
            window = room;
    }
    const uint64_t capnfc = ((window + RX_UNIT_NFC - 1u) / RX_UNIT_NFC) * RX_UNIT_NFC;
    const double E = txend + (double)d_q;
    const double C = E + (double)capnfc;
    const uint32_t end_cycle = (uint32_t)capnfc * AIR14A_CYCLES_PER_FC;

    /* ---- tags hear it and answer ---- */
    static answer_t ans[AIR14A_MAX_TAGS];
    uint32_t nans = 0;
    for (uint32_t k = 0; k < a->ntags; k++) {
        if (!a->tags[k].present) {
            a->last.tag_status[k] = RF_NORESP;
            continue;
        }
        if (tag_hear(a, (int)k, tx, S, lb, &ans[nans])) {
            answer_t *an = &ans[nans];
            const air14a_tag_t *t = &a->tags[k];
            double err = an->start - t->skew_nfc - an->en_lat -
                         (a_exp + BIT_NFC * ((double)an->n - (double)tx->fdt_n));
            /* window per width kind (air14a.h); drift over the tag-timed
             * interval (width + FDT(n)), + 1e-6 for float rounding */
            const double tpf = (double)RF_TAG_TICKS_PER_FC;   /* ticks per 1/fc (5) */
            const double J = (double)a->cfg.pause_jitter, EJ = (double)a->cfg.end_jitter;
            const double cal = (double)(RF_TAG_PAUSE_END_CAL_TICKS);
            const double lat_max = AIR14A_END_LAT_MAX_TICKS - cal;   /* ticks, after CAL */
            const double lo0 = fmin(0.0, AIR14A_END_LAT_MIN_TICKS - 1.0 - cal);
            const double d = 1e-6 * fabs((double)t->drift_ppm) * (pause_w + 8.0 + iso_fdt(an->n, lb)) + 1e-6;
            double lo, hi;
            if (an->pw_kind == RF_TAG_PW_MEASURED) {
                lo = (lo0 - EJ) / tpf - d;
                hi = (lat_max + EJ) / tpf + d;
            } else if (an->pw_kind == RF_TAG_PW_BORROWED) {
                a->st.pw_borrowed++;
                lo = (lo0 - (2.0 * J + EJ)) / tpf - d;
                hi = (3.0 + 2.0 * J + lat_max + EJ + (double)RF_TAG_PAUSE_BORROW_MARGIN_TICKS) / tpf + d;
            } else {
                a->st.pw_nominal++;
                const double c = (double)RF_TAG14A_PAUSE_NFC - pause_w;
                lo = c - (J + 2.0) / tpf - d;
                hi = c + (J + 2.0) / tpf + d;
            }
            a->last.tag_n[k] = an->n;
            a->last.pw_kind[k] = an->pw_kind;
            a->last.fdt_err[k] = err;
            a->last.iso_err[k] = err + an->en_lat;
            if (an->pw_kind == RF_TAG_PW_MEASURED) {
                const double ie = err + an->en_lat;
                if (a->st.iso_n == 0 || ie < a->st.iso_err_min)
                    a->st.iso_err_min = ie;
                if (a->st.iso_n == 0 || ie > a->st.iso_err_max)
                    a->st.iso_err_max = ie;
                a->st.iso_n++;
                if (ie < -d || ie > AIR14A_ISO_FDT_TOL_NFC + d)
                    a->st.iso_violations++;
            }
            a->last.pause_ts_err[k] = an->last_pause - Ls;
            a->last.tag_resp_bits[k] = an->nbits;
            if (fabs(err) > a->st.fdt_max_err)
                a->st.fdt_max_err = fabs(err);
            if (err < lo || err > hi || an->n < tx->fdt_n || (an->fixed && an->n != tx->fdt_n))
                a->st.fdt_violations++;
            a->st.answers++;
            a->st.n_extra[an->n - tx->fdt_n < 3u ? an->n - tx->fdt_n : 3u]++;
            if (an->n > a->st.n_max)
                a->st.n_max = an->n;
            nans++;
        }
    }
    /* answers in the same slot must be (nearly) simultaneous */
    for (uint32_t i = 0; i < nans; i++)
        for (uint32_t j = i + 1; j < nans; j++)
            if (ans[i].n == ans[j].n && fabs(ans[i].start - ans[j].start) > a->st.slot_max_spread)
                a->st.slot_max_spread = fabs(ans[i].start - ans[j].start);

    double busy = txend;
    for (uint32_t i = 0; i < nans; i++) {
        double e = ans[i].start + ans[i].halfbit * ans[i].nhalves;
        if (e > busy)
            busy = e;
    }

    if (tx->rx_max_bits == 0) {   /* TX only: no capture */
        a->st.unheard += nans;
        a->now = busy;
        a->last.status = RF_OK;
        return RF_OK;
    }
    a->now = busy > C ? busy : C;

    /* ---- subcarrier edges of every answer, merged ---- */
    const uint32_t sc_period = 16u * AIR14A_CYCLES_PER_FC;   /* subcarrier, clk_sys */
    const uint32_t phase = a->cfg.edge_phase_nfc >= 0.0
                               ? (uint32_t)llround(a->cfg.edge_phase_nfc * AIR14A_CYCLES_PER_FC) % sc_period
                               : urand(a, sc_period);
    const uint32_t ejit = (uint32_t)llround(a->cfg.edge_jitter_nfc * AIR14A_CYCLES_PER_FC);
    size_t cap = 1;
    for (uint32_t i = 0; i < nans; i++)
        cap += (size_t)ans[i].nhalves * 4u * (1u + a->cfg.chatter) + 1u;
    const uint64_t lam_num = (uint64_t)a->cfg.noise_per_kbit * capnfc;
    const uint64_t lam_den = 1000u * 128u;
    uint32_t nnoise = (uint32_t)(lam_num / lam_den);
    if (urand(a, (uint32_t)lam_den) < (uint32_t)(lam_num % lam_den))
        nnoise++;
    cap += nnoise;
    edge_t *ev = malloc(cap * sizeof *ev);
    uint32_t *wbuf = malloc(cap * sizeof *wbuf);
    uint32_t *etrue = malloc(cap * sizeof *etrue);
    if (!ev || !wbuf || !etrue) {
        free(ev);
        free(wbuf);
        free(etrue);
        a->st.model_errors++;
        return RF_PARAM;
    }
    size_t ne = 0;
    bool heard_all = true, any_heard = false;
    for (uint32_t i = 0; i < nans; i++) {
        double sc = (ans[i].start - E) * AIR14A_CYCLES_PER_FC;
        double ec = (ans[i].start + ans[i].halfbit * ans[i].nhalves + BIT_NFC / 4.0 - E) *
                    AIR14A_CYCLES_PER_FC;
        if (sc < 0.0 || ec > (double)end_cycle) {
            heard_all = false;   /* (partly) outside the capture */
            a->st.unheard++;
        }
        if (sc >= (double)end_cycle)
            continue;
        any_heard = true;
        synth14a_cfg_t s = {
            .count_cycles = AIR14A_RX_COUNT_CYCLES,
            .count_offset = AIR14A_RX_COUNT_OFFSET,
            .cycles_per_fc = AIR14A_CYCLES_PER_FC,
            .start_cycle = sc < 0.0 ? 0u : (uint32_t)llround(sc),
            .edge_phase = phase,
            .jitter = ejit,
            .drop_pm = a->cfg.drop_pm,
            .noise_per_kbit = 0,
            .chatter = a->cfg.chatter,
            .drift_ppm = -a->tags[ans[i].tag].drift_ppm,
            .tail_cycles = 0,
            .seed = synth14a_rand(&a->rng),
        };
        uint32_t nw = synth14a_words(&s, ans[i].halves, ans[i].nhalves, wbuf,
                                     (uint32_t)cap, NULL, etrue);
        for (uint32_t w = 0; w < nw; w++) {
            ev[ne].t = etrue[w];
            ev[ne].src = ans[i].tag;
            ne++;
        }
    }
    for (uint32_t k = 0; k < nnoise; k++) {
        ev[ne].t = 1u + urand(a, end_cycle - 1u);
        ev[ne].src = -1;
        ne++;
    }
    qsort(ev, ne, sizeof *ev, cmp_edge);

    /* OR of overlapping load modulation: an edge of tag j less than
     * AIR14A_COMBINE_NFC after a kept edge of another tag is absorbed;
     * edges after the capture stop are lost. Then the period meter. */
    uint32_t last_kept[AIR14A_MAX_TAGS];
    bool has_kept[AIR14A_MAX_TAGS] = {false};
    const uint32_t comb = AIR14A_COMBINE_NFC * AIR14A_CYCLES_PER_FC;
    uint32_t nwords = 0;
    bool overflow = false;
    int64_t r = 0;
    for (size_t i = 0; i < ne; i++) {
        uint32_t e = ev[i].t;
        if (e >= end_cycle)
            break;
        int src = ev[i].src;
        if (src >= 0) {
            bool absorbed = false;
            for (uint32_t j = 0; j < a->ntags; j++)
                if ((int)j != src && has_kept[j] && e - last_kept[j] < comb)
                    absorbed = true;
            if (absorbed)
                continue;
            last_kept[src] = e;
            has_kept[src] = true;
        }
        int64_t d = (int64_t)e - r;
        if (d < 0)
            continue;
        int64_t w = d <= (int64_t)AIR14A_RX_COUNT_OFFSET
                        ? 0
                        : (d - (int64_t)AIR14A_RX_COUNT_OFFSET + AIR14A_RX_COUNT_CYCLES - 1) /
                              AIR14A_RX_COUNT_CYCLES;
        if (nwords >= AIR14A_RX_MAX_WORDS) {
            overflow = true;
            break;
        }
        r += (int64_t)AIR14A_RX_COUNT_OFFSET + (int64_t)AIR14A_RX_COUNT_CYCLES * w;
        wbuf[nwords++] = (uint32_t)w;
    }
    a->last.nwords = nwords;

    /* ---- ground truth: OR of the answers, all in one slot, all heard ---- */
    bool truth = nans > 0 && heard_all;
    uint8_t tbits[TAG_BITS_B];
    memset(tbits, 0, sizeof tbits);
    uint32_t tn = 0;
    int32_t tcoll = -1;
    for (uint32_t i = 0; truth && i < nans; i++) {
        if (fabs(ans[i].start - ans[0].start) >= (double)AIR14A_COMBINE_NFC)
            truth = false;
        if (ans[i].nbits > tn)
            tn = ans[i].nbits;
    }
    if (truth) {
        for (uint32_t b = 0; b < tn; b++) {
            bool one = false, zero = false;
            for (uint32_t i = 0; i < nans; i++) {
                if (b >= ans[i].nbits)
                    continue;
                if (getbit(ans[i].bits, b))
                    one = true;
                else
                    zero = true;
            }
            if (one)
                tbits[b >> 3] |= (uint8_t)(1u << (b & 7u));
            if (one && zero && tcoll < 0)
                tcoll = (int32_t)b;
        }
        a->last.truth_nbits = tn;
        a->last.truth_coll = tcoll;
        a->st.rx_expected++;
    }

    /* ---- reader decode (binding cfg) ---- */
    rf_status_t st;
    if (nwords == 0) {
        st = RF_NORESP;
        a->last.dec_status = RF_NORESP;
    } else {
        rf_rx_cfg_t rc = {
            .count_cycles = AIR14A_RX_COUNT_CYCLES,
            .count_offset = AIR14A_RX_COUNT_OFFSET,
            .cycles_per_fc = AIR14A_CYCLES_PER_FC,
            .halfbit_min_edges = 2u,
            .end_cycle = end_cycle,
        };
        uint32_t nedges = rf_rx_edges(wbuf, nwords, &rc, wbuf);
        rf_rx14a_info_t info;
        rf_status_t ds = rf_rx14a_decode(wbuf, nedges, &rc, rx->bits, rx->max_bits, &info);
        a->last.dec_status = ds;
        if (overflow)
            st = RF_OVERFLOW;
        else if (ds == RF_PARAM)
            st = RF_OVERFLOW;
        else
            st = ds;
        if (st == RF_OK || st == RF_COLLISION) {
            rx->nbits = info.nbits;
            rx->coll_bit = st == RF_COLLISION ? info.coll_bit : -1;
        }
    }
    if (overflow)
        a->st.overflow++;
    a->last.rx_nbits = rx->nbits;
    a->last.rx_coll = rx->coll_bit;

    if (truth) {
        if (st == RF_OK || st == RF_COLLISION) {
            /* the PCD uses the bits up to the first collision (the collided
             * bit reads 1); later collided bits may resolve either way */
            bool same = rx->nbits == tn && rx->coll_bit == tcoll;
            uint32_t upto = tcoll >= 0 ? (uint32_t)tcoll + 1u : tn;
            for (uint32_t b = 0; same && b < upto; b++)
                same = getbit(rx->bits, b) == getbit(tbits, b);
            if (!same)
                a->st.rx_mismatch++;
        } else {
            a->st.rx_fail++;
        }
    } else if (!any_heard && (st == RF_OK || st == RF_COLLISION)) {
        a->st.rx_false++;
    }
    free(ev);
    free(wbuf);
    free(etrue);
    a->last.status = st;
    return st;
}

// SPDX-License-Identifier: MIT
/* FeliCa 212 kbps air codec (felica_codec.h; docs/m2c-felica-design.md
 * §4.1, §5.3, §6, §7.1). Written fresh from the FeliCa / NFC-F coding
 * rules (Manchester, MSB first, preamble + B2 4D sync, LEN, CRC-16) and the
 * rf2040 meter formats; contract §0: no donor or RFAL radio code.
 *
 * SRAM placement (§2.3): felica_tag_dec_start/_step/_idle and
 * felica_picc_halves are RF_RAMFUNC (no libc, no division, callees static
 * always-inline or RF_RAMFUNC); so is felica_tag_dec_result since S4 (the
 * tag engine reads the result inside its timed loop, §15 O-S4.6).
 * felica_pcd_encode and the reader-RX decoder run from flash; M3-S8 (docs/m3-design.md
 * §15.21, S7a-3): in the M3 app image the reader-RX decoder's hot path (felica_env_events,
 * felica_env_decode, env_half, env_is_start) runs from SRAM (RF_APP_RAMFUNC, same bodies). */
#include "felica_codec.h"

/* helpers called from RF_RAMFUNC code must be inlined (a static function
 * the compiler keeps out of line would land in flash) */
#define FELICA_INLINE static inline __attribute__((always_inline))

/* ============================ reader TX ============================ */

typedef struct {
    rf_action_t *out;
    size_t max, n;
    int level;          /* level of the open action, -1 none */
    uint32_t ticks;
    int overflow;
} pcd_emit_t;

static void pcd_flush(pcd_emit_t *e)
{
    if (e->level < 0)
        return;
    if (e->n >= e->max) {
        e->overflow = 1;
        return;
    }
    e->out[e->n].ticks = (uint16_t)e->ticks;
    e->out[e->n].level = (uint8_t)e->level;
    e->out[e->n].rsvd = 0u;
    e->n++;
}

static void pcd_half(pcd_emit_t *e, int level)
{
    if (level == e->level) {
        e->ticks++;
        return;
    }
    pcd_flush(e);
    e->level = level;
    e->ticks = 1u;
}

static void pcd_byte(pcd_emit_t *e, uint8_t b)
{
    const int hi = FELICA_PCD_TX_INVERT ? 0 : 1;   /* H */
    for (int i = 7; i >= 0; i--) {
        if ((b >> i) & 1u) {          /* 1 = H, L */
            pcd_half(e, hi);
            pcd_half(e, !hi);
        } else {                      /* 0 = L, H */
            pcd_half(e, !hi);
            pcd_half(e, hi);
        }
    }
}

size_t felica_pcd_encode(const uint8_t *pkt, uint32_t preamble_bytes,
                         rf_action_t *out, size_t max)
{
    if (pkt == NULL || out == NULL || preamble_bytes > FELICA_PCD_PREAMBLE_MAX)
        return 0;
    uint8_t body[FELICA_BODY_MAX];
    const size_t nb = felica_frame_body(pkt, body, sizeof body);
    if (nb == 0)
        return 0;
    pcd_emit_t e = { out, max, 0u, -1, 0u, 0 };
    for (uint32_t i = 0; i < preamble_bytes; i++)
        pcd_byte(&e, 0x00u);
    for (size_t i = 0; i < nb; i++)
        pcd_byte(&e, body[i]);
    pcd_half(&e, 1);                  /* terminator: last level 1 (engine rule) */
    pcd_flush(&e);
    return e.overflow ? 0 : e.n;
}

/* ============================ reader RX ============================ */

uint32_t RF_APP_RAMFUNC(felica_env_events)(const uint32_t *words, uint32_t n, const felica_env_cfg_t *c,
                           felica_env_ev_t *ev_out, uint32_t max)
{
    if (words == NULL || c == NULL || ev_out == NULL)
        return 0;
    const uint32_t m = n < max ? n : max;
    uint32_t t = 0u;
    for (uint32_t i = 0; i < m; i++) {
        const uint32_t w = words[i];
        const uint8_t st = (w & FELICA_ENV_WORD_START) ? 1u : 0u;
        t += c->count_cycles * (w & FELICA_ENV_COUNT_MASK) + (st ? c->off_start : c->off_end);
        ev_out[i].t_cyc = t;
        ev_out[i].start = st;
    }
    return m;
}

typedef struct {
    const felica_env_ev_t *ev;
    uint32_t n;
    uint32_t c;          /* first event that may still overlap the current half */
    uint32_t H, tol, G;
    uint32_t merge;      /* continuation threshold (env_is_start) */
    uint32_t next;       /* first event after the last match */
    uint32_t missed;     /* first skipped run start, or n while still searching */
} env_walk_t;

/* last rising edge of the run started by START i (END - G; a lone START or
 * END - G <= START: zero-length run) */
static uint32_t env_run_end(const env_walk_t *w, uint32_t i)
{
    const uint32_t a = w->ev[i].t_cyc;
    if (i + 1u < w->n && !w->ev[i + 1u].start) {
        const uint32_t b = w->ev[i + 1u].t_cyc - w->G;
        if ((int32_t)(b - a) > 0)
            return b;
    }
    return a;
}

/* START i is a real run start, not the continuation of the previous run
 * after a dropout (missed carrier pulses split it: the gap from the previous
 * run's last edge is >= G by construction, a real absent stretch >= ~1 half) */
static int RF_APP_RAMFUNC(env_is_start)(const env_walk_t *w, uint32_t i)
{
    if (!w->ev[i].start)
        return 0;
    if (i >= 2u && !w->ev[i - 1u].start && w->ev[i - 2u].start) {
        const uint32_t prev_last = env_run_end(w, i - 2u);
        if ((int32_t)(w->ev[i].t_cyc - prev_last) < (int32_t)w->merge)
            return 0;
    }
    return 1;
}

static void env_match(env_walk_t *w, uint32_t i)
{
    if (w->missed != w->n)
        return;
    for (uint32_t k = w->next; k < i; k++) {
        if (w->ev[k].start && env_is_start(w, k)) {
            w->missed = k;
            return;
        }
    }
    w->next = i + 1u;
}

/* half [L, L+H): returns 1 if present; *matched / *err: an on-lattice START */
static int RF_APP_RAMFUNC(env_half)(env_walk_t *w, uint32_t L, int *matched, int32_t *err)
{
    const int32_t H = (int32_t)w->H, tol = (int32_t)w->tol;
    *matched = 0;
    *err = 0;
    uint32_t cov = 0u;
    for (uint32_t i = w->c; i < w->n; i++) {
        if (!w->ev[i].start) {
            if (i == w->c)
                w->c++;
            continue;
        }
        const int32_t da = (int32_t)(w->ev[i].t_cyc - L);
        if (da >= H)
            break;
        if (da >= -tol && da <= tol && env_is_start(w, i)) {
            /* The first lattice match decides presence and phase. Later
             * runs contribute only to coverage, which no longer matters. */
            *matched = 1;
            *err = da;
            env_match(w, i);
            return 1;
        }
        const int32_t db = (int32_t)(env_run_end(w, i) - L);
        if (i == w->c && db < 0 && da < -tol) {
            w->c++;                       /* wholly before this and all later halves */
            continue;
        }
        const int32_t lo = da > 0 ? da : 0;
        const int32_t hi = db < H ? db : H;
        if (hi > lo)
            cov += (uint32_t)(hi - lo);
    }
    return 2u * cov > w->H;
}

/* one pair-alignment hypothesis: tau = 1 "second half present", 0 "first" */
typedef struct {
    uint8_t  alive, prev_tau;
    uint32_t sreg, nbits;
    uint16_t ring[32];   /* run length of equal tau ending at bit i (i & 31) */
} env_hyp_t;

static int env_bit(const env_hyp_t *y, int x, int p2)
{
    if (x && p2)
        return -1;                        /* both halves present */
    if (p2)
        return 1;
    if (x)
        return 0;
    return y->prev_tau ? 0 : -1;          /* continuation of the previous run, else both absent */
}

static void env_push(env_hyp_t *y, int tau)
{
    uint16_t run = 1u;
    if (y->nbits != 0u && (int)(y->sreg & 1u) == tau) {
        run = y->ring[(y->nbits - 1u) & 31u];
        if (run < 0xFFFFu)
            run++;
    }
    y->sreg = (y->sreg << 1) | (uint32_t)tau;
    y->ring[y->nbits & 31u] = run;
    y->nbits++;
    y->prev_tau = (uint8_t)tau;
}

/* B2 4D just completed with >= m zero bits before it: returns the polarity
 * (value = tau ^ inv), -1 if not */
static int env_sync(const env_hyp_t *y, uint32_t m)
{
    if (y->nbits < 17u)
        return -1;
    const uint32_t pat = y->sreg & 0xFFFFu;
    const uint32_t sync = ((uint32_t)FELICA_SYNC0 << 8) | FELICA_SYNC1;
    int inv;
    if (pat == sync)
        inv = 0;
    else if (pat == (sync ^ 0xFFFFu))
        inv = 1;
    else
        return -1;
    if ((int)((y->sreg >> 16) & 1u) != inv)
        return -1;
    if (y->ring[(y->nbits - 17u) & 31u] < m)
        return -1;
    return inv;
}

static int32_t env_corr(int32_t err)   /* phase tracking gain 1/4 */
{
    return err >= 0 ? (err >> 2) : -((-err) >> 2);
}

static uint32_t env_pos_after(const felica_env_ev_t *ev, uint32_t n, uint32_t from, uint32_t t)
{
    uint32_t i = from;
    while (i < n && (int32_t)(ev[i].t_cyc - t) < 0)
        i++;
    return i;
}

rf_status_t RF_APP_RAMFUNC(felica_env_decode)(const felica_env_ev_t *ev, uint32_t n, uint32_t *pos,
                              const felica_env_cfg_t *c, uint8_t *pkt_out, uint32_t max,
                              felica_rx_info_t *info)
{
    felica_rx_info_t scratch;
    felica_rx_info_t *o = info ? info : &scratch;
    o->first_cyc = o->sync_cyc = o->end_cyc = o->preamble_bits = 0u;
    o->inverted = 0u;
    if (ev == NULL || pos == NULL || c == NULL || pkt_out == NULL)
        return RF_PARAM;

    const uint32_t cpf = c->cycles_per_fc ? c->cycles_per_fc : (uint32_t)RF_SYS_PER_FC;
    if (cpf > INT32_MAX / FELICA_HALF_NFC)
        return RF_PARAM;                  /* signed half-bit offsets must fit */
    const uint32_t H = (FELICA_HALF_NFC * cpf) >> c->rate424;
    const uint32_t tol = (FELICA_ENV_TOL_NFC * cpf) >> c->rate424;
    const uint32_t m = c->min_preamble_bits ? c->min_preamble_bits : FELICA_RX_MIN_PREAMBLE_BITS;

    uint32_t origin = *pos;
    for (;;) {
        const uint32_t G = c->gap_cyc ? c->gap_cyc : FELICA_ENV_GAP_NFC * cpf;
        const uint32_t merge = G >= H / 2u - H / 8u ? H / 2u : G + H / 8u;
        env_walk_t w = { ev, n, origin, H, tol, G, merge,
                         origin, n };
        while (origin < n && !env_is_start(&w, origin))
            origin++;
        if (origin >= n) {
            *pos = n;
            return RF_NORESP;
        }
        w.c = w.next = origin;
        env_hyp_t hyp[2] = { { 1u, 0u, 0u, 0u, { 0 } }, { 1u, 0u, 0u, 0u, { 0 } } };
        /* alignment 1: half 0 (origin START) is the second half of bit -1 */
        env_push(&hyp[1], 1);

        uint32_t L = ev[origin].t_cyc, h = 0u;
        int prev = 0, found = -1, inv = 0;
        for (;;) {
            int matched;
            int32_t err;
            const int pres = env_half(&w, L, &matched, &err);
            if (matched)
                L += (uint32_t)env_corr(err);
            if (h >= 1u) {
                env_hyp_t *y = &hyp[(h & 1u) ? 0 : 1];
                if (y->alive) {
                    const int tau = env_bit(y, prev, pres);
                    if (tau < 0) {
                        y->alive = 0u;
                    } else {
                        env_push(y, tau);
                        const int s = env_sync(y, m);
                        if (s >= 0) {
                            found = (h & 1u) ? 0 : 1;
                            inv = s;
                            break;
                        }
                    }
                }
            }
            if (!hyp[0].alive && !hyp[1].alive)
                break;
            prev = pres;
            L += H;
            h++;
        }
        if (found < 0) {
            /* restart at the first START this walk did not put on its lattice */
            const uint32_t next = w.missed < n ? w.missed : w.next;
            origin = next > origin ? next : origin + 1u;
            continue;
        }

        /* ---- synchronised: L = lattice of the last half of 4D ---- */
        w.missed = origin;       /* no more restarts, stop tracking missed STARTs */
        env_hyp_t *y = &hyp[found];
        const uint32_t run = y->ring[(y->nbits - 17u) & 31u];
        o->inverted = (uint8_t)inv;
        o->preamble_bits = run;
        o->sync_cyc = L - 31u * H;
        o->first_cyc = L - (31u + 2u * run - (uint32_t)inv) * H;

        uint32_t nbits = 0u, len = 0u, k = 0u;
        uint16_t crc = 0u, rx = 0u;
        rf_status_t st = RF_OK;
        for (;;) {
            prev = 0;
            int ok = 1;
            for (int half = 0; half < 2; half++) {
                int matched;
                int32_t err;
                L += H;
                const int pres = env_half(&w, L, &matched, &err);
                if (matched)
                    L += (uint32_t)env_corr(err);
                if (half == 0) {
                    prev = pres;
                } else {
                    const int tau = env_bit(y, prev, pres);
                    if (tau < 0)
                        ok = 0;
                    else
                        env_push(y, tau);
                }
            }
            if (!ok) {
                st = RF_FRAMEERR;
                break;
            }
            nbits++;
            if ((nbits & 7u) == 0u) {
                const uint8_t b = (uint8_t)((y->sreg ^ (inv ? 0xFFu : 0u)) & 0xFFu);
                if (k == 0u) {
                    len = b;
                    if (len < 2u) {
                        st = RF_FRAMEERR;
                        break;
                    }
                }
                if (k < len) {
                    if (k < max)
                        pkt_out[k] = b;
                    crc = felica_crc_byte(crc, b);
                } else {
                    rx = (uint16_t)((rx << 8) | b);
                }
                k++;
                if (k == len + 2u)
                    break;
            }
        }
        o->end_cyc = L + H;
        *pos = env_pos_after(ev, n, w.c, L + H);
        if (st != RF_OK)
            return st;
        if (len > max)
            return RF_PARAM;
        return rx == crc ? RF_OK : RF_CRCERR;
    }
}

/* ============================== tag RX ============================== */

enum { PH_HUNT = 0, PH_SYNC, PH_DATA, PH_FIN };
enum { R_OK = 0, R_VIOL, R_SYNCBAD, R_DONE, R_BAD };

#define TH   FELICA_HALF_TICKS                    /* 160 */
#define T_STALL(d) (4u * TH + (d)->tol + FELICA_TAG_RX_STALL_MARGIN_TICKS)

FELICA_INLINE int tag_near(uint32_t dt, uint32_t x, uint32_t tol)
{
    return dt + tol >= x && dt <= x + tol;
}

FELICA_INLINE void tag_hunt_restart(felica_tag_dec_t *d, uint32_t t)
{
    d->phase = (uint8_t)PH_HUNT;
    d->t_prev = t;
    d->t_first = t;
    d->zeros = 1u;
}

FELICA_INLINE void tag_fin(felica_tag_dec_t *d, rf_status_t st, felica_dec_res_t res)
{
    d->st = (uint8_t)st;
    d->res = (uint8_t)res;
    d->phase = (uint8_t)PH_FIN;
}

/* one decoded bit; returns R_OK, R_SYNCBAD (B2 4D mismatch), R_BAD (LEN < 2),
 * R_DONE (last CRC bit: st set) */
FELICA_INLINE int tag_emit(felica_tag_dec_t *d, uint32_t v)
{
    d->sreg = (d->sreg << 1) | v;
    d->nb++;
    d->prev_bit = (uint8_t)v;
    if (d->phase == (uint8_t)PH_SYNC) {
        if (d->nb == 16u) {
            if ((d->sreg & 0xFFFFu) != (((uint32_t)FELICA_SYNC0 << 8) | FELICA_SYNC1))
                return R_SYNCBAD;
            d->phase = (uint8_t)PH_DATA;
        }
        return R_OK;
    }
    const uint32_t nd = d->nb - 16u;
    if ((nd & 7u) != 0u)
        return R_OK;
    const uint32_t idx = (nd >> 3) - 1u;
    const uint8_t b = (uint8_t)d->sreg;
    if (idx == 0u) {
        if (b < 2u)
            return R_BAD;
        d->len = b;
        d->k_end = 2u * (16u + 8u * ((uint32_t)b + 2u));
    }
    if (idx < d->len) {
        if (idx < d->max)
            d->pkt[idx] = b;
        d->crc = felica_crc_byte(d->crc, b);
        return R_OK;
    }
    if (idx == (uint32_t)d->len + 1u) {
        const uint16_t rx = (uint16_t)d->sreg;
        rf_status_t st = rx != d->crc ? RF_CRCERR : (d->len > d->max ? RF_PARAM : RF_OK);
        d->st = (uint8_t)st;
        return R_DONE;
    }
    return R_OK;
}

/* process halves k_prev+1 .. kn; edge = 1: a falling edge at kn. The step
 * uses an equivalent lookup (felica_tag_dec_step); this general form
 * finishes a frame whose trailing bits carry no edge (edge = 0). */
FELICA_INLINE int tag_halves(felica_tag_dec_t *d, uint32_t kn, uint32_t edge)
{
    for (uint32_t j = d->k_prev + 1u; j <= kn; j++) {
        if (j & 1u) {                              /* mid of bit (j-1)/2 */
            const int r = tag_emit(d, (edge && j == kn) ? 1u : 0u);
            if (r != R_OK)
                return r;
        } else {                                   /* boundary of bit j/2 */
            if (edge && j == kn) {
                if (d->prev_bit)
                    return R_VIOL;                 /* boundary edge after a 1 */
            } else if (!d->prev_bit && !(edge && j + 1u == kn)) {
                return R_VIOL;                     /* 0 after 0 without its boundary edge */
            }
        }
    }
    return R_OK;
}

FELICA_INLINE felica_dec_res_t tag_finish(felica_tag_dec_t *d)
{
    const int r = tag_halves(d, d->k_end - 1u, 0u);
    d->t_end = d->t_prev + (d->k_end - d->k_prev) * TH;
    if (r == R_DONE)
        tag_fin(d, (rf_status_t)d->st, FELICA_DEC_DONE);
    else
        tag_fin(d, RF_FRAMEERR, FELICA_DEC_ERR);
    return (felica_dec_res_t)d->res;
}

void RF_RAMFUNC(felica_tag_dec_start)(felica_tag_dec_t *d, const felica_tag_dec_cfg_t *c,
                                      uint8_t *pkt, uint32_t max)
{
    uint32_t tol = FELICA_TAG_RX_TOL_TICKS, minpre = FELICA_RX_MIN_PREAMBLE_BITS;
    if (c != NULL) {
        if (c->tol_ticks != 0u)
            tol = c->tol_ticks;
        if (c->min_preamble_bits != 0u)
            minpre = c->min_preamble_bits;
    }
    if (tol > FELICA_TAG_RX_TOL_MAX)
        tol = FELICA_TAG_RX_TOL_MAX;
    d->pkt = pkt;
    d->max = pkt != NULL ? max : 0u;
    d->tol = tol;
    d->minpre = minpre;
    d->t_prev = d->t_first = d->t_end = 0u;
    d->k_prev = d->k_end = 0u;
    d->nb = d->sreg = 0u;
    d->zeros = 0u;
    d->len = d->crc = 0u;
    d->phase = (uint8_t)PH_HUNT;
    d->st = (uint8_t)RF_NORESP;
    d->prev_bit = 0u;
    d->res = (uint8_t)FELICA_DEC_MORE;
}

felica_dec_res_t RF_RAMFUNC(felica_tag_dec_step)(felica_tag_dec_t *d, uint32_t t)
{
    if (d->phase == (uint8_t)PH_FIN)
        return (felica_dec_res_t)d->res;
    const uint32_t dt = t - d->t_prev;            /* modulo 2^32 */
    const uint32_t tol = d->tol;

    if (d->phase == (uint8_t)PH_HUNT) {
        if (d->zeros == 0u) {
            tag_hunt_restart(d, t);
        } else if (tag_near(dt, 2u * TH, tol)) {
            if (d->zeros < 0xFFFFu)
                d->zeros++;
            d->t_prev = t;
        } else if (tag_near(dt, 3u * TH, tol) && d->zeros >= d->minpre) {
            /* the first 1 of B2: this edge is the mid of bit 0 (half 1) */
            d->phase = (uint8_t)PH_SYNC;
            d->k_prev = 1u;
            d->k_end = 0u;
            d->nb = 1u;
            d->sreg = 1u;
            d->prev_bit = 1u;
            d->len = 0u;
            d->crc = 0u;
            d->t_prev = t;
        } else {
            tag_hunt_restart(d, t);
        }
        return FELICA_DEC_MORE;
    }

    if (d->k_end != 0u && dt + (TH / 2u) > (d->k_end - d->k_prev) * TH)
        return tag_finish(d);                     /* edge at/after the frame end: not consumed */

    uint32_t q;
    if (tag_near(dt, 2u * TH, tol))
        q = 0u;
    else if (tag_near(dt, 3u * TH, tol))
        q = 1u;
    else if (tag_near(dt, 4u * TH, tol))
        q = 2u;
    else
        q = 3u;
    /* Decoded bits for (parity of the previous edge's half, interval of
     * 2 / 3 / 4 halves), equal to tag_halves(.., edge = 1) for the legal
     * cases: nibble = n << 2 | bits (MSB first), 0 = coding violation.
     *   boundary edge (even): 2 -> "0", 3 -> "0 1", 4 -> "0 0" without the
     *                         second boundary edge (violation);
     *   mid edge (odd):       2 -> "1", 3 -> "0", 4 -> "0 1".
     * A new boundary edge always follows an emitted 0, so no further check. */
    const uint32_t lut = q < 3u ? (0x945094u >> ((((d->k_prev & 1u) * 3u) + q) << 2)) & 0xFu : 0u;
    if (lut == 0u) {
        if (d->phase == (uint8_t)PH_SYNC) {
            tag_hunt_restart(d, t);               /* not a frame: hunt again from this edge */
            return FELICA_DEC_MORE;
        }
        tag_fin(d, RF_FRAMEERR, FELICA_DEC_ERR);
        return FELICA_DEC_ERR;
    }
    const uint32_t kn = d->k_prev + q + 2u;
    int r;
    if (lut & 8u) {
        r = tag_emit(d, (lut >> 1) & 1u);
        if (r == R_OK)
            r = tag_emit(d, lut & 1u);
    } else {
        r = tag_emit(d, lut & 1u);
    }
    if (r == R_OK) {
        d->k_prev = kn;
        d->t_prev = t;
        return FELICA_DEC_MORE;
    }
    if (r == R_DONE) {
        d->k_prev = kn;
        d->t_prev = t;
        d->t_end = t + (d->k_end - kn) * TH;
        tag_fin(d, (rf_status_t)d->st, FELICA_DEC_DONE);
        return FELICA_DEC_DONE;
    }
    if (d->phase == (uint8_t)PH_SYNC) {
        tag_hunt_restart(d, t);                   /* B2 4D mismatch: not a frame, hunt again */
        return FELICA_DEC_MORE;
    }
    tag_fin(d, RF_FRAMEERR, FELICA_DEC_ERR);
    return FELICA_DEC_ERR;
}

felica_dec_res_t RF_RAMFUNC(felica_tag_dec_idle)(felica_tag_dec_t *d, uint32_t now)
{
    if (d->phase == (uint8_t)PH_FIN)
        return (felica_dec_res_t)d->res;
    const int32_t since = (int32_t)(now - d->t_prev);
    if (d->phase == (uint8_t)PH_HUNT || d->phase == (uint8_t)PH_SYNC) {
        if (d->zeros != 0u && since > (int32_t)T_STALL(d)) {
            d->phase = (uint8_t)PH_HUNT;
            d->zeros = 0u;
        }
        return FELICA_DEC_MORE;
    }
    if (d->k_end != 0u) {
        const uint32_t t_end = d->t_prev + (d->k_end - d->k_prev) * TH;
        if ((int32_t)(now - t_end) > (int32_t)d->tol)
            return tag_finish(d);
    }
    if (since > (int32_t)T_STALL(d)) {
        tag_fin(d, RF_FRAMEERR, FELICA_DEC_ERR);
        return FELICA_DEC_ERR;
    }
    return FELICA_DEC_MORE;
}

rf_status_t RF_RAMFUNC(felica_tag_dec_result)(const felica_tag_dec_t *d, uint32_t *len, uint32_t *t_end)
{
    const int fin = d->phase == (uint8_t)PH_FIN;
    if (len)
        *len = fin ? d->len : 0u;
    if (t_end)
        *t_end = (fin && d->k_end != 0u) ? d->t_end : 0u;
    return fin ? (rf_status_t)d->st : RF_NORESP;
}

/* ============================== tag TX ============================== */

typedef struct {
    uint32_t *words;
    uint32_t acc, pos;   /* pos = half index */
} picc_emit_t;

FELICA_INLINE void picc_pair(picc_emit_t *e, uint32_t pair)
{
    e->acc |= pair << (e->pos & 31u);
    e->pos += 2u;
    if ((e->pos & 31u) == 0u) {
        e->words[(e->pos >> 5) - 1u] = e->acc;
        e->acc = 0u;
    }
}

FELICA_INLINE void picc_byte(picc_emit_t *e, uint32_t b)
{
    for (int i = 7; i >= 0; i--) {
        /* bit0 of pair = first half: 0 = "-_" (1,0) -> 1; 1 = "_-" (0,1) -> 2 */
        uint32_t pair = ((b >> i) & 1u) ? 2u : 1u;
        if (FELICA_PICC_TX_INVERT)
            pair ^= 3u;
        picc_pair(e, pair);
    }
}

uint32_t RF_RAMFUNC(felica_picc_halves)(const uint8_t *pkt, uint32_t preamble_bits,
                                        uint32_t *words, uint32_t max_words)
{
    if (pkt == NULL || words == NULL || preamble_bits > FELICA_PICC_PREAMBLE_MAX)
        return 0;
    const uint32_t len = pkt[0];
    if (len < 2u || len > FELICA_PKT_MAX)
        return 0;
    const uint32_t nh = 2u * (preamble_bits + 8u * (len + 4u)) + FELICA_PICC_TAIL_HALVES;
    if (((nh + 31u) >> 5) > max_words)
        return 0;
    picc_emit_t e = { words, 0u, 0u };
    const uint32_t zero = FELICA_PICC_TX_INVERT ? 2u : 1u;
    for (uint32_t i = 0; i < preamble_bits; i++)
        picc_pair(&e, zero);
    /* B2 4D, LEN..data, CRC hi, lo: one loop, one inlined byte encoder */
    uint16_t crc = 0u;
    for (uint32_t i = 0; i < len + 4u; i++) {
        uint32_t b;
        if (i == 0u) {
            b = FELICA_SYNC0;
        } else if (i == 1u) {
            b = FELICA_SYNC1;
        } else if (i < len + 2u) {
            b = pkt[i - 2u];
            crc = felica_crc_byte(crc, (uint8_t)b);
        } else {
            b = (i == len + 2u) ? (uint32_t)(crc >> 8) : (uint32_t)(crc & 0xFFu);
        }
        picc_byte(&e, b);
    }
    /* tail: load-off halves (zeros) */
    for (uint32_t i = 0; i < FELICA_PICC_TAIL_HALVES; i++) {
        e.pos++;
        if ((e.pos & 31u) == 0u) {
            e.words[(e.pos >> 5) - 1u] = e.acc;
            e.acc = 0u;
        }
    }
    if ((e.pos & 31u) != 0u)
        words[e.pos >> 5] = e.acc;
    return nh;
}

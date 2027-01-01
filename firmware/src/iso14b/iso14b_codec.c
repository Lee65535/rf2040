// SPDX-License-Identifier: MIT
/* ISO/IEC 14443 Type B 106 kbps PHY codec (iso14b_codec.h;
 * docs/m2c-iso14b-design.md §4, §5.2, §5.3, §6.3, §7.1). Written fresh from
 * the Type B coding rules (NRZ-L 10 % ASK reader -> card; BPSK on the
 * fc/16 subcarrier card -> reader; SOF / start-stop characters / EOF) and the
 * rf2040 meter formats; contract §0: no donor, no GPL or lib/rfal code.
 *
 * SRAM placement (§1): iso14b_env_acc_init/_step, iso14b_env_events, iso14b_tag_dec_start/
 * _edge/_idle/_result and iso14b_picc_chips are RF_RAMFUNC (no libc, no
 * division by a non-constant, callees static always-inline). The reader TX
 * encoder runs from flash. The app places the reader decode loops in SRAM. */
#include "iso14b_codec.h"

/* helpers called from RF_RAMFUNC code must be inlined (a static function the
 * compiler keeps out of line would land in flash) */
#define ISO14B_INLINE static inline __attribute__((always_inline))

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

static void pcd_run(pcd_emit_t *e, int level, uint32_t units)
{
    if (units == 0u)
        return;
    if (level == e->level) {
        e->ticks += units;
        return;
    }
    pcd_flush(e);
    e->level = level;
    e->ticks = units;
}

size_t iso14b_pcd_encode(const uint8_t *wire, size_t n, const iso14b_pcd_tx_t *cfg,
                         rf_action_t *out, size_t max)
{
    if (wire == NULL || out == NULL || n == 0u || n > ISO14B_WIRE_MAX)
        return 0;
    uint32_t sl = ISO14B_PCD_SOF_LOW_Q, sh = ISO14B_PCD_SOF_HIGH_Q;
    uint32_t egt = ISO14B_PCD_EGT_Q, eof = ISO14B_PCD_EOF_Q;
    if (cfg != NULL) {
        if (cfg->sof_low_q)
            sl = cfg->sof_low_q;
        if (cfg->sof_high_q)
            sh = cfg->sof_high_q;
        if (cfg->egt_q)
            egt = cfg->egt_q;
        if (cfg->eof_q)
            eof = cfg->eof_q;
    }
    if (sl < ISO14B_PCD_SOF_LOW_Q_MIN || sl > ISO14B_PCD_SOF_LOW_Q_MAX ||
        sh < ISO14B_PCD_SOF_HIGH_Q_MIN || sh > ISO14B_PCD_SOF_HIGH_Q_MAX ||
        egt > ISO14B_PCD_EGT_Q_MAX ||
        eof < ISO14B_PCD_EOF_Q_MIN || eof > ISO14B_PCD_EOF_Q_MAX)
        return 0;

    pcd_emit_t e = { out, max, 0u, -1, 0u, 0 };
    pcd_run(&e, 0, sl);
    pcd_run(&e, 1, sh);
    for (size_t i = 0; i < n; i++) {
        const uint32_t v = ((uint32_t)wire[i] << 1) | 0x200u;   /* start 0, data LSB first, stop 1 */
        for (uint32_t b = 0; b < 10u; b++)
            pcd_run(&e, (int)((v >> b) & 1u), ISO14B_Q_PER_ETU);
        pcd_run(&e, 1, egt);
    }
    pcd_run(&e, 0, eof);
    pcd_run(&e, 1, 1u);                   /* terminator: last level 1 (engine rule) */
    pcd_flush(&e);
    return e.overflow ? 0 : e.n;
}

/* ============================ env words ============================ */

void RF_RAMFUNC(iso14b_env_acc_init)(iso14b_env_acc_t *a, uint32_t count_cycles, uint32_t off_start,
                                     uint32_t off_end)
{
    a->sum = 0u;
    a->count_cycles = count_cycles;
    a->off_start = off_start;
    a->off_end = off_end;
}

ISO14B_INLINE void acc_one(iso14b_env_acc_t *a, uint32_t word, iso14b_env_ev_t *ev)
{
    const uint32_t st = word >> 31;
    a->sum += a->count_cycles * (word & ISO14B_ENV_COUNT_MASK) + (st ? a->off_start : a->off_end);
    ev->t = a->sum;
    ev->start = (uint8_t)st;
}

void RF_RAMFUNC(iso14b_env_acc_step)(iso14b_env_acc_t *a, uint32_t word, iso14b_env_ev_t *ev)
{
    acc_one(a, word, ev);
}

void RF_RAMFUNC(iso14b_env_events)(iso14b_env_acc_t *a, const uint32_t *words, uint32_t n,
                                   iso14b_env_ev_t *events)
{
    /* Load before storing: the last event may overwrite its own word. */
    for (uint32_t i = 0u; i < n; ++i) {
        const uint32_t word = words[i];
        acc_one(a, word, &events[i]);
    }
}

/* ============================ reader RX ============================ */

#define RX_F        256      /* fixed-point fraction of the class centres (per clk) */
#define RX_GAIN_SH  5        /* tracking gain 1/32 per START (~1/4 per etu) */

typedef struct {
    const iso14b_env_ev_t *ev;
    uint32_t n;
    uint32_t i;           /* next event to examine */
    uint32_t merge;       /* dropout merge: a START < 2/fc after an END ... */
    uint32_t spacing;     /* ... and < P - 4/fc after the previous START */
    uint32_t P;           /* 1/fs in clk */
    int32_t  PF;          /* P * RX_F */
    int32_t  weak;        /* weak-START distance, RX_F units */
    uint32_t base;        /* grid point (clk) within P/2 of the last classified START */
    int32_t  a, b;        /* class centres (A = 1, B = 0), RX_F per clk, relative to base */
    uint32_t last[2];     /* last consumed START of class B [0] / A [1] */
    uint32_t k_old;       /* rx_flip: index of the last old-class START */
    int      learn;       /* SOF-0: learn the B centre instead of tracking */
    int32_t  bnom;        /* nominal B centre (A + P/2) */
    int64_t  lsum;
    uint32_t lcnt;
} rx_t;

/* [D-S1.2] a START < 2/fc after an END is a dropout continuation (merged
 * with the previous run, and that END dropped) only if it also comes less
 * than P - 4/fc after the previous run's START: consecutive real STARTs are
 * P or 1.5 P apart (a BPSK reversal makes a double chip, never a half),
 * while a 10/fc present chip (duty skew +2/fc) with G = 4/fc leaves only
 * ~2/fc between END and the next real START. The previous START is the
 * reference, unless it was itself less than P/2 after the START before it
 * (an unmerged split: quantisation can put a continuation START just over
 * 2/fc after its END); then that earlier START is, so the split cannot
 * shadow the next real START. (A real START comes >= ~P/2 + 1/fc after a
 * continuation; a continuation lies inside a chip, < P/2 after its run's
 * real START.) */
static int RF_APP_RAMFUNC(rx_kept)(const rx_t *r, uint32_t i)
{
    const iso14b_env_ev_t *ev = r->ev;
    if (!ev[i].start)
        return 0;
    if (i < 2u || ev[i - 1u].start || (uint32_t)(ev[i].t - ev[i - 1u].t) >= r->merge || !ev[i - 2u].start)
        return 1;
    uint32_t j = i - 2u;
    if (j >= 2u && !ev[j - 1u].start && ev[j - 2u].start && (uint32_t)(ev[j].t - ev[j - 2u].t) < r->P / 2u)
        j -= 2u;
    return (uint32_t)(ev[i].t - ev[j].t) >= r->spacing;
}

static uint32_t rx_next(const rx_t *r, uint32_t i)
{
    while (i < r->n && !rx_kept(r, i))
        i++;
    return i;
}

static int32_t rx_wrap(const rx_t *r, int32_t x)
{
    while (x >= r->PF / 2)
        x -= r->PF;
    while (x < -(r->PF / 2))
        x += r->PF;
    return x;
}

/* class of a START at t (1 = A, 0 = B); *err = offset from that centre */
static int rx_class(rx_t *r, uint32_t t, int32_t *err)
{
    const int32_t p = (int32_t)r->P, h = p / 2;
    int32_t dt = (int32_t)(t - r->base);
    if (dt >= h || dt < -h) {
        /* Most STARTs advance by one period. Keep the residual in
         * [-P/2, P/2), with ties assigned to the later grid point.
         * Reduce long gaps before rounding so even INT32_MIN/MAX
         * differences cannot overflow a signed half-period adjustment. */
        if (dt >= p + h || dt < -p - h)
            dt %= p;
        if (dt >= h)
            dt -= p;
        else if (dt < -h)
            dt += p;
        r->base = t - (uint32_t)dt;
    }
    const int32_t x = dt * RX_F;
    const int32_t da = rx_wrap(r, x - r->a), db = rx_wrap(r, x - r->b);
    const int32_t ma = da < 0 ? -da : da, mb = db < 0 ? -db : db;
    if (ma <= mb) {
        *err = da;
        return 1;
    }
    *err = db;
    return 0;
}

static void RF_APP_RAMFUNC(rx_use)(rx_t *r, int c, int32_t err)
{
    if (r->learn && c == 0) {
        /* SOF-0: B centre = running mean of the B STARTs (from the nominal A + P/2) */
        r->lsum += rx_wrap(r, err + r->b - r->bnom);
        r->lcnt++;
        r->b = rx_wrap(r, r->bnom + (int32_t)(r->lsum / (int64_t)r->lcnt));
        return;
    }
    const int32_t s = err / (1 << RX_GAIN_SH);   /* common mode: both centres move */
    r->a = rx_wrap(r, r->a + s);
    r->b = rx_wrap(r, r->b + s);
}

/* Scan kept STARTs from r->i for a confirmed change away from class
 * `from` (the next kept START has the new class too, or there is none).
 * *t_old: in, the last `from` START known; out, the last one before the
 * flip (r->k_old its index, if seen here). Returns 1 with *bnd = t_old +
 * 12/fc and r->i = the first new-class START (not consumed); 0 if the
 * events end first. */
/* [D-S1.4] next kept START at or after i that is not weak: farther than
 * 5/32 P (2.5/fc) from its class centre (a split run's mid-chip START, or
 * noise; real STARTs sit within ~1.7/fc). Weak STARTs make no flip, cast
 * no vote and are not tracked. During SOF-0 learning no class-B START is
 * weak (the B centre is not known yet: skewed B STARTs may sit 2..3/fc off
 * the nominal A + P/2). */
static uint32_t RF_APP_RAMFUNC(rx_sure)(rx_t *r, uint32_t i, int *c, int32_t *e)
{
    for (i = rx_next(r, i); i < r->n; i = rx_next(r, i + 1u)) {
        *c = rx_class(r, r->ev[i].t, e);
        if ((r->learn && *c == 0) || (*e < 0 ? -*e : *e) <= r->weak)
            break;
    }
    return i;
}

/* Scan sure STARTs from r->i for a confirmed change away from class
 * `from`: `confirm` consecutive STARTs of the new class (or fewer when the
 * events end). *t_old: in, the last `from` START known; out, the last one
 * before the flip (r->k_old its index, if seen here). Returns 1 with *bnd =
 * t_old + 12/fc and r->i = the first new-class START (not consumed); 0 if
 * the events end first. */
static int rx_flip(rx_t *r, int from, uint32_t confirm, uint32_t cpf, uint32_t *t_old, uint32_t *bnd)
{
    int c;
    int32_t e;
    uint32_t k = rx_sure(r, r->i, &c, &e);
    while (k < r->n) {
        if (c == from) {
            rx_use(r, c, e);
            *t_old = r->ev[k].t;
            r->k_old = k;
            r->last[c] = *t_old;
            k = rx_sure(r, k + 1u, &c, &e);
            continue;
        }
        /* candidate: the next confirm - 1 sure STARTs must not be `from`.
         * [D-S1.5] with confirm > 2 (the first TR1 -> SOF flip), ONE
         * isolated `from` START after >= 2 new-class ones, followed by a
         * new-class one, is an outlier (not a flip back): before the B
         * centre is learned, skewed SOF-0 STARTs are often weak, and a
         * single late START (lost carrier edges + jitter) landing nearer A
         * would otherwise restart the count and move the SOF boundary
         * late by up to ~1.5 etu. */
        uint32_t k2 = k, got = 1u, skips = 0u;
        int c2 = c;
        int32_t e2 = e;
        while (got < confirm) {
            k2 = rx_sure(r, k2 + 1u, &c2, &e2);
            if (k2 >= r->n)
                break;
            if (c2 == from) {
                if (got >= 2u && skips == 0u) {
                    int c3;
                    int32_t e3;
                    const uint32_t k3 = rx_sure(r, k2 + 1u, &c3, &e3);
                    if (k3 < r->n && c3 != from) {
                        skips++;
                        k2 = k3;
                        c2 = c3;
                        e2 = e3;
                        got++;
                        continue;
                    }
                }
                break;
            }
            got++;
        }
        if (k2 < r->n && c2 == from) {
            k = k2;                   /* short run of the other class: ignored */
            c = c2;
            e = e2;
            continue;
        }
        r->i = k;
        *bnd = *t_old + 12u * cpf;
        return 1;
    }
    r->i = r->n;
    return 0;
}

/* consume kept STARTs with t < t1; the sure ones with t >= t0 vote */
static void rx_window(rx_t *r, uint32_t t0, uint32_t t1, uint32_t *ones, uint32_t *zeros)
{
    *ones = *zeros = 0u;
    int c;
    int32_t e;
    uint32_t k = rx_sure(r, r->i, &c, &e);
    while (k < r->n && (int32_t)(r->ev[k].t - t1) < 0) {
        const uint32_t t = r->ev[k].t;
        r->last[c] = t;
        if ((int32_t)(t - t0) >= 0) {
            rx_use(r, c, e);
            if (c)
                (*ones)++;
            else
                (*zeros)++;
        }
        k = rx_sure(r, k + 1u, &c, &e);
    }
    r->i = k;
}

/* time of the END closing the run of START k (dropout merges skipped);
 * t_k + gap if there is none (zero-length run) */
static uint32_t rx_run_end(const rx_t *r, uint32_t k, uint32_t gap)
{
    uint32_t j = k + 1u;
    while (j < r->n && !r->ev[j].start) {
        if (j + 1u < r->n && !rx_kept(r, j + 1u) && r->ev[j + 1u].start) {
            j += 2u;
            continue;
        }
        return r->ev[j].t;
    }
    return r->ev[k].t + gap;
}

static int32_t rx_in(uint32_t d, uint32_t lo, uint32_t hi)
{
    return (int32_t)d >= (int32_t)lo && (int32_t)d <= (int32_t)hi;
}

rf_status_t RF_APP_RAMFUNC(iso14b_rx_decode)(const iso14b_env_ev_t *ev, uint32_t n, const iso14b_rx_cfg_t *c,
                             uint8_t *wire, uint32_t max, uint32_t *len, iso14b_rx_info_t *info)
{
    iso14b_rx_info_t scratch;
    iso14b_rx_info_t *o = info ? info : &scratch;
    o->lock_cyc = o->sof_cyc = o->eof_cyc = o->sep_cyc = 0u;
    o->inverted = 0u;
    if (len)
        *len = 0u;
    if (ev == NULL || c == NULL || wire == NULL || len == NULL)
        return RF_PARAM;

    const uint32_t cpf = c->cycles_per_fc ? c->cycles_per_fc : (uint32_t)RF_SYS_PER_FC;
    /* The largest signed fixed-point intermediate is 5 * P * RX_F. */
    if (cpf > INT32_MAX / (5u * ISO14B_PHY_FS_NFC * RX_F))
        return RF_PARAM;
    const uint32_t gap = c->gap_cyc ? c->gap_cyc : ISO14B_ENV_GAP_NFC * cpf;
    const uint32_t L = c->lock_periods ? c->lock_periods : ISO14B_RX_LOCK_PERIODS;
    const uint32_t egt = c->egt_max_etu ? c->egt_max_etu : ISO14B_RX_EGT_MAX_ETU;
    const uint32_t P = ISO14B_PHY_FS_NFC * cpf;
    const uint32_t E = ISO14B_PHY_ETU_NFC * cpf;
    const uint32_t tol = 4u * cpf;
    const uint64_t max_gap = (uint64_t)egt * E + E / 2u;
    if (max_gap > INT32_MAX)
        return RF_PARAM;

    rx_t r;
    r.ev = ev;
    r.n = n;
    r.i = 0u;
    r.merge = 2u * cpf;
    r.spacing = P - tol;
    r.P = P;
    r.PF = (int32_t)P * RX_F;
    r.weak = (int32_t)(5u * P) * RX_F / 32;
    r.base = 0u;
    r.a = r.b = 0;
    r.last[0] = r.last[1] = 0u;
    r.k_old = 0u;
    r.learn = 0;
    r.lsum = 0;
    r.lcnt = 0u;

    /* ---- 2. lock: a chain of L periods, START -> START in P +- 4/fc ----
     * [D-S1.3] an interval of 2 P +- 4/fc (one START lost) counts as two
     * periods; a START off the chain's grid less than 2 P - 4/fc after its
     * last one (a split run's mid-chip START, noise) is skipped; only a
     * pause longer than 2 P + 4/fc restarts the chain (at that START). Phase A = the mean residue of the chain's
     * STARTs against the grid of its first START. */
    uint32_t first = rx_next(&r, 0u), prev = first, cnt = 0u, m = 1u;
    if (first >= n)
        return RF_NORESP;
    uint32_t grid = ev[first].t;
    int64_t sum = 0;
    for (uint32_t k = first; cnt < L;) {
        k = rx_next(&r, k + 1u);
        if (k >= n)
            return RF_NORESP;
        const int32_t iv = (int32_t)(ev[k].t - ev[prev].t);
        uint32_t step = 0u;
        if (iv < (int32_t)(P - tol))
            continue;                               /* too close to the chain end: skipped */
        if (iv <= (int32_t)(P + tol))
            step = 1u;
        else if (iv < (int32_t)(2u * P - tol))
            continue;                               /* between grid points: skipped */
        else if (iv <= (int32_t)(2u * P + tol))
            step = 2u;
        if (step) {
            cnt += step;
            grid += step * P;
            sum += (int64_t)(int32_t)(ev[k].t - grid) * RX_F;
            m++;
        } else {
            cnt = 0u;                               /* restart the chain here */
            first = k;
            grid = ev[k].t;
            sum = 0;
            m = 1u;
        }
        prev = k;
    }
    r.base = grid;
    r.a = rx_wrap(&r, (int32_t)(sum / (int64_t)m));
    r.b = rx_wrap(&r, r.a + r.PF / 2);
    r.bnom = r.b;
    o->lock_cyc = ev[first].t;
    r.i = prev + 1u;
    r.last[1] = ev[prev].t;
    r.k_old = prev;

    /* ---- 5. SOF: 1 -> 0 (9.5..11.5 etu) -> 1 (1.5..3.5 etu) -> start bit ---- */
    uint32_t told = ev[prev].t, b0, b1, b2;
    if (!rx_flip(&r, 1, 4u, cpf, &told, &b0))
        return RF_FRAMEERR;
    o->sof_cyc = b0;
    /* informative polarity: the last TR1 START's run is a double chip when
     * the STARTs mark load-off chips (dense comparator only) */
    o->inverted = (uint8_t)((int32_t)(rx_run_end(&r, r.k_old, gap) - gap - told) > (int32_t)(12u * cpf));

    r.learn = 1;
    told = b0 - 12u * cpf;
    if (!rx_flip(&r, 0, 2u, cpf, &told, &b1))
        return RF_FRAMEERR;
    r.learn = 0;
    if (!rx_in(b1 - b0, E * 19u / 2u, E * 23u / 2u))
        return RF_FRAMEERR;
    {
        int32_t s = r.b - r.a;
        while (s < 0)
            s += r.PF;
        while (s >= r.PF)
            s -= r.PF;
        o->sep_cyc = ((uint32_t)s + RX_F / 2u) / RX_F;
    }
    told = b1 - 12u * cpf;
    if (!rx_flip(&r, 1, 2u, cpf, &told, &b2))
        return RF_FRAMEERR;
    if (!rx_in(b2 - b1, E * 3u / 2u, E * 7u / 2u))
        return RF_FRAMEERR;

    /* ---- 6. characters ---- */
    uint32_t ts = b2, nb = 0u;
    const uint32_t guard = 16u * cpf;
    for (;;) {
        uint32_t bits = 0u;
        for (uint32_t i = 0; i < 10u; i++) {
            uint32_t ones, zeros;
            rx_window(&r, ts + i * E + guard, ts + (i + 1u) * E - guard, &ones, &zeros);
            if (ones == zeros) {
                *len = nb;
                return RF_FRAMEERR;           /* empty or tied window */
            }
            if (ones > zeros)
                bits |= 1u << i;
        }
        if (bits & 1u) {
            *len = nb;
            return RF_FRAMEERR;               /* start bit not 0 */
        }
        if (bits & 0x200u) {
            if (nb >= max) {
                *len = nb;
                return RF_OVERFLOW;
            }
            wire[nb++] = (uint8_t)(bits >> 1);
            /* next start-bit flip within egt_max + 1/2 etu of the stop end */
            told = r.last[1];
            uint32_t bn;
            if (!rx_flip(&r, 1, 2u, cpf, &told, &bn) ||
                (int32_t)(bn - (ts + 10u * E)) > (int32_t)max_gap) {
                *len = nb;
                return RF_FRAMEERR;
            }
            ts = bn;
            continue;
        }
        if (bits != 0u || nb == 0u) {
            *len = nb;
            return RF_FRAMEERR;               /* stop bit 0 inside a character, or no byte */
        }
        /* ---- 7. EOF: the 0 phase ends with the subcarrier (or the window) ---- */
        uint32_t t0 = r.last[0];
        const uint32_t pause = 2u * P + P / 4u;
        for (;;) {
            int c, c2;
            int32_t e, e2;
            const uint32_t k = rx_sure(&r, r.i, &c, &e);
            if (k >= n)
                break;                          /* window end */
            const uint32_t t = ev[k].t;
            if ((int32_t)(t - t0) > (int32_t)pause)
                break;                          /* subcarrier off */
            r.i = k + 1u;
            if (c == 0) {
                rx_use(&r, 0, e);
                t0 = t;
                continue;
            }
            const uint32_t k2 = rx_sure(&r, k + 1u, &c2, &e2);
            if (k2 < n && c2 == 1 && (int32_t)(ev[k2].t - t) <= (int32_t)pause) {
                *len = nb;
                return RF_FRAMEERR;             /* back to 1: not an EOF */
            }
            /* a lone class-A START: ignored */
        }
        /* [O-S1.10] >= 9.5 etu of 0 (§5.3 step 7; the 10 majority windows
         * alone accept a 0 phase that ends just after 9.125 etu): eof_cyc -
         * ts >= 9.5 etu - 1/fs. Both ends are +-P/2 estimates (which chip
         * parity the STARTs mark, and whether a carrier START follows the
         * EOF): a D-etu 0 phase measures D +- 8/fc (+- skew, jitter), so
         * 9.5 etu always passes, <= 9.25 etu always fails (>= 4/fc margin
         * each), 9.375 etu depends on that geometry. */
        if ((int32_t)(t0 + 12u * cpf - ts) < (int32_t)(E * 19u / 2u - P)) {
            *len = nb;
            return RF_FRAMEERR;
        }
        o->eof_cyc = t0 + 12u * cpf;
        *len = nb;
        return RF_OK;
    }
}

/* ============================== tag RX ============================== */

/* One-hot states, tested with '&': GCC turns a switch, or an if chain of
 * == / (1 << st) tests on a dense state number, into a jump table in flash
 * .rodata (-O2/-O3) or a libgcc __gnu_thumb1_case_* call (-Os), both
 * outside SRAM. */
enum {
    TD_HUNT = 1, TD_SOF_LO = 2, TD_SOF_HI = 4, TD_CHAR = 8, TD_GAP = 16, TD_EOF = 32,
    TD_DONE = 64, TD_ERR = 128
};
#define TD_FINAL ((uint32_t)TD_DONE | (uint32_t)TD_ERR)
_Static_assert(TD_HUNT == ISO14B_TAG_DEC_ST_HUNT, "iso14b_tag_dec_hunting() (D-S4.1) tests this value");

#define TD_E ISO14B_ETU_TICKS    /* 640 */

ISO14B_INLINE void td_err(iso14b_tag_dec_t *d, rf_status_t st)
{
    d->st = (uint8_t)TD_ERR;
    d->status = (uint8_t)st;
}

ISO14B_INLINE void td_char_start(iso14b_tag_dec_t *d, uint32_t t)
{
    d->st = (uint8_t)TD_CHAR;
    d->t_ref = t;
    d->nsamp = 0u;
    d->sreg = 0u;
}

/* all 10 samples of a character are in */
ISO14B_INLINE void td_char_end(iso14b_tag_dec_t *d)
{
    const uint32_t bits = d->sreg;
    if (bits & 1u) {
        td_err(d, RF_FRAMEERR);                    /* start bit not 0 */
    } else if (bits & 0x200u) {
        if (d->n >= d->max) {
            td_err(d, RF_OVERFLOW);
            return;
        }
        d->buf[d->n++] = (uint8_t)(bits >> 1);
        d->st = (uint8_t)TD_GAP;
        d->t_ref += 10u * TD_E;                    /* nominal end of the stop bit */
    } else if (bits == 0u && d->n != 0u) {
        d->st = (uint8_t)TD_EOF;                   /* low >= 9.5 etu at a character position */
        d->status = (uint8_t)RF_OK;
        d->eof_ev = 1u;
    } else {
        td_err(d, RF_FRAMEERR);
    }
}

/* the confirmed level d->lvl holds on [last transition, x]: resolve the
 * samples up to x and run the timeouts. O(1), no division. */
ISO14B_INLINE void td_advance(iso14b_tag_dec_t *d, uint32_t x)
{
    const int32_t dx = (int32_t)(x - d->t_ref);
    const uint32_t m = d->st;
    if (m & (uint32_t)TD_SOF_LO) {
        if (dx > (int32_t)(TD_E * 23u / 2u))
            d->st = (uint8_t)TD_HUNT;              /* too long for an SOF low */
    } else if (m & (uint32_t)TD_SOF_HI) {
        if (dx > (int32_t)(TD_E * 7u / 2u))
            d->st = (uint8_t)TD_HUNT;
    } else if (m & (uint32_t)TD_CHAR) {
        if (dx >= (int32_t)(TD_E / 2u)) {
            /* samples i with t_ref + 320 + 640 i <= x */
            uint32_t j;
            const uint32_t v = (uint32_t)dx - TD_E / 2u;
            if (v >= 9u * TD_E)
                j = 10u;
            else
                j = (((v >> 7) * 205u) >> 10) + 1u;   /* v / 640 + 1 (exact for v < 5760) */
            if (j > d->nsamp) {
                if (d->lvl)
                    d->sreg = (uint16_t)(d->sreg | ((1u << j) - (1u << d->nsamp)));
                d->nsamp = (uint8_t)j;
                if (j == 10u)
                    td_char_end(d);
            }
        }
    }
    if (d->st & (uint32_t)TD_GAP) {
        /* [D-RF.2] >=: high known through x means any fall is at >= x + 1,
         * which td_transition refuses once x - t_ref >= egt_lim; with '>' a
         * fall at exactly egt_lim + 1 raised its ERR only when confirmed
         * (not on the fall's own _edge call), so the engine could not re-feed
         * that fall and lost the frame it starts */
        if ((int32_t)(x - d->t_ref) >= (int32_t)d->egt_lim)
            td_err(d, RF_FRAMEERR);                /* no start bit / EOF in time */
    } else if (d->st & (uint32_t)TD_EOF) {
        if ((int32_t)(x - d->t_ref) > (int32_t)(12u * TD_E))
            td_err(d, RF_FRAMEERR);                /* no rise by 12 etu */
    }
}

/* a confirmed transition at t (d->lvl becomes `rise`) */
ISO14B_INLINE void td_transition(iso14b_tag_dec_t *d, uint32_t t, uint32_t rise)
{
    d->lvl = (uint8_t)rise;
    const int32_t dt = (int32_t)(t - d->t_ref);
    const uint32_t m = d->st;
    if (m & (uint32_t)TD_HUNT) {
        if (!rise) {
            d->st = (uint8_t)TD_SOF_LO;
            d->t_ref = t;
        }
    } else if (m & (uint32_t)TD_SOF_LO) {
        if (rise) {
            if (dt >= (int32_t)(TD_E * 19u / 2u) && dt <= (int32_t)(TD_E * 23u / 2u)) {
                d->st = (uint8_t)TD_SOF_HI;
                d->t_ref = t;
            } else {
                d->st = (uint8_t)TD_HUNT;
            }
        }
    } else if (m & (uint32_t)TD_SOF_HI) {
        if (!rise) {
            if (dt >= (int32_t)(TD_E * 3u / 2u) && dt <= (int32_t)(TD_E * 7u / 2u)) {
                td_char_start(d, t);              /* start bit of character 0 */
            } else {
                d->st = (uint8_t)TD_SOF_LO;       /* maybe a new SOF */
                d->t_ref = t;
            }
        }
    } else if (m & (uint32_t)TD_GAP) {
        if (!rise) {
            if (dt <= (int32_t)d->egt_lim)
                td_char_start(d, t);              /* start bit or EOF */
            else
                td_err(d, RF_FRAMEERR);
        }
    } else if (m & (uint32_t)TD_EOF) {
        if (rise) {
            d->st = (uint8_t)TD_DONE;
            d->t_rise = t;
        }
    }
}

ISO14B_INLINE iso14b_dec_res_t td_res(iso14b_tag_dec_t *d)
{
    if (d->eof_ev) {
        d->eof_ev = 0u;
        return ISO14B_DEC_EOF;
    }
    if (d->st & (uint32_t)TD_DONE)
        return ISO14B_DEC_DONE;
    if (d->st & (uint32_t)TD_ERR)
        return ISO14B_DEC_ERR;
    return ISO14B_DEC_MORE;
}

void RF_RAMFUNC(iso14b_tag_dec_start)(iso14b_tag_dec_t *d, const iso14b_tag_dec_cfg_t *c,
                                      uint8_t *buf, uint32_t max)
{
    uint32_t gap = ISO14B_TAG_ENV_GAP_TICKS, egt = ISO14B_TAG_RX_EGT_MAX_ETU;
    uint32_t spike = ISO14B_TAG_RX_SPIKE_TICKS;
    if (c != NULL) {
        if (c->gap_ticks)
            gap = c->gap_ticks;
        if (c->egt_max_etu)
            egt = c->egt_max_etu;
        if (c->spike_ticks)
            spike = c->spike_ticks;
    }
    d->buf = buf;
    d->max = buf != NULL ? max : 0u;
    d->n = 0u;
    d->gap = gap;
    d->egt_lim = egt * TD_E + TD_E / 2u;
    d->spike = spike;
    d->t_ref = d->t_pend = d->t_rise = 0u;
    d->sreg = 0u;
    d->st = (uint8_t)TD_HUNT;
    d->lvl = 1u;            /* [O-S1.8] assumed high: a START right after enable (carrier on) is no
                               change, a fall (also one re-fed after a DONE) starts a low */
    d->pend = 0u;
    d->nsamp = 0u;
    d->status = (uint8_t)RF_NORESP;
    d->eof_ev = 0u;
}

iso14b_dec_res_t RF_RAMFUNC(iso14b_tag_dec_edge)(iso14b_tag_dec_t *d, uint32_t t, bool rise)
{
    if ((d->st & TD_FINAL) != 0u)
        return td_res(d);
    const uint32_t r = rise ? 1u : 0u;
    if (d->pend) {
        if (r != d->lvl)
            return td_res(d);                     /* same kind as the pending edge: cannot happen */
        if ((uint32_t)(t - d->t_pend + 16u) < d->spike + 16u) {
            /* spike: both edges dropped, level unchanged. [O-S1.8 / 15693 S4] -16..spike-1, not
             * 0..spike-1: a high seen by one meter sample reports its fall (END - G_eff, quantised
             * 0..3 early) up to 6 ticks BEFORE its rise (START, 0..3 late); with the unsigned
             * 0..spike-1 window such a spike passed as a confirmed rise (SOF lost, or an EOF that
             * ended early: DONE with t_eof_rise before the real rise). A low >= G_eff (80) always
             * reports its rise >= 74 ticks after its fall, so the bias catches nothing else. */
            d->pend = 0u;
            td_advance(d, t - 1u);   /* t may be < t_pend: td_advance is monotone, a no-op then */
            return td_res(d);
        }
        td_transition(d, d->t_pend, r ^ 1u);      /* the pending edge lasted >= spike */
        d->pend = 0u;
        if ((d->st & TD_FINAL) != 0u)
            return td_res(d);
    } else if (r == d->lvl) {
        return td_res(d);                         /* no level change (start-up) */
    }
    td_advance(d, t - 1u);
    d->pend = 1u;
    d->t_pend = t;
    return td_res(d);
}

iso14b_dec_res_t RF_RAMFUNC(iso14b_tag_dec_idle)(iso14b_tag_dec_t *d, uint32_t now)
{
    if ((d->st & TD_FINAL) != 0u)
        return td_res(d);
    const uint32_t lag = ISO14B_TAG_DEC_LAG_TICKS;
    if (d->pend) {
        /* the edge that could still cancel it: a fall (reported gap late)
         * for a pending rise, a rise for a pending fall */
        const uint32_t dly = d->lvl ? lag : d->gap + lag;
        if ((int32_t)(now - dly - d->t_pend) < (int32_t)d->spike)
            return td_res(d);
        td_transition(d, d->t_pend, (uint32_t)d->lvl ^ 1u);
        d->pend = 0u;
        /* [D-S5.1] the samples after the confirmed edge are resolved by the
         * next call (_idle or _edge: both advance with the new level from
         * t_pend on, so the result is the same one call later). Confirm +
         * sample in one call cost 187 clk on the M0+ (m0sim S5), above the
         * §6.3 budget of 150 clk per call at 10·fc. */
        return td_res(d);
    }
    td_advance(d, now - (d->lvl ? d->gap + lag : lag));
    return td_res(d);
}

rf_status_t RF_RAMFUNC(iso14b_tag_dec_result)(const iso14b_tag_dec_t *d, uint32_t *len, uint32_t *t_eof_rise)
{
    if (len)
        *len = d->n;
    if (t_eof_rise)
        *t_eof_rise = (d->st & (uint32_t)TD_DONE) ? d->t_rise : 0u;
    if (d->st & ((uint32_t)TD_EOF | TD_FINAL))
        return (rf_status_t)d->status;
    return RF_NORESP;
}

/* ============================== tag TX ============================== */

#define CHIP_PAT1 0x55555555u   /* logic 1: even chips (k & 1 == 0) load on */
#define CHIP_PAT0 0xAAAAAAAAu   /* logic 0: the inverse */

typedef struct {
    uint32_t *w;
    uint32_t acc, pos;   /* pos = chip index; always even, so bit parity == chip parity */
} chip_emit_t;

/* append 32 chips (rw: bit 0 first, aligned to an even chip) */
ISO14B_INLINE void chip_put32(chip_emit_t *e, uint32_t rw)
{
    const uint32_t off = e->pos & 31u;
    e->acc |= rw << off;
    e->w[e->pos >> 5] = e->acc;
    e->acc = off ? rw >> (32u - off) : 0u;
    e->pos += 32u;
}

/* append cnt < 32 chips (rw bits >= cnt are 0) */
ISO14B_INLINE void chip_part(chip_emit_t *e, uint32_t rw, uint32_t cnt)
{
    const uint32_t off = e->pos & 31u;
    e->acc |= rw << off;
    if (off + cnt >= 32u) {
        e->w[e->pos >> 5] = e->acc;
        e->acc = rw >> (32u - off);              /* off > 0 here (cnt < 32) */
    }
    e->pos += cnt;
}

ISO14B_INLINE void chip_run(chip_emit_t *e, uint32_t pat, uint32_t cnt)
{
    while (cnt >= 32u) {
        chip_put32(e, pat);
        cnt -= 32u;
    }
    if (cnt != 0u)
        chip_part(e, pat & ((1u << cnt) - 1u), cnt);
}

uint32_t RF_RAMFUNC(iso14b_picc_chips)(const uint8_t *wire, size_t n, const iso14b_picc_tx_t *cfg,
                                       uint32_t *words, uint32_t max_words)
{
    if (wire == NULL || words == NULL || n == 0u || n > ISO14B_WIRE_MAX)
        return 0;
    uint32_t tr1 = ISO14B_PICC_TR1_CHIPS, sof0 = ISO14B_PICC_SOF0_CHIPS, sof1 = ISO14B_PICC_SOF1_CHIPS;
    uint32_t egt = ISO14B_PICC_EGT_CHIPS, eof = ISO14B_PICC_EOF_CHIPS, tail = ISO14B_PICC_TAIL_CHIPS;
    if (cfg != NULL) {
        if (cfg->tr1)
            tr1 = cfg->tr1;
        if (cfg->sof0)
            sof0 = cfg->sof0;
        if (cfg->sof1)
            sof1 = cfg->sof1;
        if (cfg->egt)
            egt = cfg->egt;
        if (cfg->eof)
            eof = cfg->eof;
        if (cfg->tail)
            tail = cfg->tail;
    }
    if (((tr1 | sof0 | sof1 | egt | eof | tail) & 1u) != 0u ||
        tr1 < ISO14B_PICC_TR1_MIN || tr1 > ISO14B_PICC_TR1_MAX ||
        sof0 < ISO14B_PICC_SOF0_MIN || sof0 > ISO14B_PICC_SOF0_MAX ||
        sof1 < ISO14B_PICC_SOF1_MIN || sof1 > ISO14B_PICC_SOF1_MAX ||
        egt > ISO14B_PICC_EGT_MAX ||
        eof < ISO14B_PICC_EOF_MIN || eof > ISO14B_PICC_EOF_MAX ||
        tail < 2u || tail > ISO14B_PICC_TAIL_MAX)
        return 0;
    const uint32_t nchips = tr1 + sof0 + sof1 + (uint32_t)n * (ISO14B_CHAR_CHIPS + egt) + eof + tail;
    if (((nchips + 31u) >> 5) > max_words)
        return 0;

    chip_emit_t e = { words, 0u, 0u };
    chip_run(&e, CHIP_PAT1, tr1);
    chip_run(&e, CHIP_PAT0, sof0);
    chip_run(&e, CHIP_PAT1, sof1);
    for (size_t i = 0; i < n; i++) {
        /* 10 bits x 16 chips = 5 x 32 chips: bits 2w, 2w+1 per word */
        const uint32_t v = ((uint32_t)wire[i] << 1) | 0x200u;
        for (uint32_t w = 0; w < 5u; w++) {
            const uint32_t lo = ((v >> (2u * w)) & 1u) ? (CHIP_PAT1 & 0xFFFFu) : (CHIP_PAT0 & 0xFFFFu);
            const uint32_t hi = ((v >> (2u * w + 1u)) & 1u) ? (CHIP_PAT1 & 0xFFFFu) : (CHIP_PAT0 & 0xFFFFu);
            chip_put32(&e, lo | (hi << 16));
        }
        chip_run(&e, CHIP_PAT1, egt);
    }
    chip_run(&e, CHIP_PAT0, eof);
    chip_run(&e, 0u, tail);
    if ((e.pos & 31u) != 0u)
        words[e.pos >> 5] = e.acc;
    return nchips;
}

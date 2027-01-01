// SPDX-License-Identifier: MIT
/* ISO/IEC 15693 PHY codec (iso15693_codec.h; docs/m2c-iso15693-design.md
 * §4.1, §5.2, §5.3, §6.3, §7.1). Written fresh from the ISO/IEC 15693-2
 * coding rules (VCD -> VICC: 100 % / 10 % ASK pulse position, 1-of-4 and
 * 1-of-256; VICC -> VCD: Manchester on one fc/32 subcarrier, high and low
 * data rate) and the rf2040 meter formats; contract §0: no donor, nothing
 * from GPL readers or any lib/rfal.
 *
 * SRAM placement (§1): iso15693_tag_dec_start/_edge/_idle/_result and
 * iso15693_vicc_chips are RF_RAMFUNC (no libc, no division by a
 * non-constant, callees static always-inline). The reader TX encoders run
 * from flash. The app places the START extractor and RX decoder in SRAM,
 * including both variants of the half-bit occupancy loop. */
#include "iso15693_codec.h"

/* helpers called from RF_RAMFUNC code must be inlined (a static function the
 * compiler keeps out of line would land in flash) */
#define ISO15693_INLINE static inline __attribute__((always_inline))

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

/* one 4-Q pause slot: the pause takes its first p units [O-S1.1] */
static void pcd_slot(pcd_emit_t *e, uint32_t p)
{
    pcd_run(e, 0, p);
    pcd_run(e, 1, ISO15693_Q_PER_SLOT - p);
}

/* EOF after the last symbol: 8 Q carrier up to the pause slot at 256/fc,
 * the slot, the terminator */
static void pcd_eof(pcd_emit_t *e, uint32_t p)
{
    pcd_run(e, 1, 2u * ISO15693_Q_PER_SLOT);
    pcd_slot(e, p);
    pcd_run(e, 1, ISO15693_PCD_TERM_Q);
}

static int pcd_pause_q(const iso15693_pcd_tx_t *cfg, uint32_t *p)
{
    *p = ISO15693_PCD_PAUSE_Q;
    if (cfg != NULL && cfg->pause_q)
        *p = cfg->pause_q;
    return *p >= ISO15693_PCD_PAUSE_Q_MIN && *p <= ISO15693_PCD_PAUSE_Q_MAX;
}

size_t iso15693_pcd_encode(const uint8_t *wire, size_t n, const iso15693_pcd_tx_t *cfg,
                           rf_action_t *out, size_t max)
{
    uint32_t p;
    if (wire == NULL || out == NULL || n == 0u || n > ISO15693_WIRE_MAX || !pcd_pause_q(cfg, &p))
        return 0;
    pcd_emit_t e = { out, max, 0u, -1, 0u, 0 };
    /* SOF: pause slots at 0 and 20 Q (640/fc), data from 32 Q */
    pcd_slot(&e, p);
    pcd_run(&e, 1, 16u);
    pcd_slot(&e, p);
    pcd_run(&e, 1, 8u);
    for (size_t i = 0; i < n; i++) {
        for (uint32_t k = 0; k < 4u; k++) {           /* least significant pair first */
            const uint32_t v = ((uint32_t)wire[i] >> (2u * k)) & 3u;
            pcd_run(&e, 1, 8u * v + 4u);               /* pause slot at 256 v + 128 /fc */
            pcd_slot(&e, p);
            pcd_run(&e, 1, 32u - 8u * v - 8u);
        }
    }
    pcd_eof(&e, p);
    pcd_flush(&e);
    return e.overflow ? 0 : e.n;
}

size_t iso15693_pcd_encode_eof(const iso15693_pcd_tx_t *cfg, rf_action_t *out, size_t max)
{
    uint32_t p;
    if (out == NULL || !pcd_pause_q(cfg, &p))
        return 0;
    uint32_t lead = ISO15693_PCD_EOF_LEAD_Q;
    if (cfg != NULL && cfg->lead_q)
        lead = cfg->lead_q;
    if (lead < ISO15693_PCD_EOF_LEAD_Q_MIN || lead > ISO15693_PCD_EOF_LEAD_Q_MAX)
        return 0;
    pcd_emit_t e = { out, max, 0u, -1, 0u, 0 };
    pcd_run(&e, 1, lead);
    pcd_slot(&e, p);
    pcd_run(&e, 1, ISO15693_PCD_TERM_Q);
    pcd_flush(&e);
    return e.overflow ? 0 : e.n;
}

size_t iso15693_pcd_encode256(const uint8_t *wire, size_t n, rf_action_t *out, size_t max)
{
    const uint32_t p = ISO15693_PCD_PAUSE_Q;
    if (wire == NULL || out == NULL || n == 0u || n > ISO15693_WIRE_MAX)
        return 0;
    pcd_emit_t e = { out, max, 0u, -1, 0u, 0 };
    /* SOF [std-check]: pause slots at 0 and 28 Q (896/fc), data from 32 Q */
    pcd_slot(&e, p);
    pcd_run(&e, 1, 24u);
    pcd_slot(&e, p);
    for (size_t i = 0; i < n; i++) {
        const uint32_t k = wire[i];
        pcd_run(&e, 1, 8u * k + 4u);                   /* pause slot at 256 k + 128 /fc */
        pcd_slot(&e, p);
        pcd_run(&e, 1, 2048u - 8u * k - 8u);
    }
    pcd_eof(&e, p);
    pcd_flush(&e);
    return e.overflow ? 0 : e.n;
}

uint32_t iso15693_pcd_tx_nfc(size_t n)
{
    if (n == 0u)
        return ISO15693_PCD_EOF_LEAD_Q * ISO15693_PCD_TX_UNIT_NFC +
               (ISO15693_Q_PER_SLOT + ISO15693_PCD_TERM_Q) * ISO15693_PCD_TX_UNIT_NFC;
    if (n > ISO15693_WIRE_MAX)
        return 0;
    return ISO15693_PHY_VCD_SOF_NFC + 4u * ISO15693_PHY_SYM4_NFC * (uint32_t)n +
           4u * ISO15693_PHY_SLOT_NFC;
}

/* ============================ reader RX ============================ */

uint32_t RF_APP_RAMFUNC(iso15693_rx_starts)(uint32_t *buf, uint32_t nwords, uint32_t count_cycles,
                            uint32_t off_start, uint32_t off_end, uint32_t merge_cyc)
{
    if (buf == NULL)
        return 0;
    rf_env_acc_t a;
    rf_env_acc_init(&a, count_cycles, off_start, off_end);
    uint32_t m = 0u, t_end = 0u;
    bool have_end = false;
    for (uint32_t i = 0; i < nwords; i++) {
        bool st;
        const uint32_t t = rf_env_acc_step(&a, buf[i], &st);
        if (!st) {
            t_end = t;
            have_end = true;
            continue;
        }
        if (have_end && (uint32_t)(t - t_end) < merge_cyc)
            continue;                                  /* split run: dropped */
        buf[m++] = t;                                  /* m <= i: in place is safe */
    }
    return m;
}

enum { HC_U = 0, HC_W = 1, HC_M = 2 };

typedef struct {
    const uint32_t *t;
    uint32_t n;
    uint32_t P;           /* 32/fc in clk */
    uint32_t half_min;
} rxd_t;

static uint32_t popc8(uint32_t m)
{
    uint32_t c = 0u;
    for (; m; m &= m - 1u)
        c++;
    return c;
}

/* One half whose slot 0 is centred at c: occupied-slot mask. *i: cursor (the
 * first START not before the window start, advanced past the window). esum /
 * ecnt (may be NULL): errors of the STARTs within +-P/4 of their slot centre. */
ISO15693_INLINE uint32_t rx_half(const rxd_t *r, uint32_t c, uint32_t *i, int32_t *esum, uint32_t *ecnt)
{
    const uint32_t P = r->P;
    const uint32_t w0 = c - P / 2u;
    uint32_t k = *i, mask = 0u, j = 0u, edge = w0 + P;
    while (k < r->n && (int32_t)(r->t[k] - w0) < 0)
        k++;
    int32_t es = 0;
    uint32_t ec = 0u;
    while (k < r->n && (int32_t)(r->t[k] - w0) < (int32_t)(8u * P)) {
        while ((int32_t)(r->t[k] - edge) >= 0) {
            j++;
            edge += P;
        }
        mask |= 1u << j;
        const int32_t e = (int32_t)(r->t[k] - (c + j * P));
        if (e <= (int32_t)(P / 4u) && e >= -(int32_t)(P / 4u)) {
            es += e;
            ec++;
        }
        k++;
    }
    *i = k;
    if (esum) {
        *esum = es;
        *ecnt = ec;
    }
    return mask;
}

static int rx_class(const rxd_t *r, uint32_t mask)
{
    const uint32_t o = popc8(mask);
    if (o >= r->half_min)
        return HC_M;
    return o <= 1u ? HC_U : HC_W;
}

/* any START at or after x */
static int rx_later(const rxd_t *r, uint32_t x)
{
    return r->n != 0u && (int32_t)(r->t[r->n - 1u] - x) >= 0;
}

static int32_t rx_wrap(int32_t x, int32_t P)
{
    while (x >= P / 2)
        x -= P;
    while (x < -(P / 2))
        x += P;
    return x;
}

rf_status_t RF_APP_RAMFUNC(iso15693_rx_decode)(const uint32_t *t, uint32_t n, const iso15693_rx_cfg_t *c,
                               uint8_t *wire, uint32_t max, uint32_t *len, iso15693_rx_info_t *info)
{
    iso15693_rx_info_t scratch;
    iso15693_rx_info_t *o = info ? info : &scratch;
    o->sof_cyc = o->eof_cyc = 0u;
    o->viol_bit = UINT32_MAX;
    o->starts = n;
    if (len)
        *len = 0u;
    if (t == NULL || c == NULL || wire == NULL || len == NULL)
        return RF_PARAM;

    const uint32_t cpf = c->cycles_per_fc ? c->cycles_per_fc : (uint32_t)RF_SYS_PER_FC;
    /* Every signed comparison spans at most the eight EOF halves. Bound
     * the phase sum too, even if every input edge contributed P/2. */
    if (cpf > INT32_MAX / (64u * ISO15693_PHY_FS_NFC) ||
        (uint64_t)n * (ISO15693_PHY_FS_NFC / 2u) * cpf > INT32_MAX)
        return RF_PARAM;
    rxd_t r;
    r.t = t;
    r.n = n;
    r.P = ISO15693_PHY_FS_NFC * cpf;
    r.half_min = c->half_min ? c->half_min : ISO15693_RX_HALF_MIN;
    const uint32_t L = c->lock_pulses ? c->lock_pulses : ISO15693_RX_LOCK_PULSES;
    const uint32_t P = r.P, tol = 6u * cpf;
    const int32_t Pi = (int32_t)P;

    /* ---- 2. lock [O-S1.2] ---- */
    if (n == 0u)
        return RF_NORESP;
    uint32_t first = 0u, prev = 0u, cnt = 1u, m = 0u, nres = 1u, best_chain = 1u;
    int32_t rsum = 0;                                  /* residues are < P/2, <= ~48 of them */
    for (uint32_t k = 1u; k < n && cnt < L; k++) {
        const int32_t iv = (int32_t)(t[k] - t[prev]);
        uint32_t step;
        if (iv < (int32_t)(P - tol))
            continue;                                  /* too close to the chain end: skipped */
        if (iv <= (int32_t)(P + tol))
            step = 1u;
        else if (iv < (int32_t)(2u * P - tol))
            continue;                                  /* between grid points: skipped */
        else if (iv <= (int32_t)(2u * P + tol))
            step = 2u;                                 /* one period missed */
        else {
            first = prev = k;                          /* restart the chain here */
            cnt = 1u;
            m = 0u;
            rsum = 0;
            nres = 1u;
            continue;
        }
        m += step;
        cnt += step;
        if (cnt > best_chain)
            best_chain = cnt;
        prev = k;
        rsum += rx_wrap((int32_t)(t[k] - (t[first] + m * P)), Pi);
        nres++;
    }
    if (cnt < L)
        return best_chain >= ISO15693_PHY_HALF_PERIODS ? RF_FRAMEERR : RF_NORESP;   /* [D-S1.1] */
    const uint32_t base = t[first] + (uint32_t)(rsum / (int32_t)nres);

    /* ---- 3. SOF anchor: template M M M U M ---- */
    static const int8_t ks[5] = { 0, 1, -1, 2, -2 };
    uint32_t O = base;
    int best = -1;
    for (uint32_t q = 0; q < 5u; q++) {
        const uint32_t Ok = base - (uint32_t)((int32_t)ks[q] * Pi);
        uint32_t i = 0u;
        int score = 0;
        for (uint32_t h = 0; h < 5u; h++) {
            const int occ = (int)popc8(rx_half(&r, Ok + 8u * h * P, &i, NULL, NULL));
            score += h == 3u ? 8 - occ : occ;
        }
        if (score > best) {
            best = score;
            O = Ok;
        }
    }
    uint32_t cur = 0u;
    for (uint32_t h = 0; h < 5u; h++) {
        const int cl = rx_class(&r, rx_half(&r, O + 8u * h * P, &cur, NULL, NULL));
        if (cl != (h == 3u ? HC_U : HC_M))
            return RF_FRAMEERR;
    }
    o->sof_cyc = O;

    /* ---- 4..7. halves, bits, EOF ---- */
    uint32_t cc = O + 40u * P;                         /* slot-0 centre of data half 0 */
    uint32_t nb = 0u, bit = 0u, acc = 0u;
    for (;;) {
        if ((bit & 7u) == 0u) {
            /* EOF: M U M M M, then three halves with <= 1 occupied slot [O-S1.4] */
            static const uint8_t eofp[8] = { HC_M, HC_U, HC_M, HC_M, HC_M, HC_U, HC_U, HC_U };
            uint32_t i = cur, h = 0u;
            for (; h < 8u; h++) {
                const int cl = rx_class(&r, rx_half(&r, cc + 8u * h * P, &i, NULL, NULL));
                if (cl != eofp[h])
                    break;
            }
            if (h == 8u) {
                *len = nb;
                if (nb == 0u)
                    return RF_FRAMEERR;                /* SOF + EOF, no byte */
                o->eof_cyc = cc + 39u * P + P / 2u;
                return RF_OK;
            }
            if (nb >= max) {
                *len = nb;
                return RF_OVERFLOW;
            }
        }
        int32_t e0, e1;
        uint32_t n0, n1;
        const int a = rx_class(&r, rx_half(&r, cc, &cur, &e0, &n0));
        const int b = rx_class(&r, rx_half(&r, cc + 8u * P, &cur, &e1, &n1));
        uint32_t v;
        int32_t es;
        uint32_t ec;
        if (a == HC_M && b != HC_M) {
            v = 0u;
            es = e0;
            ec = n0;
        } else if (b == HC_M && a != HC_M) {
            v = 1u;
            es = e1;
            ec = n1;
        } else {
            /* (M, M) / (W, W): both modulated; (U, U) / (U, W) / (W, U): neither [O-S1.3].
             * Either kind with no later START: truncated -> RF_FRAMEERR [D-S1.2, O-S1.5] */
            o->viol_bit = bit;
            *len = nb;
            return rx_later(&r, cc + 16u * P - P / 2u) ? RF_COLLISION : RF_FRAMEERR;
        }
        acc |= v << (bit & 7u);
        bit++;
        if ((bit & 7u) == 0u) {
            wire[nb++] = (uint8_t)acc;
            acc = 0u;
        }
        /* phase tracking: 1/4 of the M half's mean START error */
        int32_t adj = 0;
        if (ec != 0u)
            adj = es / (int32_t)(4u * ec);
        cc += 16u * P + (uint32_t)adj;
    }
}

/* ============================== tag RX ============================== */

/* One-hot states, tested with '&' (14B O-S1.6: a switch or a == chain on a
 * dense state number becomes a flash jump table or a __gnu_thumb1_case_*
 * call). */
enum {
    TD_HUNT = 1, TD_P0 = 2, TD_SOF2 = 4, TD_DATA = 8, TD_EOF = 16, TD_DONE = 32, TD_LONE = 64,
    TD_ERR = 128
};
#define TD_FINAL ((uint32_t)TD_DONE | (uint32_t)TD_LONE | (uint32_t)TD_ERR)
_Static_assert(ISO15693_TAG_DEC_ST_HUNT == (uint32_t)TD_HUNT &&
                   ISO15693_TAG_DEC_ST_IN_FRAME == ((uint32_t)TD_DATA | (uint32_t)TD_EOF),
               "[D-S4.1] the header's decoder-state values");

/* d->fl bits */
enum {
    TDF_EOFEV = 1,     /* EOF recognised, not yet returned */
    TDF_KNOWN = 2,     /* t_hi valid (set by the first call) [D-S1.3] */
    TDF_HIOK = 4,      /* HUNT: the carrier since t_hi already lasted LONE_LEAD */
    TDF_LONEOK = 8,    /* P0 / SOF2: the pause may be a lone EOF */
    TDF_ERRFALL = 16   /* ERR caused by the fall at t_fall [O-S1.11] */
};

#define TD_S     ISO15693_TAG_SLOT_TICKS        /* 640 */
#define TD_L4    ISO15693_TAG_SYM4_TICKS        /* 5120 */
#define TD_L256  ISO15693_TAG_SYM256_TICKS      /* 327680 */

ISO15693_INLINE void td_err(iso15693_tag_dec_t *d, rf_status_t st)
{
    d->st = (uint8_t)TD_ERR;
    d->status = (uint8_t)st;
}

/* ERR caused by the data fall at d->t_fall */
ISO15693_INLINE void td_ferr(iso15693_tag_dec_t *d)
{
    td_err(d, RF_FRAMEERR);
    d->fl = (uint8_t)(d->fl | TDF_ERRFALL);
}

/* the carrier before a fall at t qualifies it as a lone EOF [D-S1.3] */
ISO15693_INLINE void td_p0(iso15693_tag_dec_t *d, uint32_t t, uint32_t since, uint32_t hiok)
{
    d->st = (uint8_t)TD_P0;
    d->t_fall = t;
    uint32_t f = d->fl & ~(uint32_t)TDF_LONEOK;
    if (hiok || (int32_t)(t - since) >= (int32_t)ISO15693_TAG_LONE_LEAD_TICKS)
        f |= TDF_LONEOK;
    d->fl = (uint8_t)f;
}

/* HUNT: the carrier starts (again) at t */
ISO15693_INLINE void td_hunt(iso15693_tag_dec_t *d, uint32_t t)
{
    d->st = (uint8_t)TD_HUNT;
    d->t_hi = t;
    d->fl = (uint8_t)(d->fl & ~(uint32_t)TDF_HIOK);
}

ISO15693_INLINE void td_store(iso15693_tag_dec_t *d, uint32_t byte)
{
    if (d->n >= d->max) {
        td_err(d, RF_OVERFLOW);
        return;
    }
    d->buf[d->n++] = (uint8_t)byte;
}

/* s = round(pos / 640) without a division, pos <= L + tol_max: q = (pos + 320) / 128,
 * s = q / 5. [D-S5.2] no +-1 correction: q * 52429 >> 18 = floor(q / 5) for q <= 2566
 * and floor(floor(x / 128) / 5) = floor(x / 640), so s = floor((pos + 320) / 640) is
 * already round(pos / 640) and pos - 640 s lies in -320 .. 319 (the correction §6.3
 * lists could never fire; removed for the 200-clk budget at 10·fc) */
ISO15693_INLINE uint32_t td_slot(uint32_t pos)
{
    return (((pos + TD_S / 2u) >> 7) * 52429u) >> 18;
}

/* |r| <= tol as one unsigned compare (r in -640 .. 639, tol < 640) */
ISO15693_INLINE bool td_within(int32_t r, uint32_t tol)
{
    return (uint32_t)(r + (int32_t)tol) <= 2u * tol;
}

/* an even slot s: EOF (s = 2 at a byte boundary with >= 1 byte) or ERR */
ISO15693_INLINE void td_even(iso15693_tag_dec_t *d, uint32_t s)
{
    if (s == 2u && d->k == 0u && d->n != 0u) {
        d->st = (uint8_t)TD_EOF;                   /* bytes final */
        d->status = (uint8_t)RF_OK;
        d->fl = (uint8_t)(d->fl | TDF_EOFEV);
    } else {
        td_ferr(d);                                /* even s != 2, EOF mid-byte or with no byte */
    }
}

/* a data-phase fall at t (DATA): position, value, EOF. [D-S5.2] one path per
 * coding (the 1-of-4 one carries no 1-of-256 tests); same decisions as §6.3 */
ISO15693_INLINE void td_data_fall(iso15693_tag_dec_t *d, uint32_t t)
{
    const uint32_t pos = t - d->g;
    d->t_fall = t;
    if (d->coding) {                               /* 1-of-4 */
        const uint32_t tol = d->tol4;
        if (pos > TD_L4 + tol) {                   /* also pos < 0: it wraps above L + tol */
            td_ferr(d);                            /* before the multiply: q <= 2566 */
            return;
        }
        const uint32_t s = td_slot(pos);
        if (!td_within((int32_t)(pos - TD_S * s), tol)) {
            td_ferr(d);
            return;
        }
        if ((s & 1u) == 0u) {
            td_even(d, s);
            return;
        }
        if (s > 7u) {
            td_ferr(d);
            return;
        }
        d->acc = (uint8_t)(d->acc | (((s - 1u) >> 1) << (2u * d->k)));   /* least significant pair first */
        if (++d->k == 4u) {
            d->k = 0u;
            td_store(d, d->acc);
            d->acc = 0u;
        }
        d->g = t - TD_S * s + TD_L4;               /* re-anchor, gain 1 */
        return;
    }
    if (pos > TD_L256 + d->tolfar) {               /* 1-of-256; also pos < 0 */
        td_ferr(d);
        return;
    }
    uint32_t s = td_slot(pos);
    int32_t r = (int32_t)(pos - TD_S * s);
    if (s >= 4u && (s & 1u) == 0u) {               /* s >= 4: only odd slots are valid */
        if (r >= 0) {
            s++;
            r -= (int32_t)TD_S;
        } else {
            s--;                                   /* may land on s = 3: near rule below */
            r += (int32_t)TD_S;
        }
    }
    /* [O-S1.10] the slot decides: s <= 3 (EOF s = 2 meets data s = 1, 3) tol256 on
     * both sides, odd s >= 5 tol256_far: the accepted ranges are intervals */
    if (!td_within(r, s <= 3u ? d->tol256 : d->tolfar)) {
        td_ferr(d);
        return;
    }
    if ((s & 1u) == 0u) {
        td_even(d, s);
        return;
    }
    if (s > 511u) {
        td_ferr(d);
        return;
    }
    td_store(d, (s - 1u) >> 1);
    d->g = t - TD_S * s + TD_L256;                 /* re-anchor, gain 1 */
}

/* the confirmed level d->lvl holds on [last transition, x]: timeouts */
ISO15693_INLINE void td_advance(iso15693_tag_dec_t *d, uint32_t x)
{
    const uint32_t m = d->st;
    if (!d->lvl) {
        if ((m & ((uint32_t)TD_P0 | TD_DATA | TD_EOF)) != 0u &&
            (int32_t)(x - d->t_fall) > (int32_t)d->pmax) {
            if (m & (uint32_t)TD_P0)
                d->st = (uint8_t)TD_HUNT;          /* [O-S1.7] field gap before any frame */
            else
                td_err(d, RF_FRAMEERR);            /* field gap */
        }
        return;
    }
    if (m & (uint32_t)TD_SOF2) {
        if ((int32_t)(x - d->t_fall) >= (int32_t)ISO15693_TAG_LONE_QUIET_TICKS) {
            if (d->fl & TDF_LONEOK) {
                d->st = (uint8_t)TD_LONE;          /* no further pause: a lone EOF [D-S1.3] */
                d->status = (uint8_t)RF_OK;
            } else {
                td_hunt(d, d->t_rise);             /* too little carrier before it: not a lone EOF */
            }
        }
    } else if (m & (uint32_t)TD_HUNT) {
        if ((int32_t)(x - d->t_hi) >= (int32_t)ISO15693_TAG_LONE_LEAD_TICKS)
            d->fl = (uint8_t)(d->fl | TDF_HIOK);   /* sticky: no wrap of x - t_hi later */
    } else if (m & (uint32_t)TD_DATA) {
        const uint32_t lim = d->coding ? TD_L4 + d->tol4 : TD_L256 + d->tolfar;
        if ((int32_t)(x - d->g) > (int32_t)lim)
            td_err(d, RF_FRAMEERR);                /* missing symbol */
    }
}

/* a confirmed transition at t (d->lvl becomes `rise`) */
ISO15693_INLINE void td_transition(iso15693_tag_dec_t *d, uint32_t t, uint32_t rise)
{
    d->lvl = (uint8_t)rise;
    const uint32_t m = d->st;
    const uint32_t w = t - d->t_fall;                  /* rise: the pause width */
    if (m & (uint32_t)TD_HUNT) {
        if (!rise)
            td_p0(d, t, d->t_hi, d->fl & TDF_HIOK);
        else
            td_hunt(d, t);                         /* the end of a field gap */
    } else if (m & (uint32_t)TD_P0) {
        if (rise) {
            if (w > d->pmax) {
                td_hunt(d, t);
            } else {
                d->st = (uint8_t)TD_SOF2;
                d->t_rise = t;
            }
        }
    } else if (m & (uint32_t)TD_SOF2) {
        if (!rise) {
            const int32_t a4 = (int32_t)(w - ISO15693_TAG_SOF2_4_TICKS);
            const int32_t a256 = (int32_t)(w - ISO15693_TAG_SOF2_256_TICKS);
            if (a4 <= (int32_t)d->tol4 && a4 >= -(int32_t)d->tol4) {
                d->coding = 4u;
            } else if (a256 <= (int32_t)d->tol256 && a256 >= -(int32_t)d->tol256) {
                d->coding = 0u;
            } else {
                td_p0(d, t, d->t_rise, 0u);        /* not an SOF: this pause may start one */
                return;
            }
            d->st = (uint8_t)TD_DATA;
            d->g = d->t_fall + ISO15693_TAG_ORIGIN_TICKS;
            d->t_fall = t;
            d->k = 0u;
            d->acc = 0u;
        }
    } else if (m & (uint32_t)TD_DATA) {
        if (rise) {
            if (w > d->pmax)
                td_err(d, RF_FRAMEERR);
        } else {
            td_data_fall(d, t);
        }
    } else if (m & (uint32_t)TD_EOF) {
        if (rise) {
            if (w > d->pmax) {
                td_err(d, RF_FRAMEERR);
            } else {
                d->st = (uint8_t)TD_DONE;
                d->t_rise = t;
            }
        }
    }
}

ISO15693_INLINE iso15693_dec_res_t td_res(iso15693_tag_dec_t *d)
{
    if (d->fl & TDF_EOFEV) {
        d->fl = (uint8_t)(d->fl & ~(uint32_t)TDF_EOFEV);
        return ISO15693_DEC_EOF;
    }
    const uint32_t m = d->st;
    if (m & (uint32_t)TD_DONE)
        return ISO15693_DEC_DONE;
    if (m & (uint32_t)TD_LONE)
        return ISO15693_DEC_LONE_EOF;
    if (m & (uint32_t)TD_ERR)
        return ISO15693_DEC_ERR;
    return ISO15693_DEC_MORE;
}

void RF_RAMFUNC(iso15693_tag_dec_start)(iso15693_tag_dec_t *d, const iso15693_tag_dec_cfg_t *c,
                                        uint8_t *buf, uint32_t max)
{
    uint32_t gap = ISO15693_TAG_ENV_GAP_TICKS, t4 = ISO15693_TAG_TOL4_TICKS;
    uint32_t t256 = ISO15693_TAG_TOL256_TICKS, tfar = ISO15693_TAG_TOL256_FAR_TICKS;
    uint32_t spike = ISO15693_TAG_SPIKE_TICKS, pmax = ISO15693_TAG_PAUSE_MAX_TICKS;
    if (c != NULL) {
        if (c->gap_ticks)
            gap = c->gap_ticks;
        if (c->tol4_ticks)
            t4 = c->tol4_ticks;
        if (c->tol256_ticks)
            t256 = c->tol256_ticks;
        if (c->tol256_far_ticks)
            tfar = c->tol256_far_ticks;
        if (c->spike_ticks)
            spike = c->spike_ticks;
        if (c->pause_max_ticks)
            pmax = c->pause_max_ticks;
    }
    d->buf = buf;
    d->max = buf != NULL ? max : 0u;
    d->n = 0u;
    d->gap = gap;
    d->tol4 = t4;
    d->tol256 = t256;
    d->tolfar = tfar;
    d->spike = spike;
    d->pmax = pmax;
    d->t_fall = d->t_rise = d->g = d->t_pend = d->t_hi = 0u;
    d->st = (uint8_t)TD_HUNT;
    d->lvl = 1u;            /* assumed high (carrier): a START right after enable is no change */
    d->pend = 0u;
    d->status = (uint8_t)RF_NORESP;
    d->fl = 0u;
    d->coding = 4u;
    d->k = 0u;
    d->acc = 0u;
}

iso15693_dec_res_t RF_RAMFUNC(iso15693_tag_dec_edge)(iso15693_tag_dec_t *d, uint32_t t, bool rise)
{
    if ((d->st & TD_FINAL) != 0u)
        return td_res(d);
    if ((d->fl & TDF_KNOWN) == 0u) {
        d->fl = (uint8_t)(d->fl | TDF_KNOWN);         /* [D-S1.3] carrier seen from here on */
        d->t_hi = t;
    }
    const uint32_t r = rise ? 1u : 0u;
    if (d->pend) {
        if (r != d->lvl)
            return td_res(d);                         /* same kind as the pending edge: cannot happen */
        if ((uint32_t)(t - d->t_pend + 16u) < d->spike + 16u) {
            /* spike: both edges dropped, level unchanged. [O-S1.8] -16..spike-1:
             * a one-edge high reports its fall (END - G, quantised 0..3 early)
             * up to 3 ticks BEFORE its rise (START, 0..3 late) */
            d->pend = 0u;
            td_advance(d, t - 1u);
            return td_res(d);
        }
        if (r != 0u && (d->st & (uint32_t)TD_DATA) != 0u) {
            /* [D-S5.1] this rise confirms a pending data fall: td_transition's
             * DATA fall step without its state dispatch, then td_advance's only
             * check at this level (the pause length; the state is DATA or EOF
             * after the step) and the rise becomes the pending edge, exactly as
             * the general path below. <= 200 clk per call at 10·fc (§6.3, m0sim
             * S5: 81/fc pauses on a slow comparator put the rise before _idle
             * confirmed the fall). */
            const uint32_t tf = d->t_pend;
            d->lvl = 0u;
            td_data_fall(d, tf);                      /* sets t_fall = tf */
            if ((int32_t)(t - 1u - tf) > (int32_t)d->pmax && (d->st & TD_FINAL) == 0u)
                td_err(d, RF_FRAMEERR);               /* field gap */
            d->t_pend = t;                            /* pend stays 1; unused once final */
            return td_res(d);
        }
        td_transition(d, d->t_pend, r ^ 1u);          /* the pending edge lasted >= spike */
        d->pend = 0u;
        if ((d->st & TD_FINAL) != 0u)
            return td_res(d);
    } else if (r == d->lvl) {
        if (r != 0u && (d->st & (uint32_t)TD_HUNT) != 0u)
            td_hunt(d, t);                            /* started inside a pause: the carrier starts here */
        return td_res(d);                             /* no level change (start-up) */
    }
    td_advance(d, t - 1u);
    if ((d->st & TD_FINAL) != 0u)
        return td_res(d);                             /* deadline before t: edge not consumed */
    d->pend = 1u;
    d->t_pend = t;
    return td_res(d);
}

iso15693_dec_res_t RF_RAMFUNC(iso15693_tag_dec_idle)(iso15693_tag_dec_t *d, uint32_t now)
{
    if ((d->st & TD_FINAL) != 0u)
        return td_res(d);
    const uint32_t lag = ISO15693_TAG_DEC_LAG_TICKS;
    if ((d->fl & TDF_KNOWN) == 0u) {
        d->fl = (uint8_t)(d->fl | TDF_KNOWN);         /* [D-S1.3] no fall seen up to here */
        d->t_hi = now - d->gap - lag;
    }
    if (d->pend) {
        /* the edge that could still cancel it: a fall (reported gap late) for
         * a pending rise, a rise for a pending fall */
        const uint32_t dly = d->lvl ? lag : d->gap + lag;
        if ((int32_t)(now - dly - d->t_pend) < (int32_t)d->spike)
            return td_res(d);
        d->pend = 0u;
        if ((d->st & (uint32_t)TD_DATA) != 0u && d->lvl != 0u) {
            /* [D-S5.1] a confirmed data fall: td_transition's DATA fall step
             * without its state dispatch, and no td_advance in this call. The
             * only timeout it could see up to `now` is the pause length (field
             * gap, > pause_max after this fall), which the next call, _idle or
             * _edge, checks from the same t_fall: the decode is identical one
             * call later. <= 200 clk per call at 10·fc (§6.3, m0sim S5). */
            d->lvl = 0u;
            td_data_fall(d, d->t_pend);
            return td_res(d);
        }
        td_transition(d, d->t_pend, (uint32_t)d->lvl ^ 1u);
        if ((d->st & TD_FINAL) != 0u)
            return td_res(d);
    }
    td_advance(d, now - (d->lvl ? d->gap + lag : lag));
    return td_res(d);
}

bool RF_RAMFUNC(iso15693_tag_dec_err_fall)(const iso15693_tag_dec_t *d, uint32_t *t)
{
    if ((d->st & (uint32_t)TD_ERR) == 0u || (d->fl & TDF_ERRFALL) == 0u)
        return false;
    if (t)
        *t = d->t_fall;
    return true;
}

rf_status_t RF_RAMFUNC(iso15693_tag_dec_result)(const iso15693_tag_dec_t *d, uint32_t *len,
                                                uint32_t *t_eof_rise, uint8_t *coding)
{
    if (len)
        *len = d->n;
    if (t_eof_rise)
        *t_eof_rise = (d->st & ((uint32_t)TD_DONE | (uint32_t)TD_LONE)) ? d->t_rise : 0u;
    if (coding)
        *coding = d->coding;
    if (d->st & ((uint32_t)TD_EOF | TD_FINAL))
        return (rf_status_t)d->status;
    return RF_NORESP;
}

/* ============================== tag TX ============================== */

#define FS32  0x55555555u   /* 16 fs periods: chips (1, 0) x 16 */
#define FS16  0x00005555u   /* 8 fs, then 8 nc */
#define NC16  0x55550000u   /* 8 nc, then 8 fs */

/* w[0 .. n) = v. [O-S1.9] The empty asm hides v from the optimiser: GCC
 * turns a loop storing a constant with equal bytes (0, 0x55555555) into a
 * memset call, which is flash libc (check_ramfunc failure at -O2/-Os/-O3). */
ISO15693_INLINE uint32_t *chip_fill(uint32_t *w, uint32_t n, uint32_t v)
{
    __asm__("" : "+r"(v));
    for (uint32_t i = 0; i < n; i++)
        w[i] = v;
    return w + n;
}

uint32_t RF_RAMFUNC(iso15693_vicc_chips)(const uint8_t *wire, size_t n, bool low_rate,
                                         uint32_t *words, uint32_t max_words)
{
    if (wire == NULL || words == NULL || n == 0u ||
        n > (low_rate ? ISO15693_VICC_WIRE_MAX_LOW : ISO15693_VICC_WIRE_MAX))
        return 0;
    const uint32_t nchips = ISO15693_VICC_CHIPS(n, low_rate);
    const uint32_t nw = (nchips + 31u) >> 5;
    if (nw > max_words)
        return 0;
    uint32_t *w = words;
    if (!low_rate) {
        /* SOF: 24 nc, 24 fs, 8 nc, 8 fs (128 chips) */
        w[0] = 0u;
        w[1] = NC16;
        w[2] = FS32;
        w[3] = NC16;
        w += 4;
        for (size_t i = 0; i < n; i++) {
            const uint32_t b = wire[i];
            for (uint32_t k = 0; k < 8u; k++)
                *w++ = ((b >> k) & 1u) ? NC16 : FS16;  /* 1 = 8 nc + 8 fs, 0 = 8 fs + 8 nc */
        }
        /* EOF: 8 fs, 8 nc, 24 fs (80 chips), tail load off */
        w[0] = FS16;
        w[1] = FS32;
        w[2] = FS16;
        w += 3;
    } else {
        /* SOF x 4: 96 nc, 96 fs, 32 nc, 32 fs (512 chips) */
        w = chip_fill(w, 6u, 0u);
        w = chip_fill(w, 6u, FS32);
        w = chip_fill(w, 2u, 0u);
        w = chip_fill(w, 2u, FS32);
        for (size_t i = 0; i < n; i++) {
            const uint32_t b = wire[i];
            for (uint32_t k = 0; k < 8u; k++) {
                const uint32_t a = ((b >> k) & 1u) ? 0u : FS32;   /* first half: fs for a 0 */
                w[0] = a;
                w[1] = a;
                w[2] = a ^ FS32;
                w[3] = a ^ FS32;
                w += 4;
            }
        }
        /* EOF x 4: 32 fs, 32 nc, 96 fs (320 chips) */
        w = chip_fill(w, 2u, FS32);
        w = chip_fill(w, 2u, 0u);
        w = chip_fill(w, 6u, FS32);
    }
    chip_fill(w, (uint32_t)(words + nw - w), 0u);     /* tail: load off */
    return nchips;
}

// SPDX-License-Identifier: MIT
/* Tag-RX decode: qualified-pause timestamps -> ISO/IEC 14443-2 Type A
 * PCD->PICC modified-Miller framed bits (docs/m2a-design.md §4; contract in
 * tag_rx_decode.h). Written fresh from ISO/IEC 14443-2 (§8.1.3 PCD->PICC
 * bit coding: X = pause in the 2nd half of the bit, Y = no pause, Z = pause
 * at the start; logic 1 = X, logic 0 = Z except Y after a 1; SOF = Z;
 * EOF = logic 0 followed by Y) and behaviors.md §6.1.
 *
 * Runs from SRAM on the firmware build (RF_RAMFUNC): no libc, no division,
 * no 64-bit arithmetic (would call libgcc helpers in flash), every helper is
 * always-inlined, every loop is bounded by n or max_bits.
 *
 * Lattice: half-bit H = 64/fc = 64 * ticks_per_fc ticks. The half index of
 * pause i is k_i = k_{i-1} + q_i with q_i = round(d_i / H), d_i = t_i - t_prev
 * (previous ACCEPTED pause, modulo 2^32), rounding half up; the deviation
 * |d_i - q_i * H| must be <= tol. lattice_round() computes q and the
 * deviation by binary shift/compare long division (exact for every uint32
 * d and every H = 64 * tpf with 1 <= tpf <= TPF_MAX; exhaustively checked in
 * tests/host/test_tag_rx_decode.c).
 *
 * Diagnostics in *info beyond the header contract:
 *   - RF_FRAMEERR: nbits / last_bit_one describe the slots decoded BEFORE
 *     the offending pause (that last slot may have been the EOF); npauses
 *     and last_pause_tick include the offending pause; violations = 1 for a
 *     strict-mode coding-rule failure.
 *   - RF_PARAM because the frame is longer than max_bits: nbits = the full
 *     decoded length (> max_bits), only bits [0, max_bits) were written.
 *   - RF_NORESP: SOF only (after merging) or SOF+EOF; nbits = 0.
 * Other RF_PARAM causes (NULL t/bits_out, ticks_per_fc > TPF_MAX, a frame
 * so long that the half index overflows 32 bits) leave nbits at what was
 * decoded so far. NULL pointers are checked before n == 0. c == NULL means
 * all defaults. */
#include "tag_rx_decode.h"

#if defined(__GNUC__)
#define TRX_INLINE static inline __attribute__((always_inline))
#else
#define TRX_INLINE static inline
#endif

/* Largest supported ticks_per_fc: keeps H = 64 * tpf <= 2^26, so 8 * H and
 * the long-division operands fit in uint32. Real value: 5. */
#define TPF_MAX (1u << 20)

/* q = round(d / h) (ties up), *dev = |d - q * h|. h = 64 * tpf, 64 <= h <=
 * 2^26. Restoring binary division: bit j of floor(d / h) is set iff the
 * remainder r satisfies r >= h << j, tested overflow-free as (r >> j) >= h.
 * floor(d / h) < 2^32 / 64 = 2^26, so bits 25..0 suffice; for d < 8h (every
 * legal in-frame gap, <= 4.5 halves) only bits 2..0 are tested. */
TRX_INLINE uint32_t lattice_round(uint32_t d, uint32_t h, uint32_t *dev)
{
    uint32_t r = d, q = 0;
    uint32_t j = (d < (h << 3)) ? 3u : 26u;
    while (j-- > 0u) {
        if ((r >> j) >= h) {
            r -= h << j;          /* h << j <= r: no overflow */
            q |= 1u << j;
        }
    }
    /* now r = d - q * h, 0 <= r < h */
    if (r >= (h >> 1)) {
        *dev = h - r;
        return q + 1u;
    }
    *dev = r;
    return q;
}

TRX_INLINE void put_bit(uint8_t *b, uint32_t i, uint32_t v)
{
    uint8_t m = (uint8_t)(1u << (i & 7u));
    if (v)
        b[i >> 3] |= m;
    else
        b[i >> 3] &= (uint8_t)~m;
}

rf_status_t RF_RAMFUNC(rf_tag14a_decode)(const uint32_t *t, uint32_t n, const rf_tag14a_cfg_t *c,
                                         uint8_t *bits_out, uint32_t max_bits,
                                         rf_tag14a_info_t *info)
{
    rf_tag14a_info_t scratch;
    rf_tag14a_info_t *o = info ? info : &scratch;
    o->nbits = 0u;
    o->last_bit_one = false;
    o->sof_tick = 0u;
    o->last_pause_tick = 0u;
    o->npauses = 0u;
    o->violations = 0u;

    if (t == NULL || bits_out == NULL)
        return RF_PARAM;

    uint32_t tpf = RF_TAG_TICKS_PER_FC, merge = 0u, tol = 0u, flags = 0u;
    if (c != NULL) {
        if (c->ticks_per_fc != 0u)
            tpf = c->ticks_per_fc;
        merge = c->merge_ticks;
        tol = c->tol_ticks;
        flags = c->flags;
    }
    if (tpf > TPF_MAX)
        return RF_PARAM;
    if (merge == 0u)
        merge = RF_TAG14A_MERGE_NFC * tpf;
    if (tol == 0u)
        tol = 16u * tpf;
    const uint32_t h = tpf << 6;   /* half-bit, ticks */
    const bool lenient = (flags & RF_TAG14A_LENIENT) != 0u;

    if (n == 0u)
        return RF_NORESP;

    o->sof_tick = t[0];
    o->last_pause_tick = t[0];
    o->npauses = 1u;

    uint32_t k = 0u;         /* half index of the previous accepted pause (SOF = 0) */
    uint32_t slot = 0u;      /* its bit slot (k >> 1); data slots are 1.. */
    uint32_t cur_one = 0u;   /* logic value of slot `slot` (SOF = 0) */
    uint32_t pen_one = 0u;   /* logic value of slot `slot - 1` */
    uint32_t viol = 0u;
    uint32_t t_prev = t[0];
    rf_status_t st = RF_OK;

    for (uint32_t i = 1u; i < n; i++) {
        uint32_t d = t[i] - t_prev;           /* modulo 2^32 */
        if (d < merge)
            continue;                         /* same (split) pause: drop */
        o->npauses++;
        o->last_pause_tick = t[i];

        uint32_t dev;
        uint32_t q = lattice_round(d, h, &dev);
        if (dev > tol) {                      /* off the half-bit lattice */
            st = RF_FRAMEERR;
            goto out_err;
        }
        if (q > 0xFFFFFFFFu - k) {            /* > 2^31 slots: certainly too long */
            st = RF_PARAM;
            goto out_err;
        }
        uint32_t kn = k + q;
        uint32_t s = kn >> 1;
        if (s == slot) {                      /* two pauses in one slot (or same point) */
            st = RF_FRAMEERR;
            goto out_err;
        }
        uint32_t one = kn & 1u;               /* odd half: X (1); even: Z (0) */

        /* slots slot+1 .. s-1 carry no pause: Y (logic 0) */
        uint32_t m = s - slot - 1u;
        if (m != 0u) {
            /* a Y is legal only directly after a 1 (ISO: "0 after 1 = Y") */
            uint32_t v = cur_one ? m - 1u : m;
            if (v != 0u) {
                if (!lenient) {
                    viol++;
                    st = RF_FRAMEERR;
                    goto out_err;
                }
                viol += v;
            }
            uint32_t end = s - 1u;            /* data index of slot s is s-1 */
            if (end > max_bits)
                end = max_bits;
            for (uint32_t b = slot; b < end; b++)   /* bounded by max_bits overall */
                put_bit(bits_out, b, 0u);
            pen_one = 0u;
        } else {
            pen_one = cur_one;
        }
        /* Z after a 1 violates "0 after 1 = Y" (also for the EOF's logic 0) */
        if (!one && pen_one) {
            if (!lenient) {
                viol++;
                st = RF_FRAMEERR;
                goto out_err;
            }
            viol++;
        }
        if (s - 1u < max_bits)
            put_bit(bits_out, s - 1u, one);
        cur_one = one;
        slot = s;
        k = kn;
        t_prev = t[i];
    }

    o->violations = viol;
    /* Last pause odd (X in slot S): data = slots 1..S, EOF = Y Y unseen.
     * Last pause even (Z in slot S): that Z is the EOF's logic 0, data =
     * slots 1..S-1. SOF alone (slot 0) or SOF+EOF: no data. */
    uint32_t nbits = cur_one ? slot : (slot == 0u ? 0u : slot - 1u);
    bool last_one = cur_one ? true : (pen_one != 0u);
    o->nbits = nbits;
    o->last_bit_one = nbits != 0u && last_one;
    if (nbits == 0u)
        return RF_NORESP;
    if (nbits > max_bits)
        return RF_PARAM;
    if ((nbits & 7u) != 0u)                   /* clear unused bits of the last byte */
        bits_out[(nbits - 1u) >> 3] &= (uint8_t)((1u << (nbits & 7u)) - 1u);
    return RF_OK;

out_err:
    o->violations = viol;
    o->nbits = slot;
    o->last_bit_one = cur_one != 0u;
    return st;
}

/* ---- streaming form (tag_rx_decode.h; docs/clk-ratio-design.md §3.1) ----
 * Independent of rf_tag14a_decode() above (kept as the reference): the same
 * lattice and coding rules, reorganised for a per-pause call. The lattice
 * step rounds by compares against precomputed thresholds for every gap
 * below 4.5 half-bits (all legal in-frame gaps), with lattice_round() only
 * for larger gaps (Y-run violations, lenient mode). Bits are OR-ed into
 * words zeroed by dec_start: Y / Z data bits (logic 0) need no store. */

void RF_RAMFUNC(rf_tag14a_dec_start)(rf_tag14a_dec_t *d, const rf_tag14a_cfg_t *c,
                                     uint32_t *words, uint32_t max_bits, uint32_t t0)
{
    d->words = words;
    d->max_bits = max_bits;
    d->k = 0u;
    d->slot = 0u;
    d->viol = 0u;
    d->cur_one = 0u;
    d->pen_one = 0u;
    d->t_prev = t0;
    d->sof_tick = t0;
    d->last_pause_tick = t0;
    d->npauses = 1u;
    d->st = (uint8_t)RF_OK;
    d->early = 0u;

    uint32_t tpf = RF_TAG_TICKS_PER_FC, merge = 0u, tol = 0u, flags = 0u;
    if (c != NULL) {
        if (c->ticks_per_fc != 0u)
            tpf = c->ticks_per_fc;
        merge = c->merge_ticks;
        tol = c->tol_ticks;
        flags = c->flags;
    }
    if (words == NULL || tpf > TPF_MAX) {
        d->st = (uint8_t)RF_PARAM;
        d->early = 1u;
        return;
    }
    if (merge == 0u)
        merge = RF_TAG14A_MERGE_NFC * tpf;
    if (tol == 0u)
        tol = 16u * tpf;
    const uint32_t h = tpf << 6;
    d->h = h;
    d->merge = merge;
    d->tol = tol;
    d->lenient = (flags & RF_TAG14A_LENIENT) != 0u ? 1u : 0u;
    d->hq[0] = h >> 1;                 /* round half up: q = 1 from 0.5 H */
    d->hq[1] = h + (h >> 1);
    d->hq[2] = 2u * h + (h >> 1);
    d->hq[3] = 3u * h + (h >> 1);
    d->h45 = 4u * h + (h >> 1);        /* <= 4.5 * 2^26: no overflow */

    /* zero the output (volatile stores: never turned into a memset call) */
    const uint32_t nw = (max_bits >> 5) + ((max_bits & 31u) != 0u ? 1u : 0u);
    volatile uint32_t *w = words;
    for (uint32_t i = 0; i < nw; i++)
        w[i] = 0u;
}

void RF_RAMFUNC(rf_tag14a_dec_step)(rf_tag14a_dec_t *d, uint32_t t)
{
    if (d->st != (uint8_t)RF_OK)
        return;                               /* stopped at the first error */
    const uint32_t dt = t - d->t_prev;        /* modulo 2^32 */
    if (dt < d->merge)
        return;                               /* same (split) pause: drop */
    d->npauses++;
    d->last_pause_tick = t;

    uint32_t q, dev;
    if (dt < d->h45) {
        if (dt < d->hq[1])
            q = dt < d->hq[0] ? 0u : 1u;
        else if (dt < d->hq[2])
            q = 2u;
        else
            q = dt < d->hq[3] ? 3u : 4u;
        const uint32_t base = q * d->h;       /* MULS: single cycle on the M0+ */
        dev = dt >= base ? dt - base : base - dt;
    } else {
        q = lattice_round(dt, d->h, &dev);
    }
    if (dev > d->tol) {
        d->st = (uint8_t)RF_FRAMEERR;         /* off the half-bit lattice */
        return;
    }
    if (q > 0xFFFFFFFFu - d->k) {
        d->st = (uint8_t)RF_PARAM;            /* > 2^31 slots */
        return;
    }
    const uint32_t kn = d->k + q;
    const uint32_t s = kn >> 1;
    if (s == d->slot) {
        d->st = (uint8_t)RF_FRAMEERR;         /* two pauses in one slot */
        return;
    }
    const uint32_t one = kn & 1u;
    const uint32_t m = s - d->slot - 1u;      /* Y slots in between */
    uint32_t pen;
    if (m != 0u) {
        const uint32_t v = d->cur_one ? m - 1u : m;   /* Y only directly after a 1 */
        if (v != 0u) {
            if (!d->lenient) {
                d->viol++;
                d->st = (uint8_t)RF_FRAMEERR;
                return;
            }
            d->viol += v;
        }
        pen = 0u;
    } else {
        pen = d->cur_one;
    }
    if (!one && pen) {                        /* Z after a 1 */
        if (!d->lenient) {
            d->viol++;
            d->st = (uint8_t)RF_FRAMEERR;
            return;
        }
        d->viol++;
    }
    const uint32_t i = s - 1u;                /* data index of slot s */
    if (one && i < d->max_bits)
        d->words[i >> 5] |= 1u << (i & 31u);
    d->pen_one = (uint8_t)pen;
    d->cur_one = (uint8_t)one;
    d->slot = s;
    d->k = kn;
    d->t_prev = t;
}

rf_status_t RF_RAMFUNC(rf_tag14a_dec_finish)(const rf_tag14a_dec_t *d, rf_tag14a_info_t *info)
{
    rf_tag14a_info_t scratch;
    rf_tag14a_info_t *o = info ? info : &scratch;
    if (d->early) {
        o->nbits = 0u;
        o->last_bit_one = false;
        o->sof_tick = 0u;
        o->last_pause_tick = 0u;
        o->npauses = 0u;
        o->violations = 0u;
        return (rf_status_t)d->st;
    }
    o->sof_tick = d->sof_tick;
    o->last_pause_tick = d->last_pause_tick;
    o->npauses = d->npauses;
    o->violations = d->viol;
    if (d->st != (uint8_t)RF_OK) {
        o->nbits = d->slot;
        o->last_bit_one = d->cur_one != 0u;
        return (rf_status_t)d->st;
    }
    /* as rf_tag14a_decode: last pause odd (X) -> data = slots 1..S; even
     * (Z = the EOF's logic 0) -> slots 1..S-1. Bits >= nbits are 0. */
    const uint32_t nbits = d->cur_one ? d->slot : (d->slot == 0u ? 0u : d->slot - 1u);
    o->nbits = nbits;
    o->last_bit_one = nbits != 0u && (d->cur_one != 0u || d->pen_one != 0u);
    if (nbits == 0u)
        return RF_NORESP;
    if (nbits > d->max_bits)
        return RF_PARAM;
    return RF_OK;
}

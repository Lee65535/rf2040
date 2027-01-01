// SPDX-License-Identifier: MIT
/* Sniff record ring (docs/m3-design.md §8.2, §8.3); see sniff_rec.h. Written fresh for rf2040. */
#include "sniff_rec.h"

#include <stddef.h>

/* M3-S6 (docs/m3-design.md §8.2 budget, D-S6.6): in the app image the sniffer's per-word decode path runs
 * from SRAM (RF_SNIFF_DECODE_RAM=1 for this file, CMakeLists.txt app branch); every other build (the demos,
 * the host tests) compiles exactly the code it compiled before. */
#if defined(RF_SNIFF_DECODE_RAM) && RF_SNIFF_DECODE_RAM
#define SNIFF_RAM(name) __attribute__((section(".time_critical.sniff." #name))) name
#else
#define SNIFF_RAM(name) name
#endif

static inline uint8_t SNIFF_RAM(ring_rd8)(const rf_sniff_ring_t *r, uint32_t pos)
{
    return r->buf[pos & (r->cap - 1u)];
}

static inline void SNIFF_RAM(ring_wr8)(rf_sniff_ring_t *r, uint32_t pos, uint8_t v)
{
    r->buf[pos & (r->cap - 1u)] = v;
}

bool rf_sniff_ring_init(rf_sniff_ring_t *r, uint8_t *buf, uint32_t cap)
{
    if (r == NULL) {
        return false;
    }
    r->wr = 0u;
    r->rd = 0u;
    r->dropped = 0u;
    r->ovf = 0u;
    if (buf == NULL || cap < 16u || (cap & (cap - 1u)) != 0u) {
        r->buf = NULL;
        r->cap = 0u;
        return false;
    }
    r->buf = buf;
    r->cap = cap;
    return true;
}

/* Mask of the valid bits of byte i of a bitmap holding nvalid bits. */
static inline uint8_t SNIFF_RAM(bits_mask)(uint32_t i, uint32_t nvalid)
{
    uint32_t lo = i << 3;
    if (nvalid <= lo) {
        return 0u;
    }
    uint32_t k = nvalid - lo;
    return k >= 8u ? (uint8_t)0xFFu : (uint8_t)((1u << k) - 1u);
}

uint32_t SNIFF_RAM(rf_sniff_rec_put)(rf_sniff_ring_t *r, const rf_sniff_rec_t *h, const uint8_t *data,
                          const uint8_t *par)
{
    if (r == NULL || r->buf == NULL || h == NULL) {
        return 0u;
    }
    uint32_t nbits = h->nbits;
    uint8_t flags = h->flags;
    if (nbits > RF_SNIFF_NBITS_MAX) {
        nbits = RF_SNIFF_NBITS_MAX;
        flags = (uint8_t)(flags | RF_SNIFF_F_TRUNC);
    }
    if (data == NULL) {
        nbits = 0u;
    }
    const uint32_t len = rf_sniff_rec_bytes(nbits);
    if (r->cap - (r->wr - r->rd) < len) {
        if (r->dropped != 0xFFFFFFFFu) {
            r->dropped++;
        }
        r->ovf = 1u;
        return 0u;
    }
    if (r->ovf != 0u) {
        flags = (uint8_t)(flags | RF_SNIFF_F_OVERFLOW);
        r->ovf = 0u;
    }
    uint32_t w = r->wr;
    const uint32_t t = h->t_nfc;
    ring_wr8(r, w++, (uint8_t)t);
    ring_wr8(r, w++, (uint8_t)(t >> 8));
    ring_wr8(r, w++, (uint8_t)(t >> 16));
    ring_wr8(r, w++, (uint8_t)(t >> 24));
    ring_wr8(r, w++, flags);
    ring_wr8(r, w++, h->proto);
    ring_wr8(r, w++, (uint8_t)nbits);
    ring_wr8(r, w++, (uint8_t)(nbits >> 8));
    const uint32_t nb = (nbits + 7u) >> 3;
    for (uint32_t i = 0; i < nb; i++) {
        ring_wr8(r, w++, (uint8_t)(data[i] & bits_mask(i, nbits)));
    }
    const uint32_t nfull = nbits >> 3;              /* bytes that carry a parity bit */
    const uint32_t np = (nb + 7u) >> 3;
    for (uint32_t i = 0; i < np; i++) {
        uint8_t v = par != NULL ? par[i] : 0u;
        ring_wr8(r, w++, (uint8_t)(v & bits_mask(i, nfull)));
    }
    r->wr = w;
    return len;
}

static uint32_t peek_nbits(const rf_sniff_ring_t *r, uint32_t pos)
{
    return (uint32_t)ring_rd8(r, pos + 6u) | ((uint32_t)ring_rd8(r, pos + 7u) << 8);
}

uint32_t rf_sniff_rec_get(rf_sniff_ring_t *r, uint8_t *out, uint32_t max)
{
    if (r == NULL || r->buf == NULL || out == NULL) {
        return 0u;
    }
    uint32_t o = 0u;
    while (r->wr - r->rd >= RF_SNIFF_HDR_BYTES) {
        const uint32_t pos = r->rd;
        const uint32_t nbits = peek_nbits(r, pos);
        const uint32_t len = rf_sniff_rec_bytes(nbits);
        if (len > r->wr - r->rd) {
            break;                                  /* cannot happen: put writes whole records */
        }
        if (len <= max - o) {
            for (uint32_t i = 0; i < len; i++) {
                out[o + i] = ring_rd8(r, pos + i);
            }
            o += len;
            r->rd = pos + len;
            continue;
        }
        if (o == 0u && max >= RF_SNIFF_HDR_BYTES + 2u) {
            /* first record alone does not fit: deliver it cut to whole bytes */
            uint32_t nb2 = 1u;
            while (RF_SNIFF_HDR_BYTES + (nb2 + 1u) + ((nb2 + 1u + 7u) >> 3) <= max) {
                nb2++;
            }
            const uint32_t nbits2 = nb2 << 3;       /* < nbits: the whole record did not fit */
            const uint32_t nb = (nbits + 7u) >> 3;
            for (uint32_t i = 0; i < 6u; i++) {
                out[i] = ring_rd8(r, pos + i);
            }
            out[4] = (uint8_t)(out[4] | RF_SNIFF_F_TRUNC);
            out[6] = (uint8_t)nbits2;
            out[7] = (uint8_t)(nbits2 >> 8);
            for (uint32_t i = 0; i < nb2; i++) {
                out[RF_SNIFF_HDR_BYTES + i] = ring_rd8(r, pos + RF_SNIFF_HDR_BYTES + i);
            }
            const uint32_t np2 = (nb2 + 7u) >> 3;
            for (uint32_t i = 0; i < np2; i++) {
                uint8_t v = ring_rd8(r, pos + RF_SNIFF_HDR_BYTES + nb + i);
                out[RF_SNIFF_HDR_BYTES + nb2 + i] = (uint8_t)(v & bits_mask(i, nb2));
            }
            o = RF_SNIFF_HDR_BYTES + nb2 + np2;
            r->rd = pos + len;
        }
        break;
    }
    return o;
}

uint32_t rf_sniff_rec_parse(const uint8_t *p, uint32_t n, rf_sniff_rec_t *h, const uint8_t **data,
                            const uint8_t **par)
{
    if (p == NULL || n < RF_SNIFF_HDR_BYTES) {
        return 0u;
    }
    const uint32_t nbits = (uint32_t)p[6] | ((uint32_t)p[7] << 8);
    const uint32_t len = rf_sniff_rec_bytes(nbits);
    if (len > n) {
        return 0u;
    }
    if (h != NULL) {
        h->t_nfc = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
                   ((uint32_t)p[3] << 24);
        h->flags = p[4];
        h->proto = p[5];
        h->nbits = (uint16_t)nbits;
    }
    if (data != NULL) {
        *data = p + RF_SNIFF_HDR_BYTES;
    }
    if (par != NULL) {
        *par = p + RF_SNIFF_HDR_BYTES + ((nbits + 7u) >> 3);
    }
    return len;
}

bool SNIFF_RAM(rf_sniff_pack_14a)(const uint8_t *framed, uint32_t nframed, uint32_t first_bits, uint8_t *data,
                       uint32_t data_max, uint8_t *par, uint32_t par_max, uint32_t *nbits)
{
    uint32_t nd = 0u;          /* data bits stored */
    uint32_t grp = 0u;         /* group index (= parity bitmap bit) */
    bool ok = true;
    if (framed == NULL || data == NULL) {
        nframed = 0u;
    }
    if (first_bits == 0u || first_bits > 8u) {
        first_bits = 8u;
    }
    const uint32_t cap = data_max >= 0x20000000u ? 0xFFFFFFF8u : data_max * 8u;   /* data bits that fit */
    uint32_t i = 0u;
    while (i < nframed && nd < cap) {
        const uint32_t size = grp == 0u ? first_bits : 8u;
        const bool full = nframed - i > size;               /* its parity bit was received */
        uint32_t take = full ? size : nframed - i;
        if (take > cap - nd) {
            take = cap - nd;                                /* data_max cuts inside this group */
        }
        uint32_t ones = 0u;
        for (uint32_t k = 0; k < take; k++, i++, nd++) {
            const uint32_t bit = (uint32_t)(framed[i >> 3] >> (i & 7u)) & 1u;
            const uint32_t at = nd >> 3, sh = nd & 7u;
            if (sh == 0u) {
                data[at] = 0u;                              /* a byte's first bit clears it */
            }
            data[at] = (uint8_t)(data[at] | (bit << sh));
            ones += bit;
        }
        const uint32_t pb = grp >> 3;
        if (par != NULL && pb < par_max && (grp & 7u) == 0u) {
            par[pb] = 0u;
        }
        if (take < size || !full) {
            /* trailing group (no parity on air; bitmap bit 0) or cut by data_max. A trailing group
             * of a whole group's length lost its parity bit: counted as a parity error. */
            if (take == size && !full) {
                ok = false;
            }
            if (take < size) {
                break;
            }
            grp++;
            continue;
        }
        /* a whole group and its parity bit */
        const uint32_t p = (uint32_t)(framed[i >> 3] >> (i & 7u)) & 1u;
        i++;
        if (size == 8u && ((ones + p) & 1u) == 0u) {
            ok = false;                                     /* a split head's parity is not checkable */
        }
        if (par != NULL && pb < par_max) {
            par[pb] = (uint8_t)(par[pb] | (p << (grp & 7u)));
        }
        grp++;
    }
    if (nbits != NULL) {
        *nbits = nd;
    }
    return ok;
}

// SPDX-License-Identifier: MIT
/* MIFARE Classic encrypted framing (docs/m2b-design.md §3). See mf1_frame.h.
 * Ported from FeLeeCa (project owner's code, D11), on framed bits.
 * Everything here is RF_RAMFUNC and calls only RF_RAMFUNC functions
 * (crypto1_*, iso14a_odd_parity) or always_inline helpers. */
#include "mf1_frame.h"

#include "iso14a.h"
#include "rf_types.h"

#define MF_INLINE static inline __attribute__((always_inline))

/* LSB-first framed-bit writer: 9-bit groups (byte | parity << 8). */
typedef struct {
    uint8_t *out;
    uint32_t acc;  /* pending bits, LSB = next bit on air */
    uint32_t nacc; /* < 8 between calls */
} fw_t;

MF_INLINE void fw_put9(fw_t *w, uint32_t v9)
{
    w->acc |= v9 << w->nacc;
    w->nacc += 9u;
    while (w->nacc >= 8u) {
        *w->out++ = (uint8_t)w->acc;
        w->acc >>= 8;
        w->nacc -= 8u;
    }
}

MF_INLINE void fw_flush(fw_t *w)
{
    if (w->nacc)
        *w->out = (uint8_t)w->acc; /* high bits 0 */
}

/* The 9-bit group starting at framed bit p (needs bytes p>>3 and p>>3 + 1;
 * both exist for any group inside a 9n-bit frame). */
MF_INLINE uint32_t fr_get9(const uint8_t *framed, uint32_t p)
{
    const uint8_t *b = framed + (p >> 3);
    uint32_t w = (uint32_t)b[0] | ((uint32_t)b[1] << 8);
    return (w >> (p & 7u)) & 0x1FFu;
}

/* encrypted parity of a plaintext byte whose 8 bits were just clocked */
MF_INLINE uint32_t enc_par(const crypto1_t *cs, uint32_t pt)
{
    return (uint32_t)(iso14a_odd_parity((uint8_t)pt) ^ crypto1_peek(cs)) & 1u;
}

uint32_t RF_RAMFUNC(mf1_enc_frame)(crypto1_t *cs, const uint8_t *pt, uint32_t n, uint32_t nfed,
                                   uint8_t *framed)
{
    fw_t w = { framed, 0u, 0u };
    for (uint32_t i = 0; i < n; i++) {
        uint32_t p = pt[i];
        uint32_t ks = crypto1_byte(cs, i < nfed ? (uint8_t)p : 0u, false);
        fw_put9(&w, (p ^ ks) | (enc_par(cs, p) << 8));
    }
    fw_flush(&w);
    return (n << 3) + n;
}

uint32_t RF_RAMFUNC(mf1_dec_frame)(crypto1_t *cs, const uint8_t *framed, uint32_t nbits,
                                   uint32_t nfed, uint8_t *pt, bool *parity_ok)
{
    /* n = nbits / 9 without a division; reject a remainder before clocking */
    uint32_t n = 0, r = nbits;
    while (r >= 9u) {
        r -= 9u;
        n++;
    }
    if (r != 0u || n == 0u) {
        *parity_ok = false;
        return 0;
    }
    bool ok = true;
    uint32_t p = 0;
    for (uint32_t i = 0; i < n; i++, p += 9u) {
        uint32_t g = fr_get9(framed, p);
        uint32_t ct = g & 0xFFu;
        uint32_t ks = (i < nfed) ? crypto1_byte(cs, (uint8_t)ct, true)
                                 : crypto1_byte(cs, 0u, false);
        uint32_t b = (ct ^ ks) & 0xFFu;
        pt[i] = (uint8_t)b;
        if ((g >> 8) != enc_par(cs, b))
            ok = false;
    }
    *parity_ok = ok;
    return n;
}

uint8_t RF_RAMFUNC(mf1_enc_nibble)(crypto1_t *cs, uint8_t nib)
{
    uint32_t ks = 0;
    for (uint32_t i = 0; i < 4u; i++)
        ks |= (uint32_t)crypto1_bit(cs, 0u, false) << i;
    return (uint8_t)((nib ^ ks) & 0xFu);
}

uint8_t RF_RAMFUNC(mf1_dec_nibble)(crypto1_t *cs, uint8_t enc)
{
    return mf1_enc_nibble(cs, enc); /* XOR with the same 4 keystream bits */
}

void RF_RAMFUNC(mf1_enc_nested_nt)(crypto1_t *cs, const uint8_t key[6], uint32_t uid,
                                   uint32_t nt, uint8_t framed[5])
{
    fw_t w = { framed, 0u, 0u };
    crypto1_init_key(cs, key);
    for (uint32_t sh = 32u; sh != 0u; ) { /* wire order: bits 31..24 first */
        sh -= 8u;
        uint32_t nb = (nt >> sh) & 0xFFu;
        uint32_t ks = crypto1_byte(cs, (uint8_t)(nb ^ ((uid >> sh) & 0xFFu)), false);
        fw_put9(&w, (nb ^ ks) | (enc_par(cs, nb) << 8));
    }
    fw_flush(&w);
}

uint32_t RF_RAMFUNC(mf1_dec_nested_nt)(crypto1_t *cs, const uint8_t key[6], uint32_t uid,
                                       const uint8_t framed[5], bool *parity_ok)
{
    bool ok = true;
    uint32_t nt = 0, p = 0;
    crypto1_init_key(cs, key);
    for (uint32_t sh = 32u; sh != 0u; p += 9u) {
        sh -= 8u;
        uint32_t g = fr_get9(framed, p);
        uint32_t ct = g & 0xFFu;
        /* fed bit = ct ^ uid ^ ks = nt ^ uid, as on the tag */
        uint32_t ks = crypto1_byte(cs, (uint8_t)(ct ^ ((uid >> sh) & 0xFFu)), true);
        uint32_t nb = (ct ^ ks) & 0xFFu;
        nt |= nb << sh;
        if ((g >> 8) != enc_par(cs, nb))
            ok = false;
    }
    *parity_ok = ok;
    return nt;
}

uint32_t RF_RAMFUNC(mf1_be32)(const uint8_t b[4])
{
    return ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) | ((uint32_t)b[2] << 8) | b[3];
}

void RF_RAMFUNC(mf1_put_be32)(uint8_t b[4], uint32_t v)
{
    b[0] = (uint8_t)(v >> 24);
    b[1] = (uint8_t)(v >> 16);
    b[2] = (uint8_t)(v >> 8);
    b[3] = (uint8_t)v;
}

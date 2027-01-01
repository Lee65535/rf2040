// SPDX-License-Identifier: MIT
/* ISO/IEC 14443-2/-3 Type A codec (docs/m1-design.md §3.4; BEH-CAP, §6
 * ISO14443A). Written from the public framing rules. */
#include "iso14a.h"

#include <string.h>

#define GETBIT(b, i) (((b)[(i) >> 3] >> ((i) & 7)) & 1u)

uint16_t RF_RAMFUNC(iso14a_crc)(const uint8_t *data, size_t len)
{
    uint32_t crc = 0x6363; /* preset */
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int k = 0; k < 8; k++)
            crc = (crc & 1u) ? (crc >> 1) ^ 0x8408u : crc >> 1; /* reflected x^16+x^12+x^5+1 */
    }
    return (uint16_t)crc; /* no final XOR */
}

void iso14a_append_crc(uint8_t *data, size_t len)
{
    uint16_t c = iso14a_crc(data, len);
    data[len]     = (uint8_t)(c & 0xFF); /* LSB first on air */
    data[len + 1] = (uint8_t)(c >> 8);
}

bool iso14a_check_crc(const uint8_t *data, size_t len)
{
    if (len < 2)
        return false;
    uint16_t c = iso14a_crc(data, len - 2);
    return data[len - 2] == (uint8_t)(c & 0xFF) && data[len - 1] == (uint8_t)(c >> 8);
}

uint8_t RF_RAMFUNC(iso14a_odd_parity)(uint8_t b)
{
    b ^= b >> 4;
    b ^= b >> 2;
    b ^= b >> 1;
    return (uint8_t)((b & 1u) ^ 1u);
}

size_t iso14a_frame_bits(const uint8_t *data, size_t nbits, bool with_parity,
                         uint8_t *bits_out, size_t max_bits)
{
    size_t full = nbits / 8, rem = nbits % 8;
    size_t total = nbits + (with_parity ? full : 0);
    if (total > max_bits)
        return 0;
    memset(bits_out, 0, (total + 7) / 8);
    size_t o = 0;
    for (size_t i = 0; i < nbits; i++) {
        if (GETBIT(data, i))
            bits_out[o >> 3] |= (uint8_t)(1u << (o & 7));
        o++;
        if (with_parity && (i & 7) == 7 && (i >> 3) < full) {
            if (iso14a_odd_parity(data[i >> 3]))
                bits_out[o >> 3] |= (uint8_t)(1u << (o & 7));
            o++;
        }
    }
    (void)rem;
    return total;
}

/* Miller sequences as 4 tick levels, tick0 first (1 = carrier on). */
static const uint8_t SEQ_X[4] = {1, 1, 0, 1};
static const uint8_t SEQ_Y[4] = {1, 1, 1, 1};
static const uint8_t SEQ_Z[4] = {0, 1, 1, 1};

typedef struct {
    rf_action_t *out;
    size_t max, n;
    bool ovf;
    size_t ticks_since_off; /* on-ticks after the last OFF tick */
    bool seen_off;
} enc_t;

static void emit(enc_t *e, const uint8_t seq[4])
{
    for (int i = 0; i < 4; i++) {
        uint8_t lv = seq[i];
        if (e->n && e->out[e->n - 1].level == lv && e->out[e->n - 1].ticks < 0xFFFF) {
            e->out[e->n - 1].ticks++;
        } else if (e->n < e->max) {
            e->out[e->n].ticks = 1;
            e->out[e->n].level = lv;
            e->out[e->n].rsvd = 0;
            e->n++;
        } else {
            e->ovf = true;
            return;
        }
        if (lv == 0) {
            e->seen_off = true;
            e->ticks_since_off = 0;
        } else {
            e->ticks_since_off++;
        }
    }
}

size_t iso14a_miller_encode(const uint8_t *bits, size_t nbits, rf_action_t *out,
                            size_t max, uint32_t *last_pause_end_to_end_nfc)
{
    enc_t e = {out, max, 0, false, 0, false};
    emit(&e, SEQ_Z);          /* SOF */
    bool prev_zero = true;    /* SOF counts as a 0 */
    for (size_t i = 0; i < nbits && !e.ovf; i++) {
        if (GETBIT(bits, i)) {
            emit(&e, SEQ_X);
            prev_zero = false;
        } else {
            emit(&e, prev_zero ? SEQ_Z : SEQ_Y);
            prev_zero = true;
        }
    }
    emit(&e, prev_zero ? SEQ_Z : SEQ_Y); /* EOF: logic 0 ... */
    emit(&e, SEQ_Y);                     /* ... followed by Y */
    if (e.ovf)
        return 0;
    if (last_pause_end_to_end_nfc)
        *last_pause_end_to_end_nfc = (uint32_t)e.ticks_since_off * ISO14A_TICK_FC;
    return e.n;
}

uint32_t RF_RAMFUNC(iso14a_fdt_nfc)(uint32_t n, bool last_bit_one)
{
    return n * 128u + (last_bit_one ? 84u : 20u);
}

rf_status_t RF_APP_RAMFUNC(iso14a_unframe)(const uint8_t *bits, size_t nbits, uint8_t *bytes,
                           size_t max_bytes, size_t *nbytes, size_t *extra_bits)
{
    size_t full = nbits / 9, rem = nbits % 9;
    bool perr = false;
    if (full + (rem ? 1 : 0) > max_bytes) {
        if (nbytes) *nbytes = 0;
        if (extra_bits) *extra_bits = 0;
        return RF_PARAM;
    }
    for (size_t k = 0; k < full; k++) {
        uint8_t v = 0;
        for (size_t j = 0; j < 8; j++)
            v |= (uint8_t)(GETBIT(bits, k * 9 + j) << j);
        if (GETBIT(bits, k * 9 + 8) != iso14a_odd_parity(v))
            perr = true;
        bytes[k] = v;
    }
    if (rem) {
        uint8_t v = 0;
        for (size_t j = 0; j < rem; j++)
            v |= (uint8_t)(GETBIT(bits, full * 9 + j) << j);
        bytes[full] = v;
    }
    if (nbytes) *nbytes = full;
    if (extra_bits) *extra_bits = rem;
    return perr ? RF_PARITYERR : RF_OK;
}

/* ---------------- M2a additions (docs/m2a-design.md §3) ---------------- */

/* Append one framed bit to an LSB-first packed output (byte accumulator, so
 * no zeroing loop that a compiler could turn into a memset call). */
#define PUSH_BIT(v) do { \
        acc |= (uint32_t)((v) & 1u) << (o & 7); o++; \
        if ((o & 7) == 0) { bits_out[(o >> 3) - 1] = (uint8_t)acc; acc = 0; } \
    } while (0)

size_t RF_RAMFUNC(iso14a_frame_split)(const uint8_t *data, size_t first_bit, size_t nbits,
                                      uint8_t *bits_out, size_t max_bits)
{
    if (!data || !bits_out || first_bit >= nbits)
        return 0;
    size_t total = (nbits - first_bit) + ((nbits >> 3) - (first_bit >> 3));
    if (total > max_bits)
        return 0;
    size_t o = 0;
    uint32_t acc = 0;
    for (size_t b = first_bit; b < nbits; b++) {
        PUSH_BIT(GETBIT(data, b));
        if ((b & 7) == 7)
            PUSH_BIT(iso14a_odd_parity(data[b >> 3]));
    }
    if (o & 7)
        bits_out[o >> 3] = (uint8_t)acc;
    return total;
}

rf_status_t iso14a_unframe_split(const uint8_t *bits, size_t nframed, size_t first_bit,
                                 uint8_t *data, size_t max_bytes, size_t *ndata_bits,
                                 size_t *bad_parity_at)
{
    if (!bits || !data) {
        if (ndata_bits) *ndata_bits = 0;
        return RF_PARAM;
    }
    /* pass 1: how many data bits does the framed sequence carry? */
    size_t d = first_bit;
    for (size_t i = 0; i < nframed;) {
        i++; d++;
        if ((d & 7) == 0 && i < nframed)
            i++; /* parity position */
    }
    if (d > first_bit && ((d + 7) >> 3) > max_bytes) {
        if (ndata_bits) *ndata_bits = 0;
        return RF_PARAM;
    }
    /* pass 2: store and check */
    bool perr = false;
    d = first_bit;
    for (size_t i = 0; i < nframed;) {
        size_t byte = d >> 3;
        unsigned sh = (unsigned)(d & 7);
        if (sh == 0)
            data[byte] = 0;
        else if (d == first_bit)
            data[byte] &= (uint8_t)((1u << sh) - 1u); /* keep the known low part */
        data[byte] |= (uint8_t)(GETBIT(bits, i) << sh);
        i++; d++;
        if ((d & 7) == 0 && i < nframed) {
            if (GETBIT(bits, i) != iso14a_odd_parity(data[byte]) && !perr) {
                perr = true;
                if (bad_parity_at) *bad_parity_at = i;
            }
            i++;
        }
    }
    if (ndata_bits) *ndata_bits = d;
    return perr ? RF_PARITYERR : RF_OK;
}

size_t iso14a_framed_to_data_bit(size_t framed_index, size_t first_bit)
{
    size_t g0 = 8 - (first_bit & 7);          /* data bits left in the first byte */
    size_t first_byte = first_bit >> 3;
    if (framed_index < g0)
        return first_bit + framed_index;
    if (framed_index == g0)
        return first_byte * 8 + 7;            /* its parity bit */
    size_t f = framed_index - (g0 + 1);
    size_t base = (first_byte + 1 + f / 9) * 8;
    size_t r = f % 9;
    return base + (r < 8 ? r : 7);
}

uint32_t RF_RAMFUNC(iso14a_manchester_halves)(const uint8_t *bits, size_t nbits,
                                              uint32_t *words, size_t max_words)
{
    if (!words || (!bits && nbits))
        return 0;
    size_t pairs = nbits + 2;
    if (((pairs + 15) >> 4) > max_words)
        return 0;
    uint32_t acc = 0;
    for (size_t p = 0; p < pairs; p++) {
        uint32_t pair; /* bit0 = first half, bit1 = second half */
        if (p == 0)
            pair = 1u;                                   /* SOF D: 1 0 */
        else if (p <= nbits)
            pair = GETBIT(bits, p - 1) ? 1u : 2u;        /* 1: D (1 0), 0: E (0 1) */
        else
            pair = 0u;                                   /* EOF F: 0 0 */
        acc |= pair << ((p & 15) * 2);
        if ((p & 15) == 15) {
            words[p >> 4] = acc;
            acc = 0;
        }
    }
    if (pairs & 15)
        words[pairs >> 4] = acc;
    return (uint32_t)(pairs * 2);
}

bool RF_RAMFUNC(iso14a_last_bit)(const uint8_t *bits, size_t nbits)
{
    if (!bits || nbits == 0)
        return false;
    return GETBIT(bits, nbits - 1) != 0;
}

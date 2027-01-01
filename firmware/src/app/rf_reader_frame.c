// SPDX-License-Identifier: MIT
/* 14A framing helpers of the reader exchange (docs/m3-design.md §3.8); contract in rf_reader_frame.h.
 * Pure C. */
#include "rf_reader_frame.h"

#include "iso14a.h"

static inline unsigned bit_at(const uint8_t *b, size_t i)
{
    return (b[i >> 3] >> (i & 7u)) & 1u;
}

size_t rf_rd14a_frame(const uint8_t *tx, size_t len, uint8_t last_bits, bool crc, bool parity,
                      uint8_t *bits, size_t max_bits)
{
    const unsigned lb = last_bits == 0u ? 8u : last_bits;
    if (tx == NULL || bits == NULL || len == 0u || lb > 8u || (crc && lb != 8u) ||
        len + (crc ? 2u : 0u) > ISO14A_MAX_FRAME_BYTES) {
        return 0u;
    }
    uint8_t buf[ISO14A_MAX_FRAME_BYTES];
    for (size_t i = 0; i < len; i++) {
        buf[i] = tx[i];
    }
    size_t n = len;
    if (crc) {
        iso14a_append_crc(buf, len);
        n += 2u;
    }
    const size_t nbits = 8u * (n - 1u) + (crc ? 8u : lb);
    if (parity) {
        return iso14a_frame_bits(buf, nbits, true, bits, max_bits);
    }
    if (nbits > max_bits) {
        return 0u;
    }
    for (size_t i = 0; i < (nbits + 7u) / 8u; i++) {
        bits[i] = 0u;
    }
    for (size_t i = 0; i < nbits; i++) {
        bits[i >> 3] |= (uint8_t)(bit_at(buf, i) << (i & 7u));
    }
    return nbits;
}

size_t rf_rd14a_unframe_ignore(const uint8_t *bits, size_t nbits, uint8_t *out, size_t max, uint8_t *last_bits)
{
    const size_t full = nbits / 9u;
    const size_t rest = nbits % 9u;           /* 1..8 data bits of a trailing group */
    const size_t need = full + (rest ? 1u : 0u);
    for (size_t k = 0; k < need && k < max && out != NULL; k++) {
        const size_t nb = (k < full) ? 8u : rest;
        uint8_t v = 0u;
        for (size_t j = 0; j < nb; j++) {
            v |= (uint8_t)(bit_at(bits, 9u * k + j) << j);
        }
        out[k] = v;
    }
    if (last_bits != NULL) {
        *last_bits = (uint8_t)((rest == 0u || rest == 8u) ? 0u : rest);
    }
    return need;
}

size_t rf_rd14a_unframe_rawpar(const uint8_t *bits, size_t nbits, uint8_t *out, size_t max, uint8_t *last_bits,
                               size_t *ndata)
{
    const size_t need = (nbits + 7u) / 8u;
    for (size_t k = 0; k < need && k < max && out != NULL; k++) {
        const size_t hi = (8u * k + 8u <= nbits) ? 8u : nbits - 8u * k;
        out[k] = (uint8_t)(bits[k] & (uint8_t)((1u << hi) - 1u));
    }
    if (last_bits != NULL) {
        *last_bits = (uint8_t)(nbits & 7u);
    }
    if (ndata != NULL) {
        *ndata = nbits / 9u + ((nbits % 9u) ? 1u : 0u);
    }
    return need;
}

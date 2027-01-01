// SPDX-License-Identifier: MIT
/* crypto1, the MIFARE Classic stream cipher (docs/m2b-design.md §2): a 48-bit
 * LFSR with a 20-tap nonlinear filter, plus the card's 16-bit nonce PRNG.
 * Pure C, no I/O, shared by the tag personality (mf1_emul) and the reader
 * (mf1_reader); host-testable.
 *
 * Provenance (D11, docs/m2b-design.md §0): ported from the FeLeeCa donor
 * (project owner's code). The donor's crypto1 re-implements the "crapto1"
 * construction (its tests check its constants against proxmark3
 * common/crapto1); owner decision 2026-12-09: use the port. Internals as
 * here: the filter as fa / fb truth tables over gathered tap nibbles with
 * an fc table (generated from the published definition, Garcia et al.,
 * ESORICS 2008, by tools/gen_crypto1_filter.py) and the PRNG successor on
 * the 16-bit nonce LFSR.
 *
 * State layout (paper: x0..x47, x0 oldest; key loaded as x_i = k_i with
 * the key bytes in transmission order, each LSB first):
 *   odd  bit j = x_{47-2j}, even bit j = x_{46-2j}   (j = 0..23)
 * Bits above 23 of either half are don't-care (crypto1_bit leaves history
 * there); compare states with crypto1_get_lfsr, not field by field.
 *
 * Bit order: crypto1_byte clocks 8 bits LSB first; crypto1_word clocks 32
 * bits in big-endian wire order (byte 3 = bits 31..24 first, each byte LSB
 * first), so a 32-bit nonce maps onto its 4 bytes as carried on the air. */
#ifndef CRYPTO1_H
#define CRYPTO1_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t odd;  /* odd-indexed LFSR bits (filter input), bit j = x_{47-2j} */
    uint32_t even; /* even-indexed LFSR bits, bit j = x_{46-2j} */
} crypto1_t;

/* Load a 48-bit key. key48: key[0] is the most significant byte (key bytes
 * as sent/stored), i.e. crypto1_init(s, 0xA0A1A2A3A4A5) == key A0 A1 .. A5.
 * RF_RAMFUNC (the tag loads keys on the auth path). */
void     crypto1_init(crypto1_t *s, uint64_t key48);
void     crypto1_init_key(crypto1_t *s, const uint8_t key[6]); /* RF_RAMFUNC */
/* Inverse of crypto1_init: the 48-bit LFSR state as a key48 value (tests,
 * M2c key recovery after rolling back). Flash. */
uint64_t crypto1_get_lfsr(const crypto1_t *s);

/* One clock: returns the keystream bit produced BEFORE the shift; feeds
 * `in` (bit 0 only) into the feedback; when enc, also feeds the output bit
 * (in = ciphertext bit, so the plaintext is fed: the tag's {nr} path). */
uint8_t  crypto1_bit(crypto1_t *s, uint8_t in, bool enc);
uint8_t  crypto1_byte(crypto1_t *s, uint8_t in, bool enc);  /* 8 bits, LSB first */
/* 32 bits, big-endian wire order: byte 3 (MSB) first, each byte LSB first.
 * The returned keystream word uses the same bit positions as `in`. */
uint32_t crypto1_word(crypto1_t *s, uint32_t in, bool enc);
/* The nonlinear filter f over odd bits 0..19 (higher bits ignored). */
uint8_t  crypto1_filter(uint32_t odd);

/* The next keystream bit, without clocking. Encrypted parity of a byte =
 * iso14a_odd_parity(plaintext) ^ crypto1_peek(s) taken right after the
 * byte's 8 data bits were clocked. */
static inline uint8_t crypto1_peek(const crypto1_t *s)
{
    return crypto1_filter(s->odd);
}

/* Card nonce PRNG (16-bit LFSR x^16+x^14+x^13+x^11+1 over the nonce in wire
 * order), advanced n steps; n = 0 is the identity. Auth: ar = suc(nt, 64),
 * at = suc(nt, 96). Loop bounded by n. RF_RAMFUNC. */
uint32_t crypto1_prng_successor(uint32_t x, uint32_t n);

#endif /* CRYPTO1_H */

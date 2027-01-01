// SPDX-License-Identifier: MIT
/* MIFARE Classic encrypted framing (docs/m2b-design.md §3): crypto1 applied
 * to rf2040 FRAMED bits (iso14a.h: per byte 8 data bits LSB first, then its
 * parity bit, packed LSB-first, bit i at framed[i >> 3] >> (i & 7); 9n bits
 * for n bytes; a 4-bit ACK/NAK is 4 bits without parity). Shared by the
 * tag personality (mf1_emul) and the reader (mf1_reader).
 *
 * Encrypted parity of byte i = iso14a_odd_parity(plaintext_i) XOR the
 * keystream bit crypto1_peek returns after byte i's 8 data bits were
 * clocked (the same bit is the first keystream bit of byte i+1: the parity
 * bit itself does not clock the cipher).
 *
 * Ported from FeLeeCa (project owner's code, D11): mifare_frame.c
 * put_enc/get_enc and the nonce handling of mifare_emu.c/mifare_reader.c,
 * re-expressed on framed bits (the donor kept byte + parity arrays).
 *
 * All functions are RF_RAMFUNC (tag path); outputs are fully written (no
 * libc), unused high bits of the last framed byte are 0. */
#ifndef MF1_FRAME_H
#define MF1_FRAME_H

#include <stdbool.h>
#include <stdint.h>

#include "crypto1.h"

#define MF1_NT_FRAMED_BITS 36u /* a 4-byte nonce with parity */

/* Encrypt pt[0..n) into 9n framed bits (framed needs (9n + 7) / 8 bytes).
 * Bytes [0, nfed) feed their plaintext into the cipher (reader {nr}:
 * crypto1_bit(s, pt_bit, false)), the rest clock with in = 0. nfed > n is
 * treated as n. Returns 9n. */
uint32_t mf1_enc_frame(crypto1_t *cs, const uint8_t *pt, uint32_t n, uint32_t nfed,
                       uint8_t *framed);

/* Decrypt nbits framed bits (must be a multiple of 9, else returns 0 and
 * does not clock; nbits = 0 returns 0) into pt[0..nbits/9). Bytes
 * [0, nfed) are fed with the ciphertext and enc = true (tag side of {nr}).
 * Every byte is decrypted even after a parity error (keystream stays in
 * step); *parity_ok = all n parities right (set to false when returning 0;
 * may not be NULL). Returns n. */
uint32_t mf1_dec_frame(crypto1_t *cs, const uint8_t *framed, uint32_t nbits, uint32_t nfed,
                       uint8_t *pt, bool *parity_ok);

/* Encrypted ACK/NAK nibble: 4 keystream bits, LSB first, in = 0. The
 * result is the 4-bit frame value (bits 3..0, upper bits 0). */
uint8_t  mf1_enc_nibble(crypto1_t *cs, uint8_t nib);
uint8_t  mf1_dec_nibble(crypto1_t *cs, uint8_t enc);

/* Nested-auth nonce (36 framed bits; framed[4] bits 4..7 = 0).
 * Tag: crypto1_init_key(key); {nt} = nt XOR ks where the cipher is fed
 * uid XOR nt (wire order, enc = false); parity encrypted as above.
 * Reader: crypto1_init_key(key); recovers nt by feeding ({nt} XOR uid)
 * with enc = true; *parity_ok (may not be NULL) = all 4 parities right.
 * Both leave cs exactly where the first auth's crypto1_word(uid ^ nt)
 * leaves it, so {nr}{ar} follows with mf1_enc_frame/mf1_dec_frame. */
void     mf1_enc_nested_nt(crypto1_t *cs, const uint8_t key[6], uint32_t uid, uint32_t nt,
                           uint8_t framed[5]);
uint32_t mf1_dec_nested_nt(crypto1_t *cs, const uint8_t key[6], uint32_t uid,
                           const uint8_t framed[5], bool *parity_ok);

/* Big-endian (wire order) 32-bit load/store: b[0] = bits 31..24. */
uint32_t mf1_be32(const uint8_t b[4]);
void     mf1_put_be32(uint8_t b[4], uint32_t v);

#endif /* MF1_FRAME_H */

// SPDX-License-Identifier: MIT
/* ISO/IEC 14443 Type A codec, pure C (docs/m1-design.md §3.4).
 * CRC_A, parity, bit framing, 106 kbit/s modified-Miller TX encoding and
 * PICC bit un-framing. BEH-14A-*, BEH-CAP-*. No SDK includes. */
#ifndef ISO14A_H
#define ISO14A_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "rf_types.h"

#define ISO14A_TICK_FC 32u /* one Miller tick = 32/fc (unit of rf_action_t) */

uint16_t iso14a_crc(const uint8_t *data, size_t len);       /* CRC_A, init 0x6363 */
void     iso14a_append_crc(uint8_t *data, size_t len);      /* writes data[len], [len+1], LSB first */
bool     iso14a_check_crc(const uint8_t *data, size_t len); /* len includes the 2 CRC bytes */
uint8_t  iso14a_odd_parity(uint8_t b);                      /* bit making the 9-bit word odd */

/* Frame nbits of data (LSB-first) into bits_out (LSB-first packed). With
 * with_parity an odd parity bit follows each COMPLETE byte; a trailing
 * partial byte has none. Returns the number of bits produced, 0 if
 * max_bits is too small. */
size_t iso14a_frame_bits(const uint8_t *data, size_t nbits, bool with_parity,
                         uint8_t *bits_out, size_t max_bits);

/* Miller-encode bits (LSB-first packed) as SOF, data, EOF into run-length
 * merged actions (level 1 = carrier on, 0 = pause). Returns the action
 * count, 0 if max is too small. *last_pause_end_to_end_nfc (may be NULL) =
 * 1/fc from the end of the last pause to the end of the sequence. */
size_t iso14a_miller_encode(const uint8_t *bits, size_t nbits, rf_action_t *out,
                            size_t max, uint32_t *last_pause_end_to_end_nfc);

/* Frame delay time in 1/fc: n*128 + (last_bit_one ? 84 : 20). */
uint32_t iso14a_fdt_nfc(uint32_t n, bool last_bit_one);

/* Split decoded PICC bits (9 per byte: 8 LSB-first + odd parity) into
 * bytes. A trailing group of <9 bits is stored as one extra byte holding
 * only data bits, with *extra_bits = its length (e.g. 4-bit ACK/NAK);
 * *nbytes counts full bytes only. Parity error -> RF_PARITYERR (parsing
 * still completes); too little room -> RF_PARAM. */
rf_status_t iso14a_unframe(const uint8_t *bits, size_t nbits, uint8_t *bytes,
                           size_t max_bytes, size_t *nbytes, size_t *extra_bits);

/* ---------------- M2a additions (docs/m2a-design.md §3) ----------------
 * "Framed bits" = the exact bit sequence on air between SOF and EOF, data
 * bits LSB first with the odd parity bits in place, packed LSB-first
 * (bit i at bits[i >> 3] >> (i & 7)). Both directions use framed bits so
 * the FDT rule ("last bit" = last bit on air, possibly a parity bit) and
 * bit-oriented anticollision frames need no special cases. */

#define ISO14A_BIT_NFC      128u  /* one 106 kbit/s bit = 128/fc */
#define ISO14A_HALFBIT_NFC   64u  /* Manchester half-bit (PICC TX) */
#define ISO14A_MAX_FRAME_BYTES 66u /* 64 data + CRC: largest frame M2a handles */
#define ISO14A_MAX_FRAME_BITS  (ISO14A_MAX_FRAME_BYTES * 9u)

/* Bit-oriented (split) framing, ISO/IEC 14443-3 §6.4.4 anticollision:
 * frame data bits [first_bit, nbits) of the byte stream `data` (bit b =
 * data[b >> 3] >> (b & 7)). An odd parity bit follows every bit index
 * b with (b & 7) == 7, computed over the WHOLE byte data[b >> 3] (bits
 * before first_bit included: the split byte's parity covers the PCD part
 * and the PICC part). A trailing partial byte has no parity. first_bit = 0
 * is ordinary framing (same output as iso14a_frame_bits(.., true, ..)).
 * Returns the framed bit count, 0 if first_bit > nbits or max_bits is too
 * small (nbits == first_bit returns 0 too: nothing to send). */
size_t iso14a_frame_split(const uint8_t *data, size_t first_bit, size_t nbits,
                          uint8_t *bits_out, size_t max_bits);

/* Inverse of iso14a_frame_split: framed bits received for data bit
 * positions starting at first_bit -> data[] (bits below first_bit in
 * data[first_bit >> 3] are PRESERVED: the caller pre-fills the known
 * part of the split byte; bytes after it are overwritten). Parity is
 * checked over the whole byte. *ndata_bits (may be NULL) = first_bit +
 * data bits stored. Returns RF_OK, RF_PARITYERR (parsing completes; the
 * framed index of the first bad parity bit -> *bad_parity_at if non-NULL,
 * else unchanged), RF_PARAM (NULL data/bits, max_bytes too small). A
 * trailing group shorter than a byte(+parity) is stored without parity
 * check. */
rf_status_t iso14a_unframe_split(const uint8_t *bits, size_t nframed, size_t first_bit,
                                 uint8_t *data, size_t max_bytes, size_t *ndata_bits,
                                 size_t *bad_parity_at);

/* Framed bit index -> data bit index for a frame that started at data bit
 * first_bit (parity positions map to the data bit they protect, i.e. the
 * last bit of that byte). Used to locate a collision. */
size_t iso14a_framed_to_data_bit(size_t framed_index, size_t first_bit);

/* PICC -> PCD Manchester half-bit stream for the tag TX PIO program
 * (src/pio/rf_tx_manchester.pio): SOF (D = 1 0), each framed bit
 * (1 -> D = 1 0, 0 -> E = 0 1), EOF (F = 0 0), where 1 = subcarrier
 * (load-modulated) half of 64/fc. Packed LSB-first into 32-bit words (word
 * k bit j = half 32k + j), unused tail bits 0. Returns the half count
 * 2 * (nbits + 2), 0 if max_words is too small. RF_RAMFUNC. */
uint32_t iso14a_manchester_halves(const uint8_t *bits, size_t nbits,
                                  uint32_t *words, size_t max_words);

/* Value of framed bit nbits-1 (the "last bit" of FDT rules); false if 0. */
bool iso14a_last_bit(const uint8_t *bits, size_t nbits);

/* high level (src/proto/iso14a_reader.c, firmware only) */
rf_status_t iso14a_reqa(bool wupa, uint8_t atqa[2]);

#endif /* ISO14A_H */

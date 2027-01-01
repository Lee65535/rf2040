// SPDX-License-Identifier: MIT
/* 14A framing helpers of the reader exchange (docs/m3-design.md §3.8; M3-S1): the TX framer with
 * TxLastBit / CRC_A / ParityDisable and the two "new flash helpers" of the §3.8 table, the parity-ignore
 * unframe (PARITY_OFF / THRU) and the parity-as-data unframe (RX_RAW_PAR). Pure C (host-tested by
 * test_reader_frame; rf_reader.c calls them on core0 from flash).
 *
 * Framed bits = the exact bit sequence between SOF and EOF, packed LSB-first (iso14a.h "M2a additions").
 *
 * As built (§15.7 S1a):
 *  - rf_rd14a_frame with parity off sends the caller's bytes as the raw on-air bit stream ("9-bit framed
 *    TX": a host that wants parity bits packs them itself, PN532 ParityDisable), 8 * (len - 1) +
 *    last_bits bits; with parity on, ISO framing (odd parity after every COMPLETE byte, none after a
 *    partial last byte: a REQA is 7 bits). CRC_A is appended before framing and needs a full last byte.
 *  - Both unframes write at most max bytes and return the bytes the whole answer needs (> max: the
 *    caller reports RF_OVERFLOW); *last_bits = valid bits of the last byte, 0 = 8 (RxLastBits).
 *  - Parity-as-data packing [inf, O-4]: the framed stream as received, parity bits in place, n * 9 bits
 *    packed LSB-first, ceil(nbits / 8) bytes (nfcstatus.h: RxLen = ceil(9m / 8)). */
#ifndef RF_READER_FRAME_H
#define RF_READER_FRAME_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Frame tx[0..len) (+ CRC_A) for the 14A transport. last_bits 1..8 (0 = 8) in the last data byte.
 * Returns the framed bit count, 0 on error (len 0, last_bits > 8, crc with a partial last byte, len (+2)
 * above ISO14A_MAX_FRAME_BYTES, max_bits too small). */
size_t rf_rd14a_frame(const uint8_t *tx, size_t len, uint8_t last_bits, bool crc, bool parity,
                      uint8_t *bits, size_t max_bits);

/* Parity-ignore unframe: 9-bit groups -> bytes, the 9th (parity) bit dropped unchecked; a trailing group
 * of 1..8 bits -> one more byte with its data bits. Returns the byte count of the whole answer. */
size_t rf_rd14a_unframe_ignore(const uint8_t *bits, size_t nbits, uint8_t *out, size_t max, uint8_t *last_bits);

/* Parity-as-data unframe: every received bit (parity included) packed LSB-first: ceil(nbits / 8) bytes
 * returned; *ndata (may be NULL) = the de-interleaved byte count nbits / 9 (+ 1 for a trailing partial
 * group), the n of nfcstatus_from_xfer. *last_bits = nbits & 7 (0 = 8). */
size_t rf_rd14a_unframe_rawpar(const uint8_t *bits, size_t nbits, uint8_t *out, size_t max, uint8_t *last_bits,
                               size_t *ndata);

#endif /* RF_READER_FRAME_H */

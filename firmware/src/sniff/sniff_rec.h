// SPDX-License-Identifier: MIT
/* Sniff record ring (docs/m3-design.md §8.2 record, §8.3; M3-S6 pure part). Both sniff modes
 * (0x0005 tag-on capture, 0x0006 tag-off auth log) store one record per frame in the 16 KB record
 * ring of the reader arena (`sniff.rec`, §1.5); the host drains it with RF_OP_SNIFF_FETCH (I²C data
 * port, ≤ 256 B per fetch, §8.1) or CDC `/sniff`. Only core0 touches the ring (§8.3), so there is
 * no concurrency here: put and get run on the same core.
 *
 * Record on the wire and in the ring (little-endian, packed, no padding; §8.2 rf_sniff_rec_t):
 *   off 0  u32 t_nfc   1/fc ticks since sniff start (wraps after 316 s)
 *   off 4  u8  flags   RF_SNIFF_F_*
 *   off 5  u8  proto   RF_SNIFF_PROTO_14A (the only value in M3)
 *   off 6  u16 nbits   data bits (≤ RF_SNIFF_NBITS_MAX)
 *   off 8  data[(nbits + 7) / 8]                 LSB-first; unused high bits of a partial last byte 0
 *          parity[(nbytes + 7) / 8]              bit i (LSB-first) = received parity bit of byte i
 * nbytes = (nbits + 7) / 8. A partial last byte (a short frame such as the 7-bit REQA, a 4-bit
 * ACK/NAK) has no parity on air: its parity bit is 0 [inf].
 *
 * As built (§15 "fatsniff"), deviations from the §8.2 prototypes:
 *  - The ring is a struct (rf_sniff_ring_t) instead of (ring, cap, *wr) / (ring, cap, *rd, wr):
 *    put must know the read position to detect "full" (§8.3 "a full ring drops new records"), and the
 *    overflow flag must survive until the next stored record. Positions are free-running byte
 *    counters (mod 2^32); cap is a power of two (16384 in the arena), so indexing is a mask.
 *  - Flag bit4 RF_SNIFF_F_TRUNC [inf]: the record was cut, either at put (nbits > 2048) or at get
 *    (one record larger than the caller's buffer, e.g. a 296-byte record and the 256-byte I²C data
 *    port: get delivers its header + leading data and parity bytes with nbits reduced, so a fetch
 *    never stalls on a record that cannot fit).
 *  - rf_sniff_pack_14a(): framed 14A bits (rf_rx14a_decode / rf_tag14a_decode output: 8 data bits +
 *    odd parity per byte, or a split anticollision answer whose first group is 1..7 bits) -> data +
 *    parity bitmap + parity_err; the "parity packing" of §12.1.
 *
 * Pure C, no SDK, no libc. */
#ifndef SNIFF_REC_H
#define SNIFF_REC_H

#include <stdbool.h>
#include <stdint.h>

#define RF_SNIFF_F_DIR_T2R   0x01u   /* bit0: 0 reader->tag, 1 tag->reader */
#define RF_SNIFF_F_CRC_OK    0x02u   /* bit1 */
#define RF_SNIFF_F_PAR_ERR   0x04u   /* bit2 */
#define RF_SNIFF_F_OVERFLOW  0x08u   /* bit3: records were lost before this one (ring full or DMA overrun) */
#define RF_SNIFF_F_TRUNC     0x10u   /* bit4 [inf]: this record was cut (see header) */

#define RF_SNIFF_PROTO_14A   1u

#define RF_SNIFF_HDR_BYTES   8u
#define RF_SNIFF_NBITS_MAX   2048u
#define RF_SNIFF_REC_MAX     (RF_SNIFF_HDR_BYTES + RF_SNIFF_NBITS_MAX / 8u + RF_SNIFF_NBITS_MAX / 64u) /* 296 */

typedef struct __attribute__((packed)) {
    uint32_t t_nfc;
    uint8_t  flags;
    uint8_t  proto;
    uint16_t nbits;
} rf_sniff_rec_t;
_Static_assert(sizeof(rf_sniff_rec_t) == RF_SNIFF_HDR_BYTES, "rf_sniff_rec_t is 8 bytes");

typedef struct {
    uint8_t *buf;        /* cap bytes */
    uint32_t cap;        /* power of two, >= 16 */
    uint32_t wr, rd;     /* free-running byte positions; wr - rd = bytes stored */
    uint32_t dropped;    /* records refused because the ring was full (saturating) */
    uint8_t  ovf;        /* RF_SNIFF_F_OVERFLOW pending for the next stored record */
} rf_sniff_ring_t;

/* Bytes of a record with nbits data bits (header included). */
static inline uint32_t rf_sniff_rec_bytes(uint32_t nbits)
{
    uint32_t nb = (nbits + 7u) >> 3;
    return RF_SNIFF_HDR_BYTES + nb + ((nb + 7u) >> 3);
}

/* buf/cap: cap must be a power of two >= 16. Returns false (ring unusable: put/get return 0) otherwise. */
bool rf_sniff_ring_init(rf_sniff_ring_t *r, uint8_t *buf, uint32_t cap);

static inline uint32_t rf_sniff_ring_used(const rf_sniff_ring_t *r) { return r->wr - r->rd; }

/* Mark "records were lost" (DMA overrun, decoder restart): the next stored record carries
 * RF_SNIFF_F_OVERFLOW. */
static inline void rf_sniff_ring_mark_overflow(rf_sniff_ring_t *r) { r->ovf = 1u; }

/* Append one record. h->nbits > RF_SNIFF_NBITS_MAX is cut to RF_SNIFF_NBITS_MAX (+ RF_SNIFF_F_TRUNC).
 * data: (nbits + 7) / 8 bytes (may be NULL when nbits == 0); unused high bits of a partial last
 * byte are cleared in the ring. par: parity bitmap (may be NULL: all 0). A pending overflow is
 * OR-ed into the stored flags and cleared. Returns the bytes stored, or 0 if the record does not
 * fit (dropped; the next stored record carries RF_SNIFF_F_OVERFLOW). */
uint32_t rf_sniff_rec_put(rf_sniff_ring_t *r, const rf_sniff_rec_t *h, const uint8_t *data,
                          const uint8_t *par);

/* Copy whole records, oldest first, into out[0..max) and remove them. Stops before the first record
 * that does not fit, except that a FIRST record larger than max is delivered cut to fit (header +
 * leading data + matching parity bytes, nbits reduced, RF_SNIFF_F_TRUNC) and removed whole, so the
 * reader never stalls. max < RF_SNIFF_HDR_BYTES + 2 copies nothing. Returns the bytes written (0 =
 * none pending). */
uint32_t rf_sniff_rec_get(rf_sniff_ring_t *r, uint8_t *out, uint32_t max);

/* Parse one record from a linear buffer (a fetch result): header into *h, pointers to its data and
 * parity bytes. Returns the record's byte length, 0 if p[0..n) holds no complete record. */
uint32_t rf_sniff_rec_parse(const uint8_t *p, uint32_t n, rf_sniff_rec_t *h, const uint8_t **data,
                            const uint8_t **par);

/* ISO 14443A framed bits (bit i = framed[i >> 3] >> (i & 7), on-air order) -> data bits + parity
 * bitmap + parity_err. The frame is a sequence of groups, each followed by its odd parity bit: group
 * 0 has first_bits data bits (1..8; 0 means 8), every later group 8; a trailing group without its
 * parity bit is data only.
 *  - first_bits = 8: an ordinary byte-aligned frame (8 data bits LSB-first + parity per byte).
 *  - first_bits = 1..7: a PICC answer to a bit-oriented anticollision frame (ISO 14443-3 split byte:
 *    the reader sent the low 8 - first_bits bits of the byte, NVB low nibble = 8 - first_bits, and
 *    the PICC sends the rest, then the parity of the WHOLE byte). S6 takes the split from the sniffed
 *    reader frame's NVB. The split head's parity bit covers bits the reader sent, so it is stored but
 *    not checked here.
 * data: the data bits packed back to back, LSB-first, as received ((*nbits + 7) / 8 bytes written,
 * a partial last byte's high bits 0). With a split head the bytes are not UID-aligned: appending
 * them to the reader frame's trailing partial byte rebuilds the aligned bytes (§15.5 [inf]).
 * par: bit g = the received parity bit of group g (0 for a trailing group without one; with
 * first_bits = 8 group g = data byte g, as in §8.3); ((*nbits + 7) / 8 + 7) / 8 bytes suffice.
 * *nbits = data bits stored. Returns true if every checked parity (each whole 8-bit group's) is odd
 * and no whole group lost its parity bit (false -> RF_SNIFF_F_PAR_ERR). data_max / par_max bound the
 * writes: excess bits are not stored and *nbits counts only the stored ones. */
bool rf_sniff_pack_14a(const uint8_t *framed, uint32_t nframed, uint32_t first_bits, uint8_t *data,
                       uint32_t data_max, uint8_t *par, uint32_t par_max, uint32_t *nbits);

#endif /* SNIFF_REC_H */

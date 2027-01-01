// SPDX-License-Identifier: MIT
/* FeliCa / NFC-F wire constants, CRC-16 and wire-frame helpers,
 * pure C (docs/m2c-felica-design.md §2.1, §3). No SDK includes: built by
 * the firmware and by tests/host.
 *
 * Written fresh (contract §0: the CRC and all radio code are new; nothing
 * from RFAL/ST25R). Packet convention (the FeLeeCa donor's): pkt[0] = LEN
 * (counts itself), pkt[1] = command / response code, CRC excluded. Every
 * FeliCa API passes packets this way.
 *
 * Time units: "nfc" = 1/fc (fc = 13.56 MHz). Convert with rf_ratio.h only:
 * tag ticks = nfc * RF_TAG_TICKS_PER_FC_RATIO (5 at both clock ratios),
 * clk_sys cycles = RF_CYC_PER_NFC(nfc) (25 | 10 per 1/fc). */
#ifndef FELICA_FRAME_H
#define FELICA_FRAME_H

#include <stddef.h>
#include <stdint.h>

#include "rf_ratio.h"
#include "rf_types.h"

/* ---- bit timing (§2.1) ---- */
#define FELICA_D               2u      /* base rate 212 kbit/s. At 424, halve the bit period. */
#define FELICA_HALF_NFC        (64u / FELICA_D)          /* 32: Manchester half-bit */
#define FELICA_BIT_NFC         (2u * FELICA_HALF_NFC)    /* 64 */
#define FELICA_SLOT0_NFC       32768u  /* command end -> slot 0 start (2.417 ms) */
#define FELICA_SLOT_NFC        16384u  /* slot length (1.208 ms) */
#define FELICA_PMM_T_NFC       4096u   /* PMm timeout unit T (0.302 ms) */

/* the same in tag ticks (5 per 1/fc at both ratios) */
#define FELICA_HALF_TICKS      (FELICA_HALF_NFC * RF_TAG_TICKS_PER_FC_RATIO)  /* 160 */
#define FELICA_BIT_TICKS       (FELICA_BIT_NFC * RF_TAG_TICKS_PER_FC_RATIO)   /* 320 */

/* ---- response timing defaults (§2.2); -D overridable [O-S1.1] ---- */
#ifndef FELICA_TAG_SLOT_OFFSET_NFC
#define FELICA_TAG_SLOT_OFFSET_NFC 0u     /* tag: extra delay inside the slot */
#endif
#ifndef FELICA_TAG_MIN_TURN_NFC
#define FELICA_TAG_MIN_TURN_NFC    3072u  /* ~227 us: clear FeLeeCa RX mask (~189 us) within the 300 us IRQ budget */
#endif
#ifndef FELICA_RD_EARLY_NFC
#define FELICA_RD_EARLY_NFC        512u   /* reader: Polling RX opens this much before slot 0 */
#endif
#ifndef FELICA_RD_MIN_TURN_NFC
#define FELICA_RD_MIN_TURN_NFC     256u   /* reader: other commands, RX open after TX end */
#endif
#ifndef FELICA_RD_TAIL_NFC
#define FELICA_RD_TAIL_NFC         512u   /* reader: Polling RX window closes this long after the last slot (S2) */
#endif

/* ---- framing (§3) ---- */
#define FELICA_PREAMBLE_BYTES  6u      /* reader TX: 6 x 00 */
#define FELICA_SYNC0 0xB2u
#define FELICA_SYNC1 0x4Du
#define FELICA_PKT_MAX         255u    /* LEN max; packet = LEN..data, CRC excluded */
#define FELICA_WIRE_MAX        (FELICA_PREAMBLE_BYTES + 2u + FELICA_PKT_MAX + 2u)
#define FELICA_BODY_MAX        (2u + FELICA_PKT_MAX + 2u)  /* felica_frame_body() output max */

/* RX defaults shared by both decoders (felica_codec.h) */
#ifndef FELICA_RX_MIN_PREAMBLE_BITS
#define FELICA_RX_MIN_PREAMBLE_BITS 16u /* zero bits required before B2 4D */
#endif

/* One CRC-16/XMODEM step (poly 0x1021, MSB first). Always inlined: usable
 * from RF_RAMFUNC code (the streaming tag decoder, the tag TX encoder)
 * without a flash call at any optimisation level (-Os would otherwise keep
 * an out-of-line copy in .text). */
static inline __attribute__((always_inline)) uint16_t felica_crc_byte(uint16_t crc, uint8_t b)
{
    /* loop-free bytewise form of the MSB-first shift register (x = the 8
     * bits leaving it; the poly 0x1021 = x^12 + x^5 + 1 terms fold in) */
    uint32_t x = ((uint32_t)crc >> 8) ^ b;
    x ^= x >> 4;
    return (uint16_t)(((uint32_t)crc << 8) ^ (x << 12) ^ (x << 5) ^ x);
}

/* CRC-16/XMODEM: poly 0x1021, init 0x0000, no reflection, xorout 0
 * (check "123456789" = 0x31C3). Over LEN..data; sent high byte first.
 * RF_RAMFUNC (felica_picc_halves is tag-path code) [O-S1.2]. */
uint16_t felica_crc(const uint8_t *p, size_t n);

/* Wire bytes after the preamble: B2 4D, pkt[0..pkt[0]-1], CRC hi, lo.
 * Returns the byte count (pkt[0] + 4), 0 if pkt/out is NULL, pkt[0] < 2,
 * pkt[0] > FELICA_PKT_MAX or max too small. RF_RAMFUNC. */
size_t felica_frame_body(const uint8_t *pkt, uint8_t *out, size_t max);

#endif /* FELICA_FRAME_H */

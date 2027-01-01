// SPDX-License-Identifier: MIT
/* PN532 host-link frames (docs/m3-design.md §6.1; M3-S4 pure subset).
 *
 * Protocol facts from NXP UM0701 §6.2 (public): no GPL source used.
 *   normal    00 | 00 FF | LEN | LCS | TFI PD0..PDn | DCS | 00     LEN = 1..255, LEN + LCS = 0 (mod 256)
 *   extended  00 | 00 FF | FF FF | LENm LENl | LCS | TFI ... | DCS | 00   LENm + LENl + LCS = 0
 *   ACK       00 00 FF 00 FF 00          NACK  00 00 FF FF 00 00
 *   error     00 00 FF 01 FF 7F 81 00    (application-level "syntax error" frame)
 *   TFI + sum(PD) + DCS = 0 (mod 256); TFI = D4 host -> PN532, D5 PN532 -> host.
 *   HSU wake-up: a host (libnfc pn532_uart) sends 55 55 00 00 ... before the first frame.
 *
 * Parser (pn_rx_byte), one byte at a time, no allocation, no libc:
 *   - Sync is "00 FF" anywhere (the preamble 00 is optional; any number of leading 00 is skipped).
 *     0x55 and every other non-sync byte outside a frame are skipped.
 *   - After the sync: LEN 00 + FF -> ACK; LEN FF + 00 -> NACK; LEN FF + FF -> extended header;
 *     LEN FF + 01 -> a normal 255-byte frame; otherwise LEN + LCS must be 0.
 *   - The event is returned at the DCS byte (the postamble is not waited for; it is skipped as
 *     garbage by the next scan).
 *   - Resync (rf2040 choice): when a HEADER check fails (LCS, extended LCS, length 0 or above
 *     PN532_BODY_MAX), the header bytes after the failed "00 FF" are scanned again, so a sync
 *     pattern hidden in a bad header (garbage "00 FF 05" directly followed by a real frame) is not
 *     lost. Bytes of a BODY are not rescanned: a bad DCS drops the frame (the host retries; a PN532
 *     ignores a frame with a bad checksum too, it does not answer it).
 *   - A frame whose body is exactly { 0x7F } is reported as PN_RX_ERRFRAME (the error frame); any
 *     other well-formed frame is PN_RX_FRAME with body[0] = TFI (the command layer checks D4).
 *
 * rf2040 additions to the §6.1 struct (recorded in §15.4): prev/wake_run/wake for the HSU wake-up
 * count (a run of >= 2 bytes 0x55 outside a frame counts once: the session layer treats it as a
 * host reconnect while a command is in flight, §6.2 "Host disconnect"), hdr/hn for the header
 * rescan, pend/pn/pi for rescanned bytes left over after an event. */
#ifndef PN532_FRAME_H
#define PN532_FRAME_H

#include <stdbool.h>
#include <stdint.h>

#define PN532_BODY_MAX  265u                     /* TFI + PD0..PDn, extended frame cap */
#define PN532_NORMAL_MAX 254u                    /* pn_build_frame: extended if n > 254 (§6.1) */
#define PN532_FRAME_MAX (PN532_BODY_MAX + 10u)   /* 00 00 FF FF FF LM LL LCS body DCS 00 */
#define PN532_ACK_LEN   6u
#define PN532_NACK_LEN  6u
#define PN532_ERR_LEN   8u

typedef enum { PN_RX_NONE = 0, PN_RX_FRAME, PN_RX_ACK, PN_RX_NACK, PN_RX_ERRFRAME, PN_RX_BAD } pn_rx_ev_t;

typedef struct {
    uint8_t  st;                            /* parser state (pn_frame.c) */
    uint16_t len, idx; uint8_t sum;         /* body length, bytes received, running TFI+PD sum */
    uint8_t  body[PN532_BODY_MAX];          /* body[0] = TFI (0xD4 host -> PN532); valid after PN_RX_FRAME
                                               until the next byte is fed */
    uint32_t bad_lcs, bad_dcs, resync;      /* counters: header checksum / length, body checksum,
                                               header rescans */
    /* rf2040 additions */
    uint8_t  prev;                          /* last byte seen in the scan states (00 -> "00 FF" sync) */
    uint8_t  wake_run;                      /* consecutive 0x55 outside a frame */
    uint32_t wake;                          /* HSU wake-up runs seen (>= 2 x 0x55) */
    uint8_t  hdr[4]; uint8_t hn;            /* header bytes after the sync (rescan on a header error) */
    uint8_t  pend[8]; uint8_t pn, pi;       /* rescanned bytes not yet consumed (after an event) */
} pn_rx_t;

/* Another protocol may start only outside a PN532 frame. State zero is S_SCAN in pn532_frame.c.
 * A pending header rescan also owns the next byte. */
static inline bool pn_rx_scanning(const pn_rx_t *p) { return p->st == 0u && p->pi == p->pn; }

void       pn_rx_reset(pn_rx_t *p);         /* counters are kept; use pn_rx_init for a fresh parser */
void       pn_rx_init(pn_rx_t *p);          /* reset + zero the counters */
pn_rx_ev_t pn_rx_byte(pn_rx_t *p, uint8_t b);   /* 00 FF sync anywhere; 0x55 preamble and leading 00s
                                                   are skipped (HSU wake-up); LCS/DCS checked */

/* Builders: return the number of bytes written to out (0 = n out of range). out must hold
 * PN532_FRAME_MAX bytes for pn_build_frame. body/n is TFI + PD (1..PN532_BODY_MAX); extended if
 * n > 254. */
uint32_t   pn_build_frame(uint8_t *out, const uint8_t *body, uint16_t n);
uint32_t   pn_build_ack(uint8_t *out);      /* 00 00 FF 00 FF 00 */
uint32_t   pn_build_nack(uint8_t *out);     /* 00 00 FF FF 00 00 */
uint32_t   pn_build_error(uint8_t *out);    /* 00 00 FF 01 FF 7F 81 00 (syntax error frame) */

#endif /* PN532_FRAME_H */

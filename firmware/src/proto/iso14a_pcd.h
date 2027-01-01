// SPDX-License-Identifier: MIT
/* ISO/IEC 14443-3 Type A reader (PCD) logic, pure C (docs/m2a-design.md §7;
 * FR-14A-1): REQA/WUPA, bit-oriented anticollision over cascade levels 1..3
 * with collision resolution, SELECT, re-select of a known UID
 * (docs/m2b-design.md §8), HLTA and standard-frame transceive
 * (parity, CRC_A, 4-bit ACK/NAK). The air interface is injected as a
 * bit-level transfer (iso14a_pcd_xfer_fn): the firmware binds it to the RF
 * engine (src/proto/iso14a_reader.c), host tests bind it to a virtual air.
 * All frames cross that interface as FRAMED bits (iso14a.h: data bits LSB
 * first with the odd parity bits in place, packed LSB-first). Runs from
 * flash between frames; no SDK includes; host-testable.
 *
 * Clean-room: written from ISO/IEC 14443-2/-3 (public). */
#ifndef ISO14A_PCD_H
#define ISO14A_PCD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "rf_types.h"

#define ISO14A_PCD_FDT_N           9u    /* FDT n for every frame this module sends */
#define ISO14A_PCD_CT              0x88u /* cascade tag, first byte of a non-final UID CLn */
#define ISO14A_PCD_SAK_CASCADE     0x04u /* SAK bit: UID not complete */
/* Bound on bit-collision rounds per cascade level (NFR-4): at most this many
 * ANTICOLLISION answers with a collision are resolved per level, i.e. at most
 * ISO14A_PCD_MAX_COLL_ROUNDS + 1 ANTICOLLISION frames per level. Each round
 * fixes at least one more UID bit, so a legitimate population never needs
 * more than 32 (a collision can only first occur in the 32 UID bits). */
#define ISO14A_PCD_MAX_COLL_ROUNDS 32u

/* One PCD frame + its receive window, as handed to the transport. */
typedef struct {
    const uint8_t *bits;        /* framed TX bits (LSB-first packed) */
    uint32_t       nbits;       /* framed TX bit count (7 for a short frame) */
    uint32_t       fdt_n;       /* expected FDT n of the answer (ISO14A_PCD_FDT_N) */
    uint32_t       rx_wait_nfc; /* extra time after FDT(n) for the PICC SOF, 1/fc (0 = exact FDT) */
    uint32_t       rx_max_bits; /* framed RX bound (sizes the RX window); 0 = expect no answer */
} iso14a_pcd_tx_t;

/* Receive side of one transfer. The caller sets bits/max_bits; the
 * transport writes nbits and coll_bit. */
typedef struct {
    uint8_t *bits;              /* in: buffer for framed RX bits (LSB-first packed) */
    uint32_t max_bits;          /* in: capacity of bits[] in bits */
    uint32_t nbits;             /* out: framed bits received (SOF/EOF excluded) */
    int32_t  coll_bit;          /* out: first collided framed index, or -1 */
} iso14a_pcd_rx_t;

/* Bit-level transport: send tx, receive into rx. Returns RF_OK (rx filled,
 * coll_bit = -1; nbits may be 0 if nothing was expected), RF_COLLISION (rx
 * filled with what was decoded, coll_bit >= 0; at the collided positions
 * bits[] holds a 1, i.e. the OR of the answers), RF_NORESP (no SOF in the
 * window), RF_FRAMEERR, RF_OVERFLOW, RF_TIMEOUT or RF_FIELD_OFF. */
typedef rf_status_t (*iso14a_pcd_xfer_fn)(void *ctx, const iso14a_pcd_tx_t *tx, iso14a_pcd_rx_t *rx);

/* A reader instance: the transport and its context. */
typedef struct {
    iso14a_pcd_xfer_fn xfer;
    void              *ctx;
} iso14a_pcd_t;

/* An activated card. uid holds the complete UID with the cascade tags
 * stripped (uid_len 4, 7 or 10; 0 = none); sak = the SAK of the LAST
 * cascade level. */
typedef struct {
    uint8_t uid[10];
    uint8_t uid_len;
    uint8_t atqa[2];
    uint8_t sak;
} iso14a_card_t;

/* REQA (wupa = false, 0x26) or WUPA (0x52) as a 7-bit short frame (no
 * parity); expects ATQA = 2 bytes with parity (18 framed bits), FDT n = 9.
 * atqa[] is always written (zeros when nothing usable was received).
 * Returns RF_OK; RF_COLLISION when several PICCs answered with different
 * ATQAs (atqa = bitwise OR of the answers, parity not checked; normal with
 * several cards in the field: continue with iso14a_pcd_select);
 * RF_PARITYERR (atqa filled anyway); RF_FRAMEERR if the answer is not 18
 * framed bits; RF_PARAM (NULL argument); else the transport status
 * (RF_NORESP, RF_OVERFLOW, ...). */
rf_status_t iso14a_pcd_request(iso14a_pcd_t *p, bool wupa, uint8_t atqa[2]);

/* Anticollision + SELECT over cascade levels 1..3, to be called while the
 * PICCs are in READY (after an ATQA, even a collided one). Per level (SEL
 * 0x93/0x95/0x97): ANTICOLLISION with NVB 0x20; on a bit collision the known
 * bits below the collided UID-CLn data bit are kept, that bit is set to 1
 * and the ANTICOLLISION is resent with NVB = 16 * bytes + bits (bytes incl.
 * SEL and NVB) as a split frame; the PICCs answer the remainder of
 * UID-CLn + BCC (<= ISO14A_PCD_MAX_COLL_ROUNDS collided rounds). Hence among
 * several PICCs the one with a 1 at every collided position is selected
 * (deterministic). A collision reported on a parity position (all data bits
 * of that byte agree) keeps the received byte and does not force a bit.
 * Parity errors in the byte holding the collision and after it are ignored.
 * Then BCC check, SELECT (SEL 70 UID-CLn BCC CRC_A) -> SAK + CRC_A; the
 * cascade bit (SAK & 0x04) selects the next level, the CT (0x88) is stripped.
 * card->uid/uid_len/sak are written (uid_len = 0 unless RF_OK); card->atqa is
 * not touched. Returns RF_OK; RF_COLLISION (round bound exceeded, or the
 * SAK answers collided); RF_CRCERR (bad BCC, bad SAK CRC_A); RF_PARITYERR;
 * RF_FRAMEERR (wrong answer length, collision index outside the answer,
 * cascade bit at level 3 or cascade without CT); RF_PARAM (NULL argument);
 * else the transport status (RF_NORESP, RF_OVERFLOW, ...). */
rf_status_t iso14a_pcd_select(iso14a_pcd_t *p, iso14a_card_t *card);

/* iso14a_pcd_request + iso14a_pcd_select. card->atqa = the (possibly
 * OR-combined) ATQA. Returns the request status if it is neither RF_OK nor
 * RF_COLLISION (card->uid_len = 0), else the select status. */
rf_status_t iso14a_pcd_activate(iso14a_pcd_t *p, bool wupa, iso14a_card_t *card);

/* Re-select ONE known card (card->uid / uid_len from an earlier
 * activation) without anticollision: REQA (wupa = false) or WUPA, then per
 * cascade level SELECT (SEL 70 UID-CLn BCC CRC_A) with the known UID-CLn
 * (CT + 3 UID bytes on non-final levels). Under ISO/IEC 14443-3 every other
 * PICC in READY receives a SELECT for another UID and falls back to IDLE /
 * HALT without answering, so only that card ends up ACTIVE, however many
 * the request woke (an iso14a_pcd_activate after WUPA would select whichever
 * wins the anticollision). card->uid / uid_len are inputs and are never
 * changed; card->atqa is written as by iso14a_pcd_request, card->sak on
 * RF_OK. Returns RF_OK; RF_PARAM (NULL argument, uid_len not 4/7/10); the
 * request status if it is neither RF_OK nor RF_COLLISION; RF_NORESP (no SAK: that
 * card is not in the field / not woken); RF_FRAMEERR (SAK cascade bit
 * inconsistent with uid_len, wrong answer length); RF_CRCERR /
 * RF_PARITYERR; else the transport status. */
rf_status_t iso14a_pcd_reselect(iso14a_pcd_t *p, bool wupa, iso14a_card_t *card);

/* HLTA (50 00 CRC_A) with a short receive window (one byte at FDT n = 9):
 * a PICC that executes HLTA stays silent. Returns RF_OK when silent; if
 * something answered: RF_FRAMEERR (a frame was decoded), RF_COLLISION, or the
 * transport status (RF_FRAMEERR, RF_OVERFLOW, RF_TIMEOUT, RF_FIELD_OFF);
 * RF_PARAM (NULL argument). */
rf_status_t iso14a_pcd_hlta(iso14a_pcd_t *p);

/* Standard frame exchange with an ACTIVE PICC. Sends tx[0..tx_len) with
 * parity (+ CRC_A when tx_crc; tx_len + CRC <= ISO14A_MAX_FRAME_BYTES).
 * Receive window: rx_max (+2 when rx_crc) bytes, capped at
 * ISO14A_MAX_FRAME_BYTES, x 9 framed bits (at least 4 when nibble is
 * non-NULL), FDT n = 9 + wait_nfc (1/fc) of extra tolerance.
 * - an answer of exactly 4 framed bits (ACK/NAK) -> *nibble (low 4 bits),
 *   *rx_len = 0, RF_OK (RF_FRAMEERR if nibble is NULL);
 * - otherwise whole bytes (else RF_FRAMEERR) are unframed into rx[]:
 *   RF_PARITYERR on a parity error, then with rx_crc CRC_A is checked
 *   (RF_CRCERR, also for answers shorter than 2 bytes) and stripped.
 *   *rx_len = data bytes (also written on RF_PARITYERR/RF_CRCERR, for
 *   diagnostics). An answer that does not fit rx_max -> RF_PARAM.
 * With a zero receive window (rx_max 0, !rx_crc, nibble NULL) the frame is
 * sent only: RF_OK when nothing came back.
 * Other returns: RF_PARAM (NULL p/rx_len, tx_len 0, NULL tx/rx with nonzero
 * length, frame too long); RF_NORESP and other transport statuses passed
 * through (RF_COLLISION, RF_FRAMEERR, RF_OVERFLOW, ...). *rx_len is 0 on
 * every error except RF_PARITYERR/RF_CRCERR; *nibble is untouched unless a
 * nibble was received. */
rf_status_t iso14a_pcd_transceive(iso14a_pcd_t *p, const uint8_t *tx, size_t tx_len, bool tx_crc,
                                  uint8_t *rx, size_t rx_max, size_t *rx_len, bool rx_crc,
                                  uint8_t *nibble, uint32_t wait_nfc);

#endif /* ISO14A_PCD_H */

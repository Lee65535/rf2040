// SPDX-License-Identifier: MIT
/* MIFARE Classic reader (PCD) transaction layer (docs/m2b-design.md §7,
 * FR-MF1-1): AUTH 60/61 (first and nested), READ, WRITE, value operations,
 * TRANSFER, HALT and nonce capture, on top of an iso14a_pcd_t transport.
 * Pure C, no SDK; runs from flash between frames (not RF_RAMFUNC).
 *
 * Ported from FeLeeCa mifare_reader.[ch] (project owner's code, D11): the
 * transaction logic; the donor split every step into build/parse helpers
 * around caller-owned buffers, here each call does the whole transfer
 * through pcd->xfer with FRAMED bits (iso14a.h) built by mf1_frame.
 *
 * Wire timing: every frame is sent with FDT n = 9; the receive window is
 * sized per expected answer (36 framed bits for a nonce or {at}, 4 for
 * ACK/NAK, 162 for a READ answer) plus rx_wait_nfc, the time the answer may
 * start after FDT(9), chosen per command (window = 128 + wait + (bits + 4)
 * * 128 /fc, iso14a_reader.c; the capture always runs the whole window with
 * IRQs masked, NFR-4 bound 50 ms):
 *  - MF1_RX_WAIT_WRITE_NFC (135600/fc = 10 ms) for the WRITE data phase and
 *    TRANSFER: a genuine card ACKs them only after programming its EEPROM
 *    (MF1S50yyX/V1 / MF1S70yyX/V1 command timing: TTimeOut 10 ms for WRITE
 *    part 2 and TRANSFER; ms-range on silicon). The 1280/fc of the NTAG
 *    demo would turn a successful write into RF_NORESP and drop a session
 *    the card still holds;
 *  - MF1_RX_WAIT_OPERAND_NFC (13560/fc = 1 ms) for the INCR/DECR/RESTORE
 *    operand: silence means success, so a NAK must be caught however late
 *    it comes within the data sheet's ~1 ms;
 *  - MF1_RX_WAIT_NFC (4096/fc ~ 302 us, 32 FDT slots: answers up to n = 41)
 *    for AUTH (nt, {at}), READ, the WRITE / value command phase and HALT:
 *    answers a card computes without an EEPROM write. Real cards answer at
 *    n = 9; an rf2040 emulator answers later because its tag path is CPU
 *    work, constant in clk_sys and so 2.5x longer in 1/fc at 135.6 MHz
 *    (docs/clk-ratio-design.md §3, measured on the real ELF with an M0+
 *    cycle model, before the streaming decoder: READ 31.1k clk_sys -> n = 12
 *    at 339 MHz, n = 26 at 135.6 MHz; {nr}{ar} -> {at} 21.9k -> n = 9 / 19;
 *    as built: READ n = 10..11 / 23..24, {at} n = 9 / 13). The same value at
 *    both ratios (a reader must catch either emulator build); 1280/fc (10
 *    slots, n <= 19) missed the 10x READ. The cost: a silent card (wrong
 *    key on a hardened card) costs the whole window per {nr}{ar}, +2816/fc
 *    = +208 us per key, ~+0.1 s per 512-key dictionary run.
 *  The longer windows cost their full length in IRQ-masked time on every
 *  call (10 ms per WRITE / TRANSFER), well inside the 50 ms engine bound.
 *  A 10 ms capture on an idle carrier records nothing with the
 *  subcarrier-rate comparator the binding assumes for long answers; with a
 *  raw carrier-rate comparator it would fill RX_MAX_WORDS and report
 *  RF_OVERFLOW (detected, never wrong data) -- as a 162-bit READ answer
 *  already would there (T4 decides the comparator).
 *
 * Decisions beyond the contract:
 *  - Any failure after a send (transport error, NAK, parity/CRC error,
 *    AUTHERR) clears `authed`: the card has dropped the session or the
 *    keystream is out of step. Argument errors (RF_PARAM) and "not
 *    authenticated" checks happen before anything is sent and leave
 *    `authed` as it was.
 *  - READ/WRITE/value/TRANSFER/HALT without a session return RF_AUTHERR
 *    without sending.
 *  - A 4-bit answer is decrypted as an encrypted ACK/NAK nibble; 0xA is ACK,
 *    anything else is a NAK (RF_NAK; 0x4 permission, 0x5 transmission
 *    error). A 4-bit answer to the AUTH command (clear first AUTH: plain;
 *    nested: encrypted) is a NAK -> RF_NAK.
 *  - A 4-bit answer to {nr}{ar} is an encrypted NACK: the card refused the
 *    authentication -> RF_AUTHERR (as silence), last.nack / last.nack_enc
 *    record it. Non-hardened MF1S50/70 and most clones NACK instead of
 *    staying silent when all 8 encrypted parities of {nr}{ar} were right
 *    but ar was wrong (the darkside leak: 1/256 per wrong key; some clones
 *    on every failure), so callers that move on after RF_AUTHERR (the
 *    dictionary) must not see RF_NAK there.
 *  - A 4-bit ACK to a value operand (the card normally stays silent) counts
 *    as success.
 *  - Parity errors on a received nonce / {at} / READ data -> RF_PARITYERR;
 *    {at} with the wrong value -> RF_AUTHERR even if its parity is wrong.
 *  - HALT sends the encrypted HLTA; silence = success. Afterwards authed is
 *    false either way and the caller re-activates.
 *  - The reader nonce advances (xorshift32, division-free) after every
 *    {nr} that was actually sent. */
#ifndef MF1_READER_H
#define MF1_READER_H

#include <stdbool.h>
#include <stdint.h>

#include "crypto1.h"
#include "iso14a_pcd.h"
#include "mf1_frame.h"

#define MF1_CMD_AUTH_A    0x60u
#define MF1_CMD_AUTH_B    0x61u
#define MF1_CMD_READ      0x30u
#define MF1_CMD_WRITE     0xA0u
#define MF1_CMD_DECREMENT 0xC0u
#define MF1_CMD_INCREMENT 0xC1u
#define MF1_CMD_RESTORE   0xC2u
#define MF1_CMD_TRANSFER  0xB0u
#define MF1_CMD_HALT      0x50u
#define MF1_NIBBLE_ACK    0x0Au
/* Receive tolerance past FDT(n = 9), 1/fc (see "Wire timing" above). */
#define MF1_RX_WAIT_NFC          4096u    /* AUTH, READ, command phases, HALT (both ratios) */
#define MF1_RX_WAIT_OPERAND_NFC  13560u   /* value operand (1 ms): silence = success */
#define MF1_RX_WAIT_WRITE_NFC    135600u  /* WRITE data phase, TRANSFER (10 ms) */

typedef struct {
    uint32_t nt;          /* plain nt (nested: decrypted) */
    uint8_t  nt_framed[5];/* nt as received (36 framed bits; nested = encrypted) */
    uint32_t nr_enc, ar_enc, at_enc;
    uint8_t  nrar_par;    /* 8 parity bits sent with {nr}{ar}, bit i = byte i */
    uint8_t  at_par;      /* 4 parity bits received with {at} */
    bool     nested;
    bool     nack;        /* {nr}{ar} was answered with a 4-bit NACK (RF_AUTHERR) */
    uint8_t  nack_enc;    /* that NACK as received (encrypted, 4 bits; plain 0x5
                             on genuine cards: ks = nack_enc ^ 0x5, M2c darkside) */
} mf1_auth_trace_t;

typedef struct {
    iso14a_pcd_t *pcd;
    crypto1_t cs;
    bool      authed;
    uint32_t  uid;        /* cipher UID */
    uint32_t  nr;         /* next reader nonce (set for determinism) */
    mf1_auth_trace_t last;/* last auth attempt (valid up to the step reached) */
} mf1_reader_t;

/* card may be NULL (cipher UID 0). The cipher UID is the last four UID
 * bytes of the activated card (4B: uid[0..3], 7B: uid[3..6]; big-endian).
 * nr starts at a fixed non-zero constant. */
void        mf1_reader_init(mf1_reader_t *r, iso14a_pcd_t *pcd, const iso14a_card_t *card);

/* First auth when !authed, nested auth (encrypted AUTH, encrypted nt) when
 * authed. RF_OK; RF_AUTHERR (the card refused {nr}{ar}: no answer, or a
 * 4-bit NACK (last.nack); or a wrong {at}); RF_NAK (4-bit answer to the AUTH
 * command); RF_PARITYERR; RF_FRAMEERR (wrong answer length); RF_NORESP (no
 * nt); RF_PARAM (NULL, keytype > 1); other transport errors. Any failure
 * clears authed. last is filled as far as the handshake got. */
rf_status_t mf1_reader_auth(mf1_reader_t *r, uint8_t block, uint8_t keytype, const uint8_t key[6]);

/* Clear AUTH only, return the plain nt and stop (no {nr}{ar}): nonce
 * collection (M2c). Leaves the card in AUTH_SENT; caller re-activates.
 * Always sent in clear and always clears authed. */
rf_status_t mf1_reader_get_nt(mf1_reader_t *r, uint8_t block, uint8_t keytype, uint32_t *nt);

rf_status_t mf1_reader_read (mf1_reader_t *r, uint8_t block, uint8_t out[16]);
rf_status_t mf1_reader_write(mf1_reader_t *r, uint8_t block, const uint8_t in[16]);
/* cmd = MF1_CMD_DECREMENT / INCREMENT / RESTORE (RESTORE sends the operand
 * as given; pass 0). Result lands in the card's transfer buffer. */
rf_status_t mf1_reader_value(mf1_reader_t *r, uint8_t cmd, uint8_t block, int32_t operand);
rf_status_t mf1_reader_transfer(mf1_reader_t *r, uint8_t block);
rf_status_t mf1_reader_halt(mf1_reader_t *r);

#endif /* MF1_READER_H */

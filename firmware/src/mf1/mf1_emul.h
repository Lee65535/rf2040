// SPDX-License-Identifier: MIT
/* MIFARE Classic tag personality (docs/m2b-design.md §6, BEH-EMU-3): MF1
 * 1K/4K with a 4- or 7-byte UID, on top of the ISO14443A PICC
 * (iso14a_picc.h) through its raw hook: the PICC does REQA/WUPA,
 * anticollision and SELECT; every later frame of the ACTIVE state reaches
 * mf1_emul_on_raw as framed bits (iso14a.h) and the answer goes back as
 * framed bits, encrypted parity in place. Pure C, no SDK, no libc, no heap;
 * host-testable.
 *
 * Ported from FeLeeCa mifare_emu.c (project owner's code, D11): the state
 * machine (auth, nested auth, READ with trailer masking, two-phase WRITE,
 * INCR/DECR/RESTORE + TRANSFER through the transfer buffer, HALT clear and
 * encrypted), the nonce scheme (a window of the card's 16-bit LFSR moved
 * on with crypto1_prng_successor) and the Gen2 block-0 write. Dropped: the
 * ST25R/listener compat flags, the command log, Ultralight, Gen1a, the
 * changed-block bitmap (replaced by mf1_emul_take_events).
 *
 * States (mf1_emul_t.state), reset to NONE by on_select / on_deselect:
 *   NONE       selected, not authenticated: clear frames
 *   AUTH_SENT  nt (clear or nested {nt}) sent, {nr}{ar} expected
 *   AUTHED     encrypted command phase
 *   WRITE_DATA / VALUE_DATA  second frame of WRITE / INCR|DECR|RESTORE
 *
 * Behaviour (each decision cites its source):
 *  NONE (clear frames; the PICC already handled REQA/WUPA):
 *   - AUTH 60|61 blk + CRC_A (36 framed bits, clear parity right): block <
 *     nblocks -> nt (36 framed bits, clear parity, no CRC) -> AUTH_SENT,
 *     and the cipher (key, uid ^ nt), ar = suc(nt, 64) and at = suc(nt, 96)
 *     are precomputed before returning, so {nr}{ar} needs only the decrypt.
 *   - AUTH with block >= nblocks -> clear NAK 0x4, next = IDLE (contract
 *     §6; the donor halted silently, but it only knew 1K).
 *   - Key B where key B is readable (mf1_keyb_usable false, e.g. the
 *     transport trailer FF 07 80): the authentication SUCCEEDS and every
 *     later READ/WRITE/value/TRANSFER in that session is refused with NAK
 *     0x4 (MF1S50yyX/V1 Table 8 footnote [1]: "the card will refuse any
 *     subsequent memory access after authentication"; donor block_access).
 *     This deviates from contract §6 ("key B unusable -> NAK"), which also
 *     says "follow donor".
 *   - HLTA 50 00 + CRC (clear) -> silent, next = HALT.
 *   - A 10..17-bit frame "50 (parity) 0..." (truncated HLTA some phones
 *     send; donor 15-bit crutch) -> silent, next = HALT, in every state.
 *   - Anything else (bad parity, bad CRC, READ before auth, RATS, unknown
 *     command, partial bytes) -> silent, stay selected (donor: "anything
 *     else to a selected card: silence, still selected"; contract §6 says
 *     IDLE but defers to the donor).
 *  AUTH_SENT:
 *   - 72 framed bits = {nr}{ar}: decrypted (nr fed, mf1_dec_frame nfed = 4)
 *     and RECORDED in the auth ring before the verdict (ok = ar right and
 *     all 8 encrypted parities right). ok -> {at} (36 bits) -> AUTHED;
 *     else silent, next = IDLE (donor auth_failed: IDLE, MF1S50 Figure 4).
 *     Optional (mf1_emul_t.darkside_nack, off by default = a hardened /
 *     EV1-like card): all 8 parities right but ar wrong -> the encrypted
 *     4-bit NACK 0x5 (MF1_NAK_DARKSIDE, the next 4 keystream bits after
 *     {nr}{ar}), then IDLE, as non-hardened MF1S50/70 cards do (the
 *     darkside leak; lets host tests drive mf1_reader / mf1_dict into it).
 *   - A clear AUTH (as in NONE) -> a fresh first-auth nt (donor: a reader
 *     that gave up on the nonce re-AUTHs; real cards answer). A clear HLTA
 *     -> HALT (donor).
 *   - Anything else -> silent, next = IDLE.
 *  AUTHED / WRITE_DATA / VALUE_DATA:
 *   - A frame that is exactly a clear HLTA (50 00 CRC, clear parity) ->
 *     silent, next = HALT, without clocking the cipher (donor: readers
 *     release with a plain HLTA; an encrypted frame matches all 36 bits with
 *     probability 2^-36).
 *   - A frame that is not a multiple of 9 bits, or longer than 18 bytes, ->
 *     silent, next = IDLE (the keystream cannot be kept in step; a real
 *     card treats it as a transmission error).
 *   - Every other frame is decrypted (nfed = 0, the cipher clocks 8 bits per
 *     byte exactly as the reader's did). A wrong encrypted parity, fewer
 *     than 3 bytes or a wrong CRC_A -> encrypted NAK 0x1, next = IDLE
 *     (contract §6; MF1S50 Table 10 "parity or CRC error").
 *   - READ 30 blk -> 16 bytes + CRC_A (encrypted, 162 bits); a trailer reads
 *     as mf1_trailer_read (key A 00s, access bytes / key B per Table 7).
 *   - WRITE A0 blk -> ACK, then 16 bytes + CRC_A -> stored -> ACK. Data
 *     block: whole block when Table 8 allows write. Trailer: only the
 *     Table 7 fields this key may write (key A, access bytes 6..9 incl. GPB
 *     stored as sent even if malformed, key B); no field -> NAK at the
 *     command (donor write_fields). Block 0: only with MF1_FLAG_GEN2 and
 *     sector 0's data-block rights; card->uid / atqa / sak are NOT changed
 *     (the PICC config is fixed for the session): MF1_EMUL_EV_BLOCK0 tells
 *     the application to re-derive the identity between sessions.
 *   - INCR C1 / DECR C0 / RESTORE C2 blk -> ACK when blk is a data block of
 *     the authenticated sector, a valid value block (mf1_value_valid) and
 *     the op is allowed (INCR: MF1_OP_INCR; DECR, RESTORE: DEC_TR_RST);
 *     then 4-byte operand (little-endian, signed) + CRC -> the result
 *     (value +/- operand, wrapping; RESTORE copies) and the source block's
 *     address byte are staged in the transfer buffer, NO answer.
 *   - TRANSFER B0 blk -> stored as a value block, ACK; no staged value ->
 *     NAK 0x0 (donor MF_NAK_OTHER); not allowed (DEC_TR_RST, trailer,
 *     another sector, block 0 without GEN2) -> NAK 0x4. A successful
 *     TRANSFER empties the buffer (donor), so do every AUTH (first or
 *     nested), a NAK, HALT and on_select / on_deselect.
 *   - HALT 50 00 -> silent, next = HALT.
 *   - AUTH 60|61 blk -> nested auth: {nt} from mf1_enc_nested_nt with the
 *     new sector's key (fresh nonce) -> AUTH_SENT (nested); block >=
 *     nblocks -> encrypted NAK 0x4, next = IDLE.
 *   - Refusals: block >= nblocks, a block outside the authenticated sector
 *     (donor; MF1S50: memory operations act on the authenticated sector),
 *     access bits forbid it, invalid access bytes (sector blocked) or key B
 *     unusable -> encrypted NAK 0x4, next = IDLE.
 *   - Length mismatch with a valid CRC (e.g. READ with 3 data bytes) ->
 *     encrypted NAK 0x1, next = IDLE (donor: "n != 4 || !crc -> NAK CRC").
 *   - Unknown command with a valid CRC (and a HALT whose 2nd byte is not 0)
 *     -> silent, stay AUTHED (donor: a genuine card is believed silent).
 *   - In WRITE_DATA / VALUE_DATA the frame is the data phase: wrong length
 *     / parity / CRC -> encrypted NAK 0x1, next = IDLE.
 *  Every NAK sets next = IDLE (contract §6); the PICC then calls
 *  on_deselect (state NONE, transfer buffer emptied). The keystream stays
 *  in step on every path that keeps the session.
 *
 * Nonces: nonce_state is always a window of the 16-bit card LFSR (any
 * crypto1_prng_successor(x, 32) is one). Each AUTH takes nt = nonce_state
 * and moves nonce_state to suc(nt, 128) (= suc(at, 32), donor
 * precompute); mf1_emul_init seeds nonce_state = suc(seed, 32) (a zero
 * result falls back to the donor's seed 0xA1B2C3D4), so the sequence is
 * deterministic for a given seed.
 *
 * Tag path: mf1_emul_on_raw, mf1_emul_on_select, mf1_emul_on_deselect and
 * everything they call are RF_RAMFUNC (SRAM, no libc, no division, all loops
 * bounded by the 18-byte frame / 16-byte block). Answers are fdt_n 9, not
 * fixed_n. mf1_emul_init, mf1_emul_picc_cfg, mf1_emul_take_auth and
 * mf1_emul_take_events live in flash (between sessions). mf1_emul_ops is
 * const (flash): like the NTAG demo, copy it to SRAM for the tag engine. */
#ifndef MF1_EMUL_H
#define MF1_EMUL_H

#include <stdbool.h>
#include <stdint.h>

#include "crypto1.h"
#include "iso14a_picc.h"
#include "mf1_card.h"

/* One {nr}{ar} as seen on air (mfkey32 input). */
typedef struct {
    uint32_t nt, nr_enc, ar_enc;   /* first-auth tuple as seen on air (mfkey32);
                                      nr_enc/ar_enc big-endian wire order */
    uint8_t  block, keytype;
    bool     nested;               /* tuple from a nested auth (nt is plain here) */
    bool     ok;                   /* ar was right (and the 8 parities): {at} sent */
} mf1_auth_rec_t;
#define MF1_EMUL_AUTH_LOG 8        /* ring; oldest dropped (power of two) */

/* ACK / NAK nibbles (MF1S50 Table 10; donor codes) */
#define MF1_ACK          0x0Au
#define MF1_NAK_OTHER    0x00u     /* TRANSFER with no staged value */
#define MF1_NAK_CRC      0x01u     /* parity / CRC error, malformed frame */
#define MF1_NAK_NOTALLOW 0x04u     /* operation not allowed, block out of range */
#define MF1_NAK_DARKSIDE 0x05u     /* {nr}{ar} refused with right parities (darkside_nack) */

/* States */
enum {
    MF1_EMUL_NONE = 0,
    MF1_EMUL_AUTH_SENT,
    MF1_EMUL_AUTHED,
    MF1_EMUL_WRITE_DATA,
    MF1_EMUL_VALUE_DATA,
};

/* Events (mf1_emul_take_events) */
#define MF1_EMUL_EV_WRITE  0x01u   /* a block was written (WRITE or TRANSFER) */
#define MF1_EMUL_EV_BLOCK0 0x02u   /* block 0 was written (Gen2): identity may differ */

/* Smallest answer buffer on_raw needs: 18 bytes framed (READ). */
#define MF1_EMUL_TX_MIN_BITS 162u

typedef struct {
    mf1_card_t *card;
    crypto1_t   cs;
    uint32_t    uid;          /* cipher UID (mf1_card_cipher_uid), set on select */
    uint8_t     state;        /* MF1_EMUL_* */
    uint8_t     keytype;      /* key of the current / pending authentication */
    uint8_t     block;        /* block named by the AUTH */
    bool        nested;       /* current AUTH_SENT is nested */
    uint32_t    sector;       /* authenticated sector */
    uint32_t    nt, ar, at;   /* current nonce and its precomputed successors */
    uint32_t    nonce_state;  /* next nonce (an LFSR window) */
    /* second-frame operations */
    uint8_t     pend_block;
    uint8_t     pend_fields;  /* WRITE_DATA: 0xFF = whole block, else MF1_TF_*_W */
    uint8_t     pend_cmd;     /* VALUE_DATA: C0 / C1 / C2 */
    bool        xfer_valid;   /* transfer buffer holds a staged value */
    int32_t     xfer_value;
    uint8_t     xfer_addr;
    uint8_t     events;       /* MF1_EMUL_EV_* */
    bool        darkside_nack;/* config, set after mf1_emul_init (init clears it):
                                 NACK a wrong ar whose 8 parities were right */
    /* auth ring: written on the tag path, read by mf1_emul_take_auth */
    mf1_auth_rec_t log[MF1_EMUL_AUTH_LOG];
    uint32_t    log_wr, log_rd;   /* free-running counters */
} mf1_emul_t;

/* card must stay valid while the emulator is in use. Clears all state and
 * the auth ring; seeds the nonce generator (see header comment). Flash. */
void mf1_emul_init(mf1_emul_t *e, mf1_card_t *card, uint32_t nonce_seed);
/* PICC config from the card: uid / uid_len / atqa / sak, ops =
 * &mf1_emul_ops, ctx = e (the caller may point ops at an SRAM copy). */
void mf1_emul_picc_cfg(mf1_emul_t *e, iso14a_picc_cfg_t *cfg);
extern const iso14a_pers_ops_t mf1_emul_ops;   /* on_raw, on_select, on_deselect */
/* Oldest unread auth record (FIFO; at most the last MF1_EMUL_AUTH_LOG are
 * kept). false when empty. Flash, between sessions. */
bool    mf1_emul_take_auth(mf1_emul_t *e, mf1_auth_rec_t *out);
/* MF1_EMUL_EV_* since the last call, then cleared. Flash. */
uint8_t mf1_emul_take_events(mf1_emul_t *e);

/* The hooks (exported for tools/check_ramfunc.py roots; RF_RAMFUNC). */
void mf1_emul_on_raw(void *ctx, const uint8_t *bits, uint32_t nbits,
                     uint8_t *tx_bits, uint32_t tx_max_bits, uint32_t *tx_nbits,
                     uint8_t *next);
void mf1_emul_on_select(void *ctx);
void mf1_emul_on_deselect(void *ctx);

#endif /* MF1_EMUL_H */

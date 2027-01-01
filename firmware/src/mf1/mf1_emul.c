// SPDX-License-Identifier: MIT
/* MIFARE Classic tag personality (docs/m2b-design.md §6); see mf1_emul.h
 * for the behaviour and its sources. Ported from FeLeeCa mifare_emu.c
 * (project owner's code, D11), re-expressed on rf2040 framed bits and the
 * PICC raw hook.
 *
 * Tag path rules (m2a-design §2.3): every function reached from on_raw /
 * on_select / on_deselect is RF_RAMFUNC or an always_inline helper; no
 * libc (no memcpy/memset, no array initialisers, no large struct copies),
 * no division, no switch statements (a Thumb-1 switch may become a call to
 * libgcc's __gnu_thumb1_case_* in flash or a .rodata table), every loop
 * bounded by the frame (<= 18 bytes) or a block (16 bytes). */
#include "mf1_emul.h"

#include "iso14a.h"
#include "mf1_frame.h"
#include "rf_types.h"

#define EM_INLINE static inline __attribute__((always_inline))

#define CMD_AUTH_A   0x60u
#define CMD_AUTH_B   0x61u
#define CMD_READ     0x30u
#define CMD_WRITE    0xA0u
#define CMD_DECR     0xC0u
#define CMD_INCR     0xC1u
#define CMD_RESTORE  0xC2u
#define CMD_TRANSFER 0xB0u
#define CMD_HALT     0x50u

#define FIELDS_ALL   0xFFu            /* pend_fields: a whole data block */
#define MAX_ENC_BYTES 18u             /* longest frame of the MF1 command set */
#define TRAILER_WFIELDS (MF1_TF_KEYA_W | MF1_TF_ACC_W | MF1_TF_KEYB_W)

/* ---------------- framed-bit helpers ---------------- */

/* The 9-bit group (byte | parity << 8) starting at framed bit p; reads
 * bytes p>>3 and p>>3 + 1, both inside any frame that holds the group. */
EM_INLINE uint32_t get9(const uint8_t *bits, uint32_t p)
{
    const uint8_t *b = bits + (p >> 3);
    uint32_t w = (uint32_t)b[0] | ((uint32_t)b[1] << 8);
    return (w >> (p & 7u)) & 0x1FFu;
}

EM_INLINE uint32_t getbit(const uint8_t *bits, uint32_t i)
{
    return ((uint32_t)bits[i >> 3] >> (i & 7u)) & 1u;
}

/* A clear HLTA "50 00 57 CD" (CRC_A of 50 00 = 57 CD) with odd parity
 * 1, 1, 0, 0 is one fixed 36-bit pattern: compare it group by group, no
 * CRC computation on the (hot) encrypted 36-bit READ path. */
EM_INLINE bool is_clear_hlta(const uint8_t *bits, uint32_t nbits)
{
    return nbits == 36u && get9(bits, 0) == 0x150u && get9(bits, 9) == 0x100u &&
           get9(bits, 18) == 0x057u && get9(bits, 27) == 0x0CDu;
}

/* A truncated HLTA (donor's phone crutch, 15 data bits there): 0x50 with
 * its parity, then 1..8 zero bits. */
EM_INLINE bool is_short_hlta(const uint8_t *bits, uint32_t nbits)
{
    if (nbits < 10u || nbits > 17u || get9(bits, 0) != 0x150u)
        return false;
    for (uint32_t i = 9u; i < nbits; i++)
        if (getbit(bits, i))
            return false;
    return true;
}

/* n clear bytes from 9n framed bits; false on any parity error. */
EM_INLINE bool clear_bytes(const uint8_t *bits, uint32_t n, uint8_t *out)
{
    bool ok = true;
    for (uint32_t i = 0, p = 0; i < n; i++, p += 9u) {
        uint32_t g = get9(bits, p);
        out[i] = (uint8_t)g;
        if ((g >> 8) != iso14a_odd_parity((uint8_t)g))
            ok = false;
    }
    return ok;
}

/* CRC_A over data[0..len-2) equals data[len-2], data[len-1] (len >= 3). */
EM_INLINE bool crc_ok(const uint8_t *data, uint32_t len)
{
    uint16_t c = iso14a_crc(data, len - 2u);
    return data[len - 2u] == (uint8_t)(c & 0xFFu) && data[len - 1u] == (uint8_t)(c >> 8);
}

EM_INLINE void put_crc(uint8_t *data, uint32_t len)
{
    uint16_t c = iso14a_crc(data, len);
    data[len] = (uint8_t)(c & 0xFFu);
    data[len + 1u] = (uint8_t)(c >> 8);
}

/* Clear 4-byte nonce, odd parity, no CRC: 36 framed bits in tx[0..4]. */
EM_INLINE uint32_t put_clear_nt(uint8_t *tx, uint32_t nt)
{
    uint32_t acc = 0, nacc = 0, o = 0;
    for (uint32_t sh = 32u; sh != 0u; ) {
        sh -= 8u;
        uint32_t b = (nt >> sh) & 0xFFu;
        acc |= (b | ((uint32_t)iso14a_odd_parity((uint8_t)b) << 8)) << nacc;
        nacc += 9u;
        while (nacc >= 8u) {
            tx[o++] = (uint8_t)acc;
            acc >>= 8;
            nacc -= 8u;
        }
    }
    tx[o] = (uint8_t)acc;   /* 4 bits; high bits 0 */
    return 36u;
}

/* ---------------- state changes ---------------- */

EM_INLINE void to_idle(mf1_emul_t *e, uint8_t *next)
{
    e->state = MF1_EMUL_NONE;
    e->xfer_valid = false;
    *next = ISO14A_PERS_IDLE;
}

EM_INLINE void to_halt(mf1_emul_t *e, uint8_t *next)
{
    e->state = MF1_EMUL_NONE;
    e->xfer_valid = false;
    *next = ISO14A_PERS_HALT;
}

/* Encrypted ACK (session continues) / NAK (-> IDLE). */
EM_INLINE void enc_ack(mf1_emul_t *e, uint8_t *tx, uint32_t *tx_nbits)
{
    tx[0] = mf1_enc_nibble(&e->cs, MF1_ACK);
    *tx_nbits = 4u;
}

EM_INLINE void enc_nak(mf1_emul_t *e, uint8_t code, uint8_t *tx, uint32_t *tx_nbits,
                       uint8_t *next)
{
    tx[0] = mf1_enc_nibble(&e->cs, code);
    *tx_nbits = 4u;
    to_idle(e, next);
}

/* ---------------- authentication ---------------- */

/* AUTH 60|61 blk (clear in NONE / AUTH_SENT, encrypted when nested).
 * Everything that depends only on nt and the key is done here, before the
 * nonce goes out: ar, at, the next nonce, and (first auth) the cipher
 * state after uid ^ nt. */
EM_INLINE void start_auth(mf1_emul_t *e, uint8_t keytype, uint8_t block, bool nested,
                          uint8_t *tx, uint32_t *tx_nbits, uint8_t *next)
{
    mf1_card_t *c = e->card;
    if ((uint32_t)block >= mf1_card_nblocks(c)) {
        tx[0] = nested ? mf1_enc_nibble(&e->cs, MF1_NAK_NOTALLOW) : (uint8_t)MF1_NAK_NOTALLOW;
        *tx_nbits = 4u;
        to_idle(e, next);
        return;
    }
    uint32_t sector = mf1_block_sector(block);
    const uint8_t *key = mf1_card_key(c, sector, keytype);
    uint32_t nt = e->nonce_state;
    uint32_t ar = crypto1_prng_successor(nt, 64u);
    uint32_t at = crypto1_prng_successor(ar, 32u);
    e->nonce_state = crypto1_prng_successor(at, 32u);
    e->nt = nt;
    e->ar = ar;
    e->at = at;
    e->keytype = keytype;
    e->block = block;
    e->sector = sector;
    e->nested = nested;
    e->xfer_valid = false;
    e->state = MF1_EMUL_AUTH_SENT;
    if (nested) {
        mf1_enc_nested_nt(&e->cs, key, e->uid, nt, tx);
        *tx_nbits = MF1_NT_FRAMED_BITS;
    } else {
        *tx_nbits = put_clear_nt(tx, nt);
        crypto1_init_key(&e->cs, key);
        (void)crypto1_word(&e->cs, e->uid ^ nt, false);
    }
}

/* Auth ring: written before the verdict is acted on. */
EM_INLINE void log_auth(mf1_emul_t *e, uint32_t nr_enc, uint32_t ar_enc, bool ok)
{
    mf1_auth_rec_t *r = &e->log[e->log_wr & (MF1_EMUL_AUTH_LOG - 1u)];
    r->nt = e->nt;
    r->nr_enc = nr_enc;
    r->ar_enc = ar_enc;
    r->block = e->block;
    r->keytype = e->keytype;
    r->nested = e->nested;
    r->ok = ok;
    e->log_wr++;
}

/* {nr}{ar}: 72 framed bits. */
EM_INLINE void on_nrar(mf1_emul_t *e, const uint8_t *bits, uint8_t *tx, uint32_t *tx_nbits,
                       uint8_t *next)
{
    uint8_t pt[8];
    bool pok;
    uint32_t nr_enc = 0, ar_enc = 0;
    for (uint32_t i = 0, p = 0; i < 4u; i++, p += 9u) {
        nr_enc = (nr_enc << 8) | (get9(bits, p) & 0xFFu);
        ar_enc = (ar_enc << 8) | (get9(bits, p + 36u) & 0xFFu);
    }
    (void)mf1_dec_frame(&e->cs, bits, 72u, 4u, pt, &pok);
    bool ok = pok && mf1_be32(pt + 4) == e->ar;
    log_auth(e, nr_enc, ar_enc, ok);
    if (!ok) {
        if (pok && e->darkside_nack) {   /* non-hardened card: NACK 0x5 */
            tx[0] = mf1_enc_nibble(&e->cs, MF1_NAK_DARKSIDE);
            *tx_nbits = 4u;
        }
        to_idle(e, next);          /* wrong key / parity: silent (or NACK) */
        return;
    }
    uint8_t atb[4];
    mf1_put_be32(atb, e->at);
    *tx_nbits = mf1_enc_frame(&e->cs, atb, 4u, 0u, tx);
    e->state = MF1_EMUL_AUTHED;
}

/* ---------------- clear phase ---------------- */

/* NONE / AUTH_SENT: a clear AUTH or HLTA? Returns true when handled. */
EM_INLINE bool clear_cmd(mf1_emul_t *e, const uint8_t *bits, uint32_t nbits, uint8_t *tx,
                         uint32_t *tx_nbits, uint8_t *next)
{
    uint8_t c[4];
    if (nbits != 36u || !clear_bytes(bits, 4u, c) || !crc_ok(c, 4u))
        return false;
    if (c[0] == CMD_AUTH_A || c[0] == CMD_AUTH_B) {
        start_auth(e, (uint8_t)(c[0] & 1u), c[1], false, tx, tx_nbits, next);
        return true;
    }
    if (c[0] == CMD_HALT && c[1] == 0x00u) {
        to_halt(e, next);
        return true;
    }
    return false;
}

/* ---------------- encrypted phase ---------------- */

/* May the session touch `block` at all: in range, in the authenticated
 * sector, and not authenticated with an unusable key B (Table 8 [1]). */
EM_INLINE bool mem_ok(const mf1_emul_t *e, uint32_t block)
{
    const mf1_card_t *c = e->card;
    if (block >= mf1_card_nblocks(c) || mf1_block_sector(block) != e->sector)
        return false;
    return e->keytype == MF1_KEY_A || mf1_keyb_usable(c, e->sector);
}

EM_INLINE bool block0_locked(const mf1_emul_t *e, uint32_t block)
{
    return block == 0u && (e->card->flags & MF1_FLAG_GEN2) == 0u;
}

EM_INLINE void cmd_read(mf1_emul_t *e, uint32_t block, uint8_t *tx, uint32_t *tx_nbits,
                        uint8_t *next)
{
    mf1_card_t *c = e->card;
    uint8_t out[MAX_ENC_BYTES];
    if (!mem_ok(e, block)) {
        enc_nak(e, MF1_NAK_NOTALLOW, tx, tx_nbits, next);
        return;
    }
    if (mf1_is_trailer(block)) {
        /* key A always has ACC_R under valid bits; 0 = sector blocked */
        if (mf1_access_trailer(c, e->sector, e->keytype) == 0u) {
            enc_nak(e, MF1_NAK_NOTALLOW, tx, tx_nbits, next);
            return;
        }
        mf1_trailer_read(c, e->sector, e->keytype, out);
    } else {
        if (!mf1_access_data(c, block, e->keytype, MF1_OP_READ)) {
            enc_nak(e, MF1_NAK_NOTALLOW, tx, tx_nbits, next);
            return;
        }
        const uint8_t *src = c->blocks[block];
        for (uint32_t i = 0; i < MF1_BLOCK_SIZE; i++)
            out[i] = src[i];
    }
    put_crc(out, MF1_BLOCK_SIZE);
    *tx_nbits = mf1_enc_frame(&e->cs, out, MF1_BLOCK_SIZE + 2u, 0u, tx);
}

EM_INLINE void cmd_write(mf1_emul_t *e, uint32_t block, uint8_t *tx, uint32_t *tx_nbits,
                         uint8_t *next)
{
    mf1_card_t *c = e->card;
    uint8_t fields = 0;
    if (mem_ok(e, block)) {
        if (mf1_is_trailer(block))
            fields = (uint8_t)(mf1_access_trailer(c, e->sector, e->keytype) & TRAILER_WFIELDS);
        else if (!block0_locked(e, block) &&
                 mf1_access_data(c, block, e->keytype, MF1_OP_WRITE))
            fields = FIELDS_ALL;
    }
    if (fields == 0u) {
        enc_nak(e, MF1_NAK_NOTALLOW, tx, tx_nbits, next);
        return;
    }
    e->pend_block = (uint8_t)block;
    e->pend_fields = fields;
    e->state = MF1_EMUL_WRITE_DATA;
    enc_ack(e, tx, tx_nbits);
}

EM_INLINE void cmd_value(mf1_emul_t *e, uint8_t cmd, uint32_t block, uint8_t *tx,
                         uint32_t *tx_nbits, uint8_t *next)
{
    mf1_card_t *c = e->card;
    mf1_op_t op = cmd == CMD_INCR ? MF1_OP_INCR : MF1_OP_DEC_TR_RST;
    if (!mem_ok(e, block) || mf1_is_trailer(block) ||
        !mf1_access_data(c, block, e->keytype, op) ||
        !mf1_value_valid(c->blocks[block], (int32_t *)0, (uint8_t *)0)) {
        enc_nak(e, MF1_NAK_NOTALLOW, tx, tx_nbits, next);
        return;
    }
    e->pend_block = (uint8_t)block;
    e->pend_cmd = cmd;
    e->state = MF1_EMUL_VALUE_DATA;
    enc_ack(e, tx, tx_nbits);
}

EM_INLINE void cmd_transfer(mf1_emul_t *e, uint32_t block, uint8_t *tx, uint32_t *tx_nbits,
                            uint8_t *next)
{
    mf1_card_t *c = e->card;
    if (!e->xfer_valid) {
        enc_nak(e, MF1_NAK_OTHER, tx, tx_nbits, next);
        return;
    }
    if (!mem_ok(e, block) || mf1_is_trailer(block) || block0_locked(e, block) ||
        !mf1_access_data(c, block, e->keytype, MF1_OP_DEC_TR_RST)) {
        enc_nak(e, MF1_NAK_NOTALLOW, tx, tx_nbits, next);
        return;
    }
    mf1_value_make(c->blocks[block], e->xfer_value, e->xfer_addr);
    e->xfer_valid = false;
    e->events |= (uint8_t)(MF1_EMUL_EV_WRITE | (block == 0u ? MF1_EMUL_EV_BLOCK0 : 0u));
    enc_ack(e, tx, tx_nbits);
}

/* WRITE_DATA: 16 bytes + CRC. */
EM_INLINE void data_write(mf1_emul_t *e, const uint8_t *p, uint32_t n, bool pok, uint8_t *tx,
                          uint32_t *tx_nbits, uint8_t *next)
{
    e->state = MF1_EMUL_AUTHED;
    if (!pok || n != MF1_BLOCK_SIZE + 2u || !crc_ok(p, n)) {
        enc_nak(e, MF1_NAK_CRC, tx, tx_nbits, next);
        return;
    }
    uint8_t *dst = e->card->blocks[e->pend_block];
    uint8_t f = e->pend_fields;
    for (uint32_t i = 0; i < MF1_BLOCK_SIZE; i++) {
        uint8_t need = f == FIELDS_ALL ? 0u
                     : i < 6u  ? (uint8_t)MF1_TF_KEYA_W
                     : i < 10u ? (uint8_t)MF1_TF_ACC_W
                               : (uint8_t)MF1_TF_KEYB_W;
        if (need == 0u || (f & need) != 0u)
            dst[i] = p[i];
    }
    e->events |= (uint8_t)(MF1_EMUL_EV_WRITE | (e->pend_block == 0u ? MF1_EMUL_EV_BLOCK0 : 0u));
    enc_ack(e, tx, tx_nbits);
}

/* VALUE_DATA: 4-byte operand + CRC; staged, no answer. */
EM_INLINE void data_value(mf1_emul_t *e, const uint8_t *p, uint32_t n, bool pok, uint8_t *tx,
                          uint32_t *tx_nbits, uint8_t *next)
{
    e->state = MF1_EMUL_AUTHED;
    int32_t base;
    uint8_t addr;
    if (!pok || n != 6u || !crc_ok(p, n)) {
        enc_nak(e, MF1_NAK_CRC, tx, tx_nbits, next);
        return;
    }
    if (!mf1_value_valid(e->card->blocks[e->pend_block], &base, &addr)) {
        enc_nak(e, MF1_NAK_NOTALLOW, tx, tx_nbits, next);   /* not reachable: checked at the command */
        return;
    }
    uint32_t operand = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
                       ((uint32_t)p[3] << 24);
    uint32_t v = (uint32_t)base;
    if (e->pend_cmd == CMD_INCR)
        v += operand;
    else if (e->pend_cmd == CMD_DECR)
        v -= operand;
    /* RESTORE: v = base */
    e->xfer_value = (int32_t)v;
    e->xfer_addr = addr;          /* "the address remains unchanged" (MF1S50) */
    e->xfer_valid = true;
}

/* AUTHED / WRITE_DATA / VALUE_DATA. */
EM_INLINE void on_encrypted(mf1_emul_t *e, const uint8_t *bits, uint32_t nbits, uint8_t *tx,
                            uint32_t *tx_nbits, uint8_t *next)
{
    if (is_clear_hlta(bits, nbits)) {
        to_halt(e, next);
        return;
    }
    if (nbits > MAX_ENC_BYTES * 9u) {
        to_idle(e, next);
        return;
    }
    uint32_t n = 0, r = nbits;        /* n = nbits / 9, <= 18 iterations */
    while (r >= 9u) {
        r -= 9u;
        n++;
    }
    if (r != 0u || n == 0u) {
        to_idle(e, next);
        return;
    }
    uint8_t p[MAX_ENC_BYTES];
    bool pok;
    (void)mf1_dec_frame(&e->cs, bits, nbits, 0u, p, &pok);

    if (e->state == MF1_EMUL_WRITE_DATA) {
        data_write(e, p, n, pok, tx, tx_nbits, next);
        return;
    }
    if (e->state == MF1_EMUL_VALUE_DATA) {
        data_value(e, p, n, pok, tx, tx_nbits, next);
        return;
    }
    if (!pok || n < 3u || !crc_ok(p, n)) {
        enc_nak(e, MF1_NAK_CRC, tx, tx_nbits, next);
        return;
    }
    uint8_t cmd = p[0];
    uint32_t block = p[1];
    if (cmd == CMD_HALT) {
        if (n == 4u && block == 0u)
            to_halt(e, next);
        return;                           /* malformed HALT: silent, stay */
    }
    bool known = cmd == CMD_READ || cmd == CMD_WRITE || cmd == CMD_INCR || cmd == CMD_DECR ||
                 cmd == CMD_RESTORE || cmd == CMD_TRANSFER || cmd == CMD_AUTH_A ||
                 cmd == CMD_AUTH_B;
    if (!known)
        return;                           /* unknown: silent, stay AUTHED */
    if (n != 4u) {
        enc_nak(e, MF1_NAK_CRC, tx, tx_nbits, next);
        return;
    }
    if (cmd == CMD_READ)
        cmd_read(e, block, tx, tx_nbits, next);
    else if (cmd == CMD_WRITE)
        cmd_write(e, block, tx, tx_nbits, next);
    else if (cmd == CMD_TRANSFER)
        cmd_transfer(e, block, tx, tx_nbits, next);
    else if (cmd == CMD_AUTH_A || cmd == CMD_AUTH_B)
        start_auth(e, (uint8_t)(cmd & 1u), (uint8_t)block, true, tx, tx_nbits, next);
    else
        cmd_value(e, cmd, block, tx, tx_nbits, next);
}

/* ---------------- hooks (tag path) ---------------- */

void RF_RAMFUNC(mf1_emul_on_raw)(void *ctx, const uint8_t *bits, uint32_t nbits,
                                 uint8_t *tx_bits, uint32_t tx_max_bits, uint32_t *tx_nbits,
                                 uint8_t *next)
{
    mf1_emul_t *e = (mf1_emul_t *)ctx;
    if (!e || !e->card || !bits || nbits == 0u || !tx_bits || !tx_nbits || !next ||
        tx_max_bits < MF1_EMUL_TX_MIN_BITS)
        return;
    *tx_nbits = 0;
    *next = ISO14A_PERS_STAY;

    if (is_short_hlta(bits, nbits)) {
        to_halt(e, next);
        return;
    }
    uint8_t st = e->state;
    if (st == MF1_EMUL_NONE) {
        /* clear AUTH / HLTA; anything else: silent, stay selected */
        (void)clear_cmd(e, bits, nbits, tx_bits, tx_nbits, next);
        return;
    }
    if (st == MF1_EMUL_AUTH_SENT) {
        if (nbits == 72u)
            on_nrar(e, bits, tx_bits, tx_nbits, next);
        else if (!clear_cmd(e, bits, nbits, tx_bits, tx_nbits, next))
            to_idle(e, next);
        return;
    }
    on_encrypted(e, bits, nbits, tx_bits, tx_nbits, next);
}

void RF_RAMFUNC(mf1_emul_on_select)(void *ctx)
{
    mf1_emul_t *e = (mf1_emul_t *)ctx;
    if (!e || !e->card)
        return;
    e->state = MF1_EMUL_NONE;
    e->xfer_valid = false;
    e->uid = mf1_card_cipher_uid(e->card);
}

void RF_RAMFUNC(mf1_emul_on_deselect)(void *ctx)
{
    mf1_emul_t *e = (mf1_emul_t *)ctx;
    if (!e)
        return;
    e->state = MF1_EMUL_NONE;
    e->xfer_valid = false;
}

const iso14a_pers_ops_t mf1_emul_ops = {
    .on_frame = 0,
    .on_select = mf1_emul_on_select,
    .on_deselect = mf1_emul_on_deselect,
    .on_raw = mf1_emul_on_raw,
};

/* ---------------- flash: setup and between sessions ---------------- */

void mf1_emul_init(mf1_emul_t *e, mf1_card_t *card, uint32_t nonce_seed)
{
    uint8_t *z = (uint8_t *)e;
    for (uint32_t i = 0; i < sizeof *e; i++)
        z[i] = 0;
    e->card = card;
    e->state = MF1_EMUL_NONE;
    e->uid = mf1_card_cipher_uid(card);
    /* a seed whose PRNG taps are all zero clocks in only zeros (the LFSR's
     * fixed point): fall back to the donor's default seed */
    uint32_t nt = crypto1_prng_successor(nonce_seed, 32u);
    e->nonce_state = nt ? nt : crypto1_prng_successor(0xA1B2C3D4u, 32u);
}

void mf1_emul_picc_cfg(mf1_emul_t *e, iso14a_picc_cfg_t *cfg)
{
    const mf1_card_t *c = e->card;
    for (uint32_t i = 0; i < sizeof cfg->uid; i++)
        cfg->uid[i] = i < c->uid_len ? c->uid[i] : 0u;
    cfg->uid_len = c->uid_len;
    cfg->atqa[0] = c->atqa[0];
    cfg->atqa[1] = c->atqa[1];
    cfg->sak = c->sak;
    cfg->ops = &mf1_emul_ops;
    cfg->ctx = e;
}

bool mf1_emul_take_auth(mf1_emul_t *e, mf1_auth_rec_t *out)
{
    uint32_t wr = e->log_wr;
    if (e->log_rd == wr)
        return false;
    if (wr - e->log_rd > MF1_EMUL_AUTH_LOG)
        e->log_rd = wr - MF1_EMUL_AUTH_LOG;   /* oldest dropped */
    *out = e->log[e->log_rd & (MF1_EMUL_AUTH_LOG - 1u)];
    e->log_rd++;
    return true;
}

uint8_t mf1_emul_take_events(mf1_emul_t *e)
{
    uint8_t ev = e->events;
    e->events = 0;
    return ev;
}

// SPDX-License-Identifier: MIT
/* Host tests for the MF1 reader (docs/m2b-design.md §7, §8) against a
 * scripted fake card, built only from crypto1 + mf1_frame + mf1_card + the
 * iso14a helpers (NOT mf1_emul). The fake is an iso14a_pcd_xfer_fn: it
 * decodes the framed bits the reader sends and answers with framed bits. */
#include <stdio.h>
#include <string.h>

#include "iso14a.h"
#include "iso14a_pcd.h"
#include "mf1_card.h"
#include "mf1_dict.h"
#include "mf1_frame.h"
#include "mf1_reader.h"

static int fails, checks;
#define CHECK(c) do { checks++; if (!(c)) { fails++; \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)
#define CHECK_ST(got, want) do { checks++; rf_status_t g_ = (got); if (g_ != (want)) { fails++; \
    printf("FAIL %s:%d: %s = %s, want %s\n", __FILE__, __LINE__, #got, \
           rf_status_str(g_), rf_status_str(want)); } } while (0)

/* ---------------------------------------------------------------- bits */
static bool bget(const uint8_t *b, uint32_t i) { return (b[i >> 3] >> (i & 7u)) & 1u; }
static void bset(uint8_t *b, uint32_t i, bool v)
{
    if (v) b[i >> 3] |= (uint8_t)(1u << (i & 7u));
    else   b[i >> 3] &= (uint8_t)~(1u << (i & 7u));
}

/* ------------------------------------------------------------ fake card */
typedef enum { S_IDLE, S_READY1, S_READY2, S_ACTIVE, S_AUTH_SENT, S_AUTHED, S_WRITE_DATA,
               S_VAL_OPERAND, S_HALT } fstate_t;

typedef struct {
    mf1_card_t card;
    fstate_t   st;
    crypto1_t  cs;
    uint32_t   nt, nt_nested;  /* nonces to hand out */
    uint32_t   nt_used;        /* the nt of the handshake in progress */
    uint32_t   uid;            /* cipher uid */
    uint8_t    auth_block, auth_kt;
    uint8_t    pend_cmd, pend_block;
    uint8_t    tbuf[16];       /* transfer buffer */
    bool       tbuf_valid;

    /* fault injection */
    uint32_t silent_frame;     /* absolute frame number (nframes) that gets no answer; 0 = none */
    uint32_t err_frame;        /* absolute frame number that returns err_status; 0 = none */
    rf_status_t err_status;
    bool nak_operand;          /* answer a value operand with an encrypted NAK */
    uint32_t seen_nr;          /* plain nr the card decrypted */
    bool bad_at;               /* send a wrong {at} (valid parity for the wrong plaintext) */
    bool flip_par;             /* flip parity bit of byte `flip_par_byte` in the next encrypted answer */
    int  flip_par_byte;
    bool corrupt_crc;          /* corrupt the plaintext CRC of the next READ answer */
    bool force_nak;            /* answer the next encrypted command with NAK 0x4 */
    bool bad_nt_par;           /* clear nt with a wrong parity bit */
    int  short_answer;         /* if > 0: truncate the next answer to that many bits */
    bool value_answers;        /* answer the value operand with an encrypted ACK */
    /* {nr}{ar} failures (real non-hardened MF1S50/70 and clones): */
    bool darkside;             /* all 8 encrypted parities right but ar wrong -> encrypted
                                  4-bit NACK 0x5, then IDLE (the darkside leak) */
    bool nack_all;             /* clone behaviour: every failed {nr}{ar} -> encrypted NACK */
    /* answer timing: an answer that starts more than delay 1/fc after FDT(n = 9)
     * is missed when the reader's rx_wait_nfc is shorter (the card has acted) */
    uint32_t write2_delay;     /* ACK to the WRITE data phase (EEPROM programming) */
    uint32_t xfer_delay;       /* ACK to TRANSFER */
    uint32_t operand_delay;    /* NAK to a value operand */
    uint32_t pend_delay;       /* delay of the answer being built */

    /* observations */
    uint8_t  seen_nrar[9];     /* framed {nr}{ar} as received */
    uint32_t seen_nrar_bits;
    uint8_t  sent_nt[5];       /* framed nt as sent */
    uint8_t  sent_at[5];
    uint32_t nframes;
    uint32_t last_tx_bits;
    uint32_t last_fdt_n, last_wait, last_rxmax;
    uint32_t n_auth_first, n_auth_nested, n_wupa;
    uint32_t n_nack;           /* encrypted NACKs sent to {nr}{ar} */
    uint8_t  sent_nack;        /* the last one, as sent (4 bits) */
    uint32_t n_missed;         /* answers sent too late for the reader's window */
} fake_t;

static fake_t fc;

static void reply_clear(iso14a_pcd_rx_t *rx, const uint8_t *data, uint32_t n)
{
    rx->nbits = (uint32_t)iso14a_frame_bits(data, n * 8u, true, rx->bits, rx->max_bits);
}

static void reply_nibble(iso14a_pcd_rx_t *rx, uint8_t nib)
{
    rx->bits[0] = (uint8_t)(nib & 0x0Fu);
    rx->nbits = 4;
}

static void reply_enc(iso14a_pcd_rx_t *rx, const uint8_t *pt, uint32_t n)
{
    rx->nbits = mf1_enc_frame(&fc.cs, pt, n, 0, rx->bits);
    if (fc.flip_par) {
        uint32_t i = 9u * (uint32_t)fc.flip_par_byte + 8u;
        bset(rx->bits, i, !bget(rx->bits, i));
        fc.flip_par = false;
    }
}

static void card_go_idle(void) { fc.st = S_IDLE; }

static bool find_key(uint8_t block, uint8_t kt, uint8_t key[6])
{
    if (block >= mf1_card_nblocks(&fc.card))
        return false;
    uint32_t sec = mf1_block_sector(block);
    if (kt == MF1_KEY_B && !mf1_keyb_usable(&fc.card, sec))
        return false;
    memcpy(key, mf1_card_key(&fc.card, sec, kt), 6);
    return true;
}

static void uid_cl(uint32_t level, uint8_t out[5])
{
    uint8_t u[7];
    memcpy(u, fc.card.uid, 7);
    if (fc.card.uid_len == 4) {
        memcpy(out, u, 4);
    } else if (level == 1) {
        out[0] = 0x88; out[1] = u[0]; out[2] = u[1]; out[3] = u[2];
    } else {
        memcpy(out, u + 3, 4);
    }
    out[4] = (uint8_t)(out[0] ^ out[1] ^ out[2] ^ out[3]);
}

static void do_auth(iso14a_pcd_rx_t *rx, uint8_t block, uint8_t kt, bool nested)
{
    uint8_t key[6];
    if (!find_key(block, kt, key)) {
        if (nested) reply_nibble(rx, mf1_enc_nibble(&fc.cs, 4));
        else reply_nibble(rx, 4);
        card_go_idle();
        return;
    }
    fc.auth_block = block;
    fc.auth_kt = kt;
    if (nested) {
        fc.n_auth_nested++;
        fc.nt_used = fc.nt_nested;
        mf1_enc_nested_nt(&fc.cs, key, fc.uid, fc.nt_nested, rx->bits);
        rx->nbits = MF1_NT_FRAMED_BITS;
    } else {
        fc.n_auth_first++;
        fc.nt_used = fc.nt;
        uint8_t nb[4];
        mf1_put_be32(nb, fc.nt);
        reply_clear(rx, nb, 4);
        if (fc.bad_nt_par) { bset(rx->bits, 8, !bget(rx->bits, 8)); fc.bad_nt_par = false; }
        crypto1_init_key(&fc.cs, key);
        (void)crypto1_word(&fc.cs, fc.uid ^ fc.nt, false);
    }
    memcpy(fc.sent_nt, rx->bits, 5);
    fc.st = S_AUTH_SENT;
}

/* an encrypted command frame arrived: pt[0..n) */
static void card_cmd(iso14a_pcd_rx_t *rx, const uint8_t *pt, uint32_t n)
{
    mf1_card_t *c = &fc.card;
    if (fc.force_nak) {
        fc.force_nak = false;
        reply_nibble(rx, mf1_enc_nibble(&fc.cs, 4));
        card_go_idle();
        return;
    }
    if (fc.st == S_WRITE_DATA) {
        uint32_t blk = fc.pend_block;
        memcpy(c->blocks[blk], pt, 16);
        fc.st = S_AUTHED;
        reply_nibble(rx, mf1_enc_nibble(&fc.cs, 0xA));
        fc.pend_delay = fc.write2_delay;
        return;
    }
    if (fc.st == S_VAL_OPERAND) {
        int32_t v = (int32_t)((uint32_t)pt[0] | (uint32_t)pt[1] << 8 | (uint32_t)pt[2] << 16 |
                              (uint32_t)pt[3] << 24);
        int32_t cur; uint8_t addr;
        (void)mf1_value_valid(c->blocks[fc.pend_block], &cur, &addr);
        if (fc.pend_cmd == 0xC0) cur -= v;
        else if (fc.pend_cmd == 0xC1) cur += v;
        mf1_value_make(fc.tbuf, cur, addr);
        fc.tbuf_valid = true;
        fc.st = S_AUTHED;
        if (fc.nak_operand) {
            fc.nak_operand = false;
            reply_nibble(rx, mf1_enc_nibble(&fc.cs, 4));
            fc.pend_delay = fc.operand_delay;
            card_go_idle();
        }
        else if (fc.value_answers) reply_nibble(rx, mf1_enc_nibble(&fc.cs, 0xA));
        return;
    }
    uint8_t cmd = pt[0], blk = pt[1];
    uint32_t sec = mf1_block_sector(fc.auth_block);
    if ((cmd == 0x60 || cmd == 0x61)) {
        do_auth(rx, blk, cmd == 0x61, true);
        return;
    }
    if (cmd == 0x50 && blk == 0) {
        fc.st = S_HALT;
        return;
    }
    bool same = blk < mf1_card_nblocks(c) && mf1_block_sector(blk) == sec;
    bool ok = false;
    switch (cmd) {
    case 0x30:
        if (same && mf1_is_trailer(blk)) {
            uint8_t o[18];
            mf1_trailer_read(c, sec, fc.auth_kt, o);
            iso14a_append_crc(o, 16);
            if (fc.corrupt_crc) { o[17] ^= 0x01; fc.corrupt_crc = false; }
            reply_enc(rx, o, 18);
            return;
        }
        if (same && mf1_access_data(c, blk, fc.auth_kt, MF1_OP_READ)) {
            uint8_t o[18];
            memcpy(o, c->blocks[blk], 16);
            iso14a_append_crc(o, 16);
            if (fc.corrupt_crc) { o[17] ^= 0x01; fc.corrupt_crc = false; }
            reply_enc(rx, o, 18);
            return;
        }
        break;
    case 0xA0:
        ok = same && (mf1_is_trailer(blk) ? (mf1_access_trailer(c, sec, fc.auth_kt) & MF1_TF_KEYA_W) != 0
                                          : mf1_access_data(c, blk, fc.auth_kt, MF1_OP_WRITE));
        if (ok) { fc.pend_block = blk; fc.st = S_WRITE_DATA; }
        break;
    case 0xC0: case 0xC1: case 0xC2:
        ok = same && !mf1_is_trailer(blk) && mf1_value_valid(c->blocks[blk], NULL, NULL) &&
             mf1_access_data(c, blk, fc.auth_kt, cmd == 0xC1 ? MF1_OP_INCR : MF1_OP_DEC_TR_RST);
        if (ok) { fc.pend_cmd = cmd; fc.pend_block = blk; fc.st = S_VAL_OPERAND; }
        break;
    case 0xB0:
        ok = same && fc.tbuf_valid && mf1_access_data(c, blk, fc.auth_kt, MF1_OP_DEC_TR_RST);
        if (ok) { memcpy(c->blocks[blk], fc.tbuf, 16); fc.pend_delay = fc.xfer_delay; }
        break;
    default:
        break;
    }
    if (ok) {
        reply_nibble(rx, mf1_enc_nibble(&fc.cs, 0xA));
    } else {
        reply_nibble(rx, mf1_enc_nibble(&fc.cs, 4));
        card_go_idle();
    }
    (void)n;
}

static rf_status_t fake_xfer(void *ctx, const iso14a_pcd_tx_t *tx, iso14a_pcd_rx_t *rx)
{
    (void)ctx;
    fc.nframes++;
    fc.last_tx_bits = tx->nbits;
    fc.last_fdt_n = tx->fdt_n;
    fc.last_wait = tx->rx_wait_nfc;
    fc.last_rxmax = tx->rx_max_bits;
    rx->nbits = 0;
    rx->coll_bit = -1;
    fc.pend_delay = 0;
    if (fc.err_frame == fc.nframes)
        return fc.err_status;
    if (fc.silent_frame == fc.nframes)
        return RF_NORESP;
    rf_status_t rs = RF_OK;
    if (tx->nbits == 7) {            /* REQA / WUPA */
        uint8_t cmd = tx->bits[0] & 0x7Fu;
        if (cmd == 0x52 || (cmd == 0x26 && (fc.st == S_IDLE || fc.st == S_READY1))) {
            if (cmd == 0x52) fc.n_wupa++;
            fc.st = S_READY1;
            reply_clear(rx, fc.card.atqa, 2);
            goto done;
        }
        rs = RF_NORESP;
        goto done;
    }

    uint8_t pt[24], by[24];
    size_t nby = 0;
    switch (fc.st) {
    case S_READY1:
    case S_READY2:
    case S_ACTIVE: {
        if (iso14a_unframe(tx->bits, tx->nbits, by, sizeof by, &nby, NULL) != RF_OK) { rs = RF_NORESP; break; }
        uint8_t sel = fc.st == S_READY2 ? 0x95 : 0x93;
        if ((fc.st == S_READY1 || fc.st == S_READY2) && nby == 2 && by[0] == sel && by[1] == 0x20) {
            uint8_t cl[5];
            uid_cl(fc.st == S_READY2 ? 2 : 1, cl);
            reply_clear(rx, cl, 5);
        } else if ((fc.st == S_READY1 || fc.st == S_READY2) && nby == 9 && by[0] == sel &&
                   by[1] == 0x70 && iso14a_check_crc(by, 9)) {
            uint8_t cl[5], sk[3];
            uid_cl(fc.st == S_READY2 ? 2 : 1, cl);
            if (memcmp(cl, by + 2, 5) != 0) { rs = RF_NORESP; break; }
            bool casc = fc.card.uid_len == 7 && fc.st == S_READY1;
            sk[0] = casc ? 0x04 : fc.card.sak;
            iso14a_append_crc(sk, 1);
            reply_clear(rx, sk, 3);
            if (casc) fc.st = S_READY2; else fc.st = S_ACTIVE;
        } else if (fc.st == S_ACTIVE && nby == 4 && (by[0] == 0x60 || by[0] == 0x61) &&
                   iso14a_check_crc(by, 4)) {
            do_auth(rx, by[1], by[0] == 0x61, false);
        } else {
            rs = RF_NORESP;
        }
        break;
    }
    case S_AUTH_SENT: {
        if (tx->nbits != 72) { card_go_idle(); rs = RF_NORESP; break; }
        memcpy(fc.seen_nrar, tx->bits, 9);
        fc.seen_nrar_bits = tx->nbits;
        bool pok;
        (void)mf1_dec_frame(&fc.cs, tx->bits, 72, 4, pt, &pok);
        if (!pok || mf1_be32(pt + 4) != crypto1_prng_successor(fc.nt_used, 64)) {
            if ((fc.darkside && pok) || fc.nack_all) {
                /* NACK 0x5 encrypted with the 4 keystream bits after {nr}{ar} */
                fc.sent_nack = mf1_enc_nibble(&fc.cs, 0x5);
                reply_nibble(rx, fc.sent_nack);
                fc.n_nack++;
            } else {
                rs = RF_NORESP;
            }
            card_go_idle();
            break;
        }
        fc.seen_nr = mf1_be32(pt);
        uint8_t at[4];
        mf1_put_be32(at, crypto1_prng_successor(fc.nt_used, 96));
        if (fc.bad_at) { at[0] ^= 0x10; fc.bad_at = false; }
        reply_enc(rx, at, 4);
        memcpy(fc.sent_at, rx->bits, 5);
        fc.st = S_AUTHED;
        break;
    }
    case S_AUTHED:
    case S_WRITE_DATA:
    case S_VAL_OPERAND: {
        bool pok;
        if (tx->nbits % 9u != 0 || tx->nbits == 0) {
            reply_nibble(rx, 5);   /* garbage in: clear NAK, session gone */
            card_go_idle();
            break;
        }
        uint32_t n = mf1_dec_frame(&fc.cs, tx->bits, tx->nbits, 0, pt, &pok);
        if (!pok || !iso14a_check_crc(pt, n)) {
            reply_nibble(rx, mf1_enc_nibble(&fc.cs, 5));
            card_go_idle();
            break;
        }
        card_cmd(rx, pt, n - 2);
        break;
    }
    default:
        rs = RF_NORESP;
        break;
    }
done:
    if (rs == RF_OK && rx->nbits && fc.pend_delay > tx->rx_wait_nfc) {
        rx->nbits = 0;   /* the answer came after the reader's window closed */
        fc.n_missed++;
        rs = RF_NORESP;
    }
    if (rs == RF_OK && fc.short_answer && rx->nbits) {
        rx->nbits = (uint32_t)fc.short_answer;
        fc.short_answer = 0;
    }
    if (rs == RF_OK && rx->nbits == 0)
        return RF_OK;
    return rs;
}

/* ------------------------------------------------------------- helpers */
static iso14a_pcd_t pcd = { fake_xfer, NULL };
static iso14a_card_t acard;
static mf1_reader_t rd;

static const uint8_t KEY_F[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static const uint8_t KEY_A1[6] = {0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5};
static const uint8_t KEY_B1[6] = {0xB0, 0xB1, 0xB2, 0xB3, 0xB4, 0xB5};
static const uint8_t KEY_X[6] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06};
static const uint8_t UID4[4] = {0x12, 0x34, 0x56, 0x78};
static const uint8_t UID7[7] = {0x04, 0xA1, 0xB2, 0xC3, 0xD4, 0xE5, 0xF6};

static void inject_silent(uint32_t k) { fc.silent_frame = fc.nframes + k; }
static void inject_err(uint32_t k, rf_status_t st) { fc.err_frame = fc.nframes + k; fc.err_status = st; }

/* Access bytes for groups c[0..3] (C1C2C3 each), valid complements. */
static void set_acc(uint8_t *tr, const uint8_t c[4])
{
    uint8_t b6 = 0, b7 = 0, b8 = 0;
    for (int g = 0; g < 4; g++) {
        uint8_t c1 = (c[g] >> 2) & 1, c2 = (c[g] >> 1) & 1, c3 = c[g] & 1;
        b6 |= (uint8_t)((!c1) << g) | (uint8_t)((!c2) << (4 + g));
        b7 |= (uint8_t)(c1 << (4 + g)) | (uint8_t)((!c3) << g);
        b8 |= (uint8_t)(c2 << g) | (uint8_t)(c3 << (4 + g));
    }
    tr[6] = b6; tr[7] = b7; tr[8] = b8; tr[9] = 0x69;
}

/* Sector `sec`: key A / key B, data blocks 000 (free), trailer 011 (key B usable). */
static void set_sector(uint32_t sec, const uint8_t *ka, const uint8_t *kb)
{
    uint8_t *tr = fc.card.blocks[mf1_sector_trailer(sec)];
    const uint8_t c[4] = {0, 0, 0, 3};
    memcpy(tr, ka, 6);
    set_acc(tr, c);
    memcpy(tr + 10, kb, 6);
}

/* New fake card + activation; reader initialised. */
static void setup(mf1_type_t t, const uint8_t *uid, uint8_t ulen)
{
    memset(&fc, 0, sizeof fc);
    CHECK(mf1_card_default(&fc.card, t, uid, ulen));
    fc.uid = mf1_card_cipher_uid(&fc.card);
    fc.nt = 0x50829cd6u;
    fc.nt_nested = 0x01020304u;
    fc.st = S_IDLE;
    memset(&acard, 0, sizeof acard);
    CHECK_ST(iso14a_pcd_activate(&pcd, false, &acard), RF_OK);
    CHECK(acard.uid_len == ulen);
    CHECK(fc.st == S_ACTIVE);
    mf1_reader_init(&rd, &pcd, &acard);
    CHECK(rd.uid == fc.uid);
}

static void reactivate(void)
{
    uint32_t nr = rd.nr;
    CHECK_ST(iso14a_pcd_activate(&pcd, true, &acard), RF_OK);
    mf1_reader_init(&rd, &pcd, &acard);
    rd.nr = nr;
}

static void raw_split(const uint8_t *fr, uint32_t n, uint8_t *by, uint8_t *par)
{
    *par = 0;
    for (uint32_t i = 0; i < n; i++) {
        by[i] = 0;
        for (uint32_t k = 0; k < 8; k++) by[i] |= (uint8_t)(bget(fr, 9 * i + k) << k);
        if (bget(fr, 9 * i + 8)) *par |= (uint8_t)(1u << i);
    }
}

static void check_trace(bool nested)
{
    const mf1_auth_trace_t *t = &rd.last;
    uint8_t by[8], par;
    CHECK(t->nested == nested);
    CHECK(memcmp(t->nt_framed, fc.sent_nt, 4) == 0 && (t->nt_framed[4] & 0x0F) == (fc.sent_nt[4] & 0x0F));
    CHECK((t->nt_framed[4] & 0xF0) == 0);
    CHECK(t->nt == fc.nt_used);
    CHECK(fc.seen_nrar_bits == 72);
    raw_split(fc.seen_nrar, 8, by, &par);
    CHECK(t->nr_enc == mf1_be32(by));
    CHECK(t->ar_enc == mf1_be32(by + 4));
    CHECK(t->nrar_par == par);
    raw_split(fc.sent_at, 4, by, &par);
    CHECK(t->at_enc == mf1_be32(by));
    CHECK(t->at_par == par);
    CHECK((t->at_par & 0xF0) == 0);
}

/* ---------------------------------------------------------------- tests */
static void test_first_auth(const uint8_t *uid, uint8_t ulen, mf1_type_t t)
{
    setup(t, uid, ulen);
    uint32_t nr0 = rd.nr;
    CHECK_ST(mf1_reader_auth(&rd, 3, MF1_KEY_A, KEY_F), RF_OK);
    CHECK(rd.authed);
    CHECK(fc.st == S_AUTHED);
    CHECK(fc.seen_nr == nr0);
    CHECK(rd.nr != nr0 && rd.nr != 0);
    check_trace(false);
    CHECK(fc.last_fdt_n == 9 && fc.last_wait == MF1_RX_WAIT_NFC);
    CHECK(fc.n_auth_first == 1);
    /* the reader's cipher equals the card's */
    CHECK(crypto1_get_lfsr(&rd.cs) == crypto1_get_lfsr(&fc.cs));
    uint32_t enc1 = rd.last.nr_enc;

    /* second first-auth (after re-activation) uses a fresh nr: ciphertext differs */
    reactivate();
    CHECK_ST(mf1_reader_auth(&rd, 3, MF1_KEY_A, KEY_F), RF_OK);
    CHECK(rd.last.nr_enc != enc1);
}

static void test_auth_failures(void)
{
    setup(MF1_TYPE_1K, UID4, 4);
    /* wrong key: the card stays silent */
    CHECK_ST(mf1_reader_auth(&rd, 3, MF1_KEY_A, KEY_X), RF_AUTHERR);
    CHECK(!rd.authed);
    CHECK(fc.st == S_IDLE);
    CHECK(rd.last.nr_enc != 0 || rd.last.ar_enc != 0);

    /* wrong {at} */
    reactivate();
    fc.bad_at = true;
    CHECK_ST(mf1_reader_auth(&rd, 3, MF1_KEY_A, KEY_F), RF_AUTHERR);
    CHECK(!rd.authed);

    /* {at} right, parity wrong */
    reactivate();
    fc.flip_par = true; fc.flip_par_byte = 2;
    CHECK_ST(mf1_reader_auth(&rd, 3, MF1_KEY_A, KEY_F), RF_PARITYERR);
    CHECK(!rd.authed);

    /* clear nt with a bad parity bit */
    reactivate();
    fc.bad_nt_par = true;
    CHECK_ST(mf1_reader_auth(&rd, 3, MF1_KEY_A, KEY_F), RF_PARITYERR);
    CHECK(!rd.authed);

    /* no nt */
    reactivate();
    inject_silent(1);
    CHECK_ST(mf1_reader_auth(&rd, 3, MF1_KEY_A, KEY_F), RF_NORESP);
    CHECK(!rd.authed);

    /* transport error on AUTH, and on {nr}{ar} */
    reactivate();
    inject_err(1, RF_TIMEOUT);
    CHECK_ST(mf1_reader_auth(&rd, 3, MF1_KEY_A, KEY_F), RF_TIMEOUT);
    reactivate();
    inject_err(2, RF_FRAMEERR);
    CHECK_ST(mf1_reader_auth(&rd, 3, MF1_KEY_A, KEY_F), RF_FRAMEERR);
    CHECK(!rd.authed);
    reactivate();
    inject_err(2, RF_FIELD_OFF);
    CHECK_ST(mf1_reader_auth(&rd, 3, MF1_KEY_A, KEY_F), RF_FIELD_OFF);

    /* {at} cut short */
    reactivate();
    fc.short_answer = 20;   /* applies to the nt answer (first answer) */
    CHECK_ST(mf1_reader_auth(&rd, 3, MF1_KEY_A, KEY_F), RF_FRAMEERR);

    /* silence to {nr}{ar} is AUTHERR (the wrong-key case), also when injected */
    reactivate();
    inject_silent(2);
    CHECK_ST(mf1_reader_auth(&rd, 3, MF1_KEY_A, KEY_F), RF_AUTHERR);

    /* block outside the card: plain NAK */
    reactivate();
    CHECK_ST(mf1_reader_auth(&rd, 200, MF1_KEY_A, KEY_F), RF_NAK);
    CHECK(!rd.authed);

    /* key B of a sector whose key B is readable (default 001): the card refuses */
    reactivate();
    CHECK_ST(mf1_reader_auth(&rd, 3, MF1_KEY_B, KEY_F), RF_NAK);

    /* argument errors */
    CHECK_ST(mf1_reader_auth(&rd, 3, 2, KEY_F), RF_PARAM);
    CHECK_ST(mf1_reader_auth(&rd, 3, 0, NULL), RF_PARAM);
    CHECK_ST(mf1_reader_auth(NULL, 3, 0, KEY_F), RF_PARAM);
    iso14a_pcd_t nop = { NULL, NULL };
    mf1_reader_t bad;
    mf1_reader_init(&bad, &nop, &acard);
    CHECK_ST(mf1_reader_auth(&bad, 3, 0, KEY_F), RF_PARAM);
}

static void test_nested(void)
{
    setup(MF1_TYPE_1K, UID4, 4);
    set_sector(1, KEY_A1, KEY_B1);
    memcpy(fc.card.blocks[4], "0123456789abcdef", 16);
    CHECK_ST(mf1_reader_auth(&rd, 3, MF1_KEY_A, KEY_F), RF_OK);
    uint32_t nr1 = rd.nr;
    /* nested to sector 1 with key B */
    CHECK_ST(mf1_reader_auth(&rd, 4, MF1_KEY_B, KEY_B1), RF_OK);
    CHECK(rd.authed);
    CHECK(fc.n_auth_nested == 1);
    check_trace(true);
    CHECK(rd.last.nt == fc.nt_nested);
    {   /* the received nt was encrypted: it is not the plain nt */
        uint8_t pl[4]; mf1_put_be32(pl, fc.nt_nested);
        CHECK(memcmp(rd.last.nt_framed, pl, 4) != 0 || fc.nt_nested == 0);
    }
    CHECK(fc.seen_nr == nr1);
    CHECK(crypto1_get_lfsr(&rd.cs) == crypto1_get_lfsr(&fc.cs));
    uint8_t b[16];
    CHECK_ST(mf1_reader_read(&rd, 4, b), RF_OK);
    CHECK(memcmp(b, "0123456789abcdef", 16) == 0);

    /* nested again, key A, different sector, third nonce */
    fc.nt_nested = 0xdeadbeefu;
    CHECK_ST(mf1_reader_auth(&rd, 7, MF1_KEY_A, KEY_A1), RF_OK);
    check_trace(true);
    CHECK(rd.last.nt == 0xdeadbeefu);

    /* nested with a wrong key: the nt decrypts to garbage; its parity (deterministic here) is wrong */
    CHECK_ST(mf1_reader_auth(&rd, 4, MF1_KEY_A, KEY_X), RF_PARITYERR);
    CHECK(!rd.authed);

    /* nested: card NAKs (block out of range), encrypted nibble */
    reactivate();
    CHECK_ST(mf1_reader_auth(&rd, 3, MF1_KEY_A, KEY_F), RF_OK);
    CHECK_ST(mf1_reader_auth(&rd, 99, MF1_KEY_A, KEY_F), RF_NAK);
    CHECK(!rd.authed);

    /* nested: silence */
    reactivate();
    CHECK_ST(mf1_reader_auth(&rd, 3, MF1_KEY_A, KEY_F), RF_OK);
    inject_silent(1);
    CHECK_ST(mf1_reader_auth(&rd, 4, MF1_KEY_A, KEY_A1), RF_NORESP);
    CHECK(!rd.authed);

    /* nested again after a nested NAK/silence: fresh handshake works */
    reactivate();
    CHECK_ST(mf1_reader_auth(&rd, 3, MF1_KEY_A, KEY_F), RF_OK);
    CHECK_ST(mf1_reader_auth(&rd, 4, MF1_KEY_A, KEY_A1), RF_OK);
}

static void test_read_write(void)
{
    setup(MF1_TYPE_1K, UID4, 4);
    set_sector(1, KEY_A1, KEY_B1);
    uint8_t b[16], w[16];
    for (int i = 0; i < 16; i++) w[i] = (uint8_t)(0x40 + i * 7);
    memcpy(fc.card.blocks[4], w, 16);

    /* not authenticated: nothing is sent */
    uint32_t n0 = fc.nframes;
    CHECK_ST(mf1_reader_read(&rd, 4, b), RF_AUTHERR);
    CHECK_ST(mf1_reader_write(&rd, 4, w), RF_AUTHERR);
    CHECK_ST(mf1_reader_value(&rd, MF1_CMD_INCREMENT, 4, 1), RF_AUTHERR);
    CHECK_ST(mf1_reader_transfer(&rd, 4), RF_AUTHERR);
    CHECK_ST(mf1_reader_halt(&rd), RF_AUTHERR);
    CHECK(fc.nframes == n0);

    CHECK_ST(mf1_reader_auth(&rd, 4, MF1_KEY_A, KEY_F), RF_AUTHERR); /* sector 1 key is A1 now */
    reactivate();
    CHECK_ST(mf1_reader_auth(&rd, 4, MF1_KEY_A, KEY_A1), RF_OK);
    CHECK_ST(mf1_reader_read(&rd, 4, b), RF_OK);
    CHECK(memcmp(b, w, 16) == 0);
    CHECK(fc.last_rxmax == 18 * 9);
    CHECK(fc.last_fdt_n == 9 && fc.last_wait == MF1_RX_WAIT_NFC);

    /* repeated reads keep the keystream in step */
    for (int i = 0; i < 5; i++) {
        CHECK_ST(mf1_reader_read(&rd, (uint8_t)(4 + (i & 1)), b), RF_OK);
    }
    /* write then read back */
    uint8_t w2[16];
    for (int i = 0; i < 16; i++) w2[i] = (uint8_t)(i * 17);
    CHECK_ST(mf1_reader_write(&rd, 5, w2), RF_OK);
    CHECK(memcmp(fc.card.blocks[5], w2, 16) == 0);
    CHECK(fc.last_rxmax == 4);
    CHECK_ST(mf1_reader_read(&rd, 5, b), RF_OK);
    CHECK(memcmp(b, w2, 16) == 0);

    /* trailer read: key A zeroed, per access bits */
    uint8_t exp[16];
    mf1_trailer_read(&fc.card, 1, MF1_KEY_A, exp);
    CHECK_ST(mf1_reader_read(&rd, 7, b), RF_OK);
    CHECK(memcmp(b, exp, 16) == 0);
    CHECK(memcmp(b, "\0\0\0\0\0\0", 6) == 0);

    /* NAK: read of a block of another sector, then authed = false */
    CHECK_ST(mf1_reader_read(&rd, 1, b), RF_NAK);
    CHECK(!rd.authed);
    n0 = fc.nframes;
    CHECK_ST(mf1_reader_read(&rd, 4, b), RF_AUTHERR);
    CHECK(fc.nframes == n0);

    /* NAK to the write command, and to the write data */
    reactivate();
    CHECK_ST(mf1_reader_auth(&rd, 4, MF1_KEY_A, KEY_A1), RF_OK);
    CHECK_ST(mf1_reader_write(&rd, 1, w), RF_NAK);
    CHECK(!rd.authed);
    reactivate();
    CHECK_ST(mf1_reader_auth(&rd, 4, MF1_KEY_A, KEY_A1), RF_OK);
    fc.force_nak = false;
    CHECK_ST(mf1_reader_write(&rd, 6, w), RF_OK);
    /* a forced NAK to an ordinary read */
    fc.force_nak = true;
    CHECK_ST(mf1_reader_read(&rd, 4, b), RF_NAK);
    CHECK(!rd.authed);

    /* CRC error after decrypt */
    reactivate();
    CHECK_ST(mf1_reader_auth(&rd, 4, MF1_KEY_A, KEY_A1), RF_OK);
    fc.corrupt_crc = true;
    CHECK_ST(mf1_reader_read(&rd, 4, b), RF_CRCERR);
    CHECK(!rd.authed);

    /* parity errors, in the first and the last byte */
    for (int k = 0; k < 2; k++) {
        reactivate();
        CHECK_ST(mf1_reader_auth(&rd, 4, MF1_KEY_A, KEY_A1), RF_OK);
        fc.flip_par = true; fc.flip_par_byte = k ? 17 : 0;
        CHECK_ST(mf1_reader_read(&rd, 4, b), RF_PARITYERR);
        CHECK(!rd.authed);
    }

    /* no answer / transport errors / truncated answer */
    reactivate();
    CHECK_ST(mf1_reader_auth(&rd, 4, MF1_KEY_A, KEY_A1), RF_OK);
    inject_silent(1);
    CHECK_ST(mf1_reader_read(&rd, 4, b), RF_NORESP);
    CHECK(!rd.authed);
    reactivate();
    CHECK_ST(mf1_reader_auth(&rd, 4, MF1_KEY_A, KEY_A1), RF_OK);
    inject_err(1, RF_OVERFLOW);
    CHECK_ST(mf1_reader_read(&rd, 4, b), RF_OVERFLOW);
    reactivate();
    CHECK_ST(mf1_reader_auth(&rd, 4, MF1_KEY_A, KEY_A1), RF_OK);
    fc.short_answer = 100;
    CHECK_ST(mf1_reader_read(&rd, 4, b), RF_FRAMEERR);
    reactivate();
    CHECK_ST(mf1_reader_auth(&rd, 4, MF1_KEY_A, KEY_A1), RF_OK);
    fc.short_answer = 153;  /* 17 bytes: not a full READ answer */
    CHECK_ST(mf1_reader_read(&rd, 4, b), RF_FRAMEERR);
    /* silence on the write data */
    reactivate();
    CHECK_ST(mf1_reader_auth(&rd, 4, MF1_KEY_A, KEY_A1), RF_OK);
    inject_silent(2);
    CHECK_ST(mf1_reader_write(&rd, 5, w), RF_NORESP);
    CHECK(!rd.authed);

    /* argument errors */
    CHECK_ST(mf1_reader_read(&rd, 4, NULL), RF_PARAM);
    CHECK_ST(mf1_reader_write(&rd, 4, NULL), RF_PARAM);
    CHECK_ST(mf1_reader_value(&rd, 0x30, 4, 1), RF_PARAM);
}

static void put_value(uint32_t blk, int32_t v)
{
    mf1_value_make(fc.card.blocks[blk], v, (uint8_t)blk);
}

static void test_value(void)
{
    setup(MF1_TYPE_1K, UID4, 4);
    set_sector(1, KEY_A1, KEY_B1);
    put_value(5, 100);
    put_value(6, 7);
    CHECK_ST(mf1_reader_auth(&rd, 5, MF1_KEY_B, KEY_B1), RF_OK);
    int32_t v;
    CHECK_ST(mf1_reader_value(&rd, MF1_CMD_DECREMENT, 5, 7), RF_OK);
    CHECK_ST(mf1_reader_transfer(&rd, 5), RF_OK);
    CHECK(mf1_value_valid(fc.card.blocks[5], &v, NULL) && v == 93);
    CHECK_ST(mf1_reader_value(&rd, MF1_CMD_INCREMENT, 5, 1000), RF_OK);
    CHECK(fc.last_rxmax == 4);
    CHECK_ST(mf1_reader_transfer(&rd, 5), RF_OK);
    CHECK(mf1_value_valid(fc.card.blocks[5], &v, NULL) && v == 1093);
    /* negative operand, restore into another block */
    CHECK_ST(mf1_reader_value(&rd, MF1_CMD_INCREMENT, 5, -93), RF_OK);
    CHECK_ST(mf1_reader_transfer(&rd, 5), RF_OK);
    CHECK(mf1_value_valid(fc.card.blocks[5], &v, NULL) && v == 1000);
    CHECK_ST(mf1_reader_value(&rd, MF1_CMD_RESTORE, 6, 0), RF_OK);
    CHECK_ST(mf1_reader_transfer(&rd, 6), RF_OK);
    CHECK(mf1_value_valid(fc.card.blocks[6], &v, NULL) && v == 7);
    uint8_t b[16];
    CHECK_ST(mf1_reader_read(&rd, 5, b), RF_OK);   /* session still in step */
    CHECK(memcmp(b, fc.card.blocks[5], 16) == 0);

    /* card answers the operand with an ACK: still success */
    fc.value_answers = true;
    CHECK_ST(mf1_reader_value(&rd, MF1_CMD_INCREMENT, 5, 1), RF_OK);
    CHECK_ST(mf1_reader_read(&rd, 5, b), RF_OK);
    fc.value_answers = false;

    /* NAK to the operand */
    fc.nak_operand = true;
    CHECK_ST(mf1_reader_value(&rd, MF1_CMD_INCREMENT, 5, 1), RF_NAK);
    CHECK(!rd.authed);

    /* NAK to the command: block is not a value block */
    reactivate();
    CHECK_ST(mf1_reader_auth(&rd, 5, MF1_KEY_B, KEY_B1), RF_OK);
    memset(fc.card.blocks[4], 0x11, 16);
    CHECK_ST(mf1_reader_value(&rd, MF1_CMD_INCREMENT, 4, 1), RF_NAK);
    CHECK(!rd.authed);

    /* NAK to TRANSFER (nothing to transfer: fresh session on the fake) */
    reactivate();
    fc.tbuf_valid = false;
    CHECK_ST(mf1_reader_auth(&rd, 5, MF1_KEY_B, KEY_B1), RF_OK);
    CHECK_ST(mf1_reader_transfer(&rd, 5), RF_NAK);
    CHECK(!rd.authed);

    /* transport error on the operand */
    reactivate();
    CHECK_ST(mf1_reader_auth(&rd, 5, MF1_KEY_B, KEY_B1), RF_OK);
    inject_err(2, RF_TIMEOUT);
    CHECK_ST(mf1_reader_value(&rd, MF1_CMD_INCREMENT, 5, 1), RF_TIMEOUT);
    CHECK(!rd.authed);
}

static void test_halt(void)
{
    setup(MF1_TYPE_1K, UID4, 4);
    CHECK_ST(mf1_reader_auth(&rd, 3, MF1_KEY_A, KEY_F), RF_OK);
    CHECK_ST(mf1_reader_halt(&rd), RF_OK);
    CHECK(!rd.authed);
    CHECK(fc.st == S_HALT);
    /* a HALTed card ignores REQA but answers WUPA */
    uint8_t aq[2];
    CHECK_ST(iso14a_pcd_request(&pcd, false, aq), RF_NORESP);
    CHECK_ST(iso14a_pcd_request(&pcd, true, aq), RF_OK);

    /* a card that answers the HALT with a NAK */
    reactivate();
    CHECK_ST(mf1_reader_auth(&rd, 3, MF1_KEY_A, KEY_F), RF_OK);
    CHECK_ST(mf1_reader_halt(&rd), RF_OK);
    reactivate();
    CHECK_ST(mf1_reader_auth(&rd, 3, MF1_KEY_A, KEY_F), RF_OK);
    fc.force_nak = true;
    CHECK_ST(mf1_reader_halt(&rd), RF_NAK);
    CHECK(!rd.authed);
    reactivate();
    CHECK_ST(mf1_reader_auth(&rd, 3, MF1_KEY_A, KEY_F), RF_OK);
    inject_err(1, RF_FIELD_OFF);
    CHECK_ST(mf1_reader_halt(&rd), RF_FIELD_OFF);
    CHECK(!rd.authed);
}

static void test_get_nt(void)
{
    setup(MF1_TYPE_1K, UID7, 7);
    uint32_t nt = 0;
    fc.nt = 0xCAFEBABEu;
    CHECK_ST(mf1_reader_get_nt(&rd, 3, MF1_KEY_A, &nt), RF_OK);
    CHECK(nt == 0xCAFEBABEu);
    CHECK(rd.last.nt == nt);
    CHECK(!rd.authed);
    CHECK(fc.st == S_AUTH_SENT);
    CHECK(memcmp(rd.last.nt_framed, fc.sent_nt, 4) == 0);
    uint32_t n0 = fc.nframes;
    CHECK(n0 > 0);
    /* no {nr}{ar} was sent: the card still waits */
    CHECK(fc.seen_nrar_bits == 0);
    reactivate();
    CHECK_ST(mf1_reader_get_nt(&rd, 3, MF1_KEY_B, &nt), RF_NAK); /* key B readable in default */
    reactivate();
    fc.bad_nt_par = true;
    CHECK_ST(mf1_reader_get_nt(&rd, 3, MF1_KEY_A, &nt), RF_PARITYERR);
    reactivate();
    inject_silent(1);
    CHECK_ST(mf1_reader_get_nt(&rd, 3, MF1_KEY_A, &nt), RF_NORESP);
    CHECK_ST(mf1_reader_get_nt(&rd, 3, MF1_KEY_A, NULL), RF_PARAM);
    CHECK_ST(mf1_reader_get_nt(&rd, 3, 3, &nt), RF_PARAM);
    /* even from an authenticated session it sends a clear AUTH and drops the session */
    reactivate();
    CHECK_ST(mf1_reader_auth(&rd, 3, MF1_KEY_A, KEY_F), RF_OK);
    CHECK_ST(mf1_reader_get_nt(&rd, 3, MF1_KEY_A, &nt), RF_NAK); /* the card reads garbage: NAK */
    CHECK(!rd.authed);
}

static void test_cards(void)
{
    /* 4K, sector 34 (16-block sector), both UID lengths */
    for (int u = 0; u < 2; u++) {
        setup(MF1_TYPE_4K, u ? UID7 : UID4, u ? 7 : 4);
        set_sector(34, KEY_A1, KEY_B1);
        uint32_t blk = mf1_sector_first_block(34) + 7;
        memcpy(fc.card.blocks[blk], "sector34-block7!", 16);
        uint8_t b[16];
        CHECK_ST(mf1_reader_auth(&rd, (uint8_t)blk, MF1_KEY_A, KEY_A1), RF_OK);
        CHECK_ST(mf1_reader_read(&rd, (uint8_t)blk, b), RF_OK);
        CHECK(memcmp(b, "sector34-block7!", 16) == 0);
        CHECK(rd.uid == (u ? mf1_be32(UID7 + 3) : mf1_be32(UID4)));
        CHECK_ST(mf1_reader_auth(&rd, 3, MF1_KEY_A, KEY_F), RF_OK);   /* nested to sector 0 */
        check_trace(true);
        CHECK_ST(mf1_reader_read(&rd, 0, b), RF_OK);
        CHECK(memcmp(b, fc.card.blocks[0], 16) == 0);
    }
    test_first_auth(UID4, 4, MF1_TYPE_1K);
    test_first_auth(UID7, 7, MF1_TYPE_1K);
    test_first_auth(UID4, 4, MF1_TYPE_4K);
    test_first_auth(UID7, 7, MF1_TYPE_4K);
}

static void test_nr(void)
{
    setup(MF1_TYPE_1K, UID4, 4);
    uint32_t seen[4], prev = 0;
    rd.nr = 0x01020304u;
    for (int i = 0; i < 4; i++) {
        CHECK_ST(mf1_reader_auth(&rd, 3, MF1_KEY_A, KEY_F), RF_OK);
        seen[i] = fc.seen_nr;
        CHECK(i == 0 || rd.nr != prev);  /* advances after each use */
        prev = rd.nr;
        reactivate();                    /* keeps the advanced nr */
    }
    CHECK(seen[0] == 0x01020304u);
    for (int i = 1; i < 4; i++)
        CHECK(seen[i] != seen[i - 1] && seen[i] != 0);
    /* determinism: same nr and nt give the same ciphertext */
    setup(MF1_TYPE_1K, UID4, 4);
    rd.nr = 0x77665544u;
    CHECK_ST(mf1_reader_auth(&rd, 3, MF1_KEY_A, KEY_F), RF_OK);
    uint32_t e1 = rd.last.nr_enc, a1 = rd.last.ar_enc;
    reactivate();
    rd.nr = 0x77665544u;
    CHECK_ST(mf1_reader_auth(&rd, 3, MF1_KEY_A, KEY_F), RF_OK);
    CHECK(rd.last.nr_enc == e1 && rd.last.ar_enc == a1);
    /* a failed attempt before {nr} was sent does not consume the nonce */
    reactivate();
    rd.nr = 0x1111u;
    inject_silent(1);
    CHECK_ST(mf1_reader_auth(&rd, 3, MF1_KEY_A, KEY_F), RF_NORESP);
    CHECK(rd.nr == 0x1111u);
    /* nr = 0 would be a fixed point of xorshift: the reader must not get stuck at 0 once set to 0 */
    reactivate();
    rd.nr = 0;
    CHECK_ST(mf1_reader_auth(&rd, 3, MF1_KEY_A, KEY_F), RF_OK);
    CHECK(rd.nr != 0);
}

static void test_dict(void)
{
    uint32_t found = 0xFFFFu;
    const uint8_t keys[5][6] = {
        {1, 1, 1, 1, 1, 1}, {2, 2, 2, 2, 2, 2}, {0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5},
        {3, 3, 3, 3, 3, 3}, {4, 4, 4, 4, 4, 4},
    };
    for (int u = 0; u < 2; u++) {
        setup(MF1_TYPE_1K, u ? UID7 : UID4, u ? 7 : 4);
        set_sector(1, KEY_A1, KEY_B1);
        uint32_t w0 = fc.n_wupa;
        CHECK_ST(mf1_dict_check(&pcd, &acard, 7, MF1_KEY_A, keys, 5, &found), RF_OK);
        CHECK(found == 2);
        CHECK(fc.n_wupa - w0 == 2);       /* one re-activation before each of attempts 1 and 2 */
        CHECK(fc.st == S_AUTHED);

        /* key at index 0: no re-activation */
        found = 0xFFFF;
        w0 = fc.n_wupa;
        reactivate();
        w0 = fc.n_wupa;
        const uint8_t k0[1][6] = {{0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5}};
        CHECK_ST(mf1_dict_check(&pcd, &acard, 7, MF1_KEY_A, k0, 1, &found), RF_OK);
        CHECK(found == 0 && fc.n_wupa == w0);

        /* key B */
        reactivate();
        const uint8_t kb[2][6] = {{9, 9, 9, 9, 9, 9}, {0xB0, 0xB1, 0xB2, 0xB3, 0xB4, 0xB5}};
        CHECK_ST(mf1_dict_check(&pcd, &acard, 7, MF1_KEY_B, kb, 2, &found), RF_OK);
        CHECK(found == 1);

        /* not found: found untouched */
        reactivate();
        found = 0x1234;
        CHECK_ST(mf1_dict_check(&pcd, &acard, 7, MF1_KEY_A, keys, 2, &found), RF_AUTHERR);
        CHECK(found == 0x1234);
    }

    /* built-in list: transport-style keys */
    setup(MF1_TYPE_1K, UID4, 4);
    CHECK(mf1_dict_default_nkeys >= 8);
    CHECK(memcmp(mf1_dict_default_keys[0], KEY_F, 6) == 0);
    {
        static const uint8_t k5[6] = {0x4D, 0x3A, 0x99, 0xC3, 0x51, 0xDD};
        uint8_t ks[6];
        memcpy(ks, mf1_dict_default_keys[5], 6);
        CHECK(memcmp(ks, k5, 6) == 0);
        set_sector(2, ks, KEY_B1);
        found = 0;
        CHECK_ST(mf1_dict_check(&pcd, &acard, 8, MF1_KEY_A, mf1_dict_default_keys,
                                mf1_dict_default_nkeys, &found), RF_OK);
        CHECK(found == 5);
        /* every default key authenticates a sector carrying it */
        for (uint32_t i = 0; i < mf1_dict_default_nkeys; i++) {
            set_sector(3, mf1_dict_default_keys[i], KEY_B1);
            reactivate();
            found = 0xFFFF;
            CHECK_ST(mf1_dict_check(&pcd, &acard, 12, MF1_KEY_A, mf1_dict_default_keys,
                                    mf1_dict_default_nkeys, &found), RF_OK);
            CHECK(found == i);
        }
        /* all distinct */
        for (uint32_t i = 0; i < mf1_dict_default_nkeys; i++)
            for (uint32_t j = i + 1; j < mf1_dict_default_nkeys; j++)
                CHECK(memcmp(mf1_dict_default_keys[i], mf1_dict_default_keys[j], 6) != 0);
    }

    /* transport error aborts: error on the 2nd attempt's AUTH frame */
    setup(MF1_TYPE_1K, UID4, 4);
    set_sector(1, KEY_A1, KEY_B1);
    found = 0x4321;
    /* attempt 0 = AUTH + {nr}{ar}... wrong key: the card answers nt, then silence; attempt 1 starts
     * with WUPA + SELECT of the known UID (no anticollision), then AUTH: error on that AUTH */
    inject_err(2 + 2 + 1, RF_TIMEOUT);
    CHECK_ST(mf1_dict_check(&pcd, &acard, 7, MF1_KEY_A, keys, 5, &found), RF_TIMEOUT);
    CHECK(found == 0x4321);
    CHECK(fc.n_auth_first == 1);
    /* error in the first attempt */
    reactivate();
    inject_err(1, RF_FIELD_OFF);
    CHECK_ST(mf1_dict_check(&pcd, &acard, 7, MF1_KEY_A, keys, 5, &found), RF_FIELD_OFF);
    /* re-activation fails (card gone): WUPA unanswered */
    reactivate();
    inject_silent(3);   /* AUTH, {nr}{ar}, then the WUPA */
    CHECK_ST(mf1_dict_check(&pcd, &acard, 7, MF1_KEY_A, keys, 5, &found), RF_NORESP);
    CHECK(found == 0x4321);

    /* NAK (block outside the card) aborts, it is not "wrong key" */
    reactivate();
    CHECK_ST(mf1_dict_check(&pcd, &acard, 250, MF1_KEY_A, keys, 5, &found), RF_NAK);

    /* arguments */
    CHECK_ST(mf1_dict_check(NULL, &acard, 7, 0, keys, 5, &found), RF_PARAM);
    CHECK_ST(mf1_dict_check(&pcd, NULL, 7, 0, keys, 5, &found), RF_PARAM);
    CHECK_ST(mf1_dict_check(&pcd, &acard, 7, 0, NULL, 5, &found), RF_PARAM);
    CHECK_ST(mf1_dict_check(&pcd, &acard, 7, 0, keys, 0, &found), RF_PARAM);
    CHECK_ST(mf1_dict_check(&pcd, &acard, 7, 0, keys, 5, NULL), RF_PARAM);
    CHECK_ST(mf1_dict_check(&pcd, &acard, 7, 2, keys, 5, &found), RF_PARAM);
    {   /* the card to re-select must have a complete UID */
        iso14a_card_t bad = acard;
        uint32_t n0 = fc.nframes;
        bad.uid_len = 5;
        CHECK_ST(mf1_dict_check(&pcd, &bad, 7, 0, keys, 5, &found), RF_PARAM);
        bad.uid_len = 0;
        CHECK_ST(mf1_dict_check(&pcd, &bad, 7, 0, keys, 5, &found), RF_PARAM);
        CHECK(fc.nframes == n0);
    }
}

/* ------------------------------------------- {nr}{ar} NACK (darkside) */
static uint32_t xs32(uint32_t *s)
{
    uint32_t x = *s;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return *s = x;
}

static void rand_key6(uint32_t *s, uint8_t k[6])
{
    for (int i = 0; i < 6; i++)
        k[i] = (uint8_t)xs32(s);
}

/* A card that answers {nr}{ar} with an encrypted 4-bit NACK has refused the
 * authentication: RF_AUTHERR (like silence), never RF_NAK; the NACK is kept
 * in the trace for M2c (darkside). A NAK to the AUTH command itself stays
 * RF_NAK (test_auth_failures, test_nested). */
static void test_auth_nack(void)
{
    /* clone behaviour: every failed {nr}{ar} is NACKed */
    setup(MF1_TYPE_1K, UID4, 4);
    fc.nack_all = true;
    CHECK_ST(mf1_reader_auth(&rd, 3, MF1_KEY_A, KEY_X), RF_AUTHERR);
    CHECK(!rd.authed);
    CHECK(fc.n_nack == 1);
    CHECK(fc.st == S_IDLE);
    CHECK(rd.last.nack && rd.last.nack_enc == fc.sent_nack);
    CHECK(rd.last.nr_enc != 0 || rd.last.ar_enc != 0);
    /* silence keeps nack false; a success clears it */
    reactivate();
    fc.nack_all = false;
    CHECK_ST(mf1_reader_auth(&rd, 3, MF1_KEY_A, KEY_X), RF_AUTHERR);
    CHECK(!rd.last.nack && rd.last.nack_enc == 0);
    reactivate();
    fc.nack_all = true;
    CHECK_ST(mf1_reader_auth(&rd, 3, MF1_KEY_A, KEY_F), RF_OK);
    CHECK(!rd.last.nack);
    CHECK(fc.n_nack == 1);

    /* nested auth with a wrong key whose decrypted nt happens to have the
     * right parity: {nr}{ar} goes out, the card NACKs -> RF_AUTHERR */
    uint32_t seed = 0x5EEDF00Du, n_nested_nack = 0, bad = 0;
    for (int t = 0; t < 4000 && n_nested_nack < 2; t++) {
        reactivate();
        if (mf1_reader_auth(&rd, 3, MF1_KEY_A, KEY_F) != RF_OK) { bad++; continue; }
        uint8_t k[6];
        rand_key6(&seed, k);
        uint32_t n0 = fc.n_nack;
        rf_status_t st = mf1_reader_auth(&rd, 3, MF1_KEY_A, k);
        if (fc.n_nack != n0) {
            n_nested_nack++;
            if (st != RF_AUTHERR || !rd.last.nested || !rd.last.nack || rd.authed) bad++;
        } else if (st != RF_PARITYERR && st != RF_AUTHERR) {
            bad++;
        }
    }
    CHECK(n_nested_nack == 2);
    CHECK(bad == 0);

    /* darkside rule of a real non-hardened card: wrong keys, the card NACKs
     * when all 8 encrypted parities happen to be right (p = 1/256) */
    setup(MF1_TYPE_1K, UID4, 4);
    fc.darkside = true;
    uint32_t n_autherr = 0, tries = 0, n_flag = 0;
    bad = 0;
    while (fc.n_nack < 3 && tries < 6000) {
        uint8_t k[6];
        rand_key6(&seed, k);
        uint32_t n0 = fc.n_nack;
        rf_status_t st = mf1_reader_auth(&rd, 3, MF1_KEY_A, k);
        if (st == RF_AUTHERR) n_autherr++;
        if (rd.last.nack) n_flag++;
        if (rd.last.nack != (fc.n_nack != n0)) bad++;
        tries++;
        reactivate();
    }
    CHECK(fc.n_nack == 3);
    CHECK(n_autherr == tries);
    CHECK(n_flag == 3 && bad == 0);
}

static void test_dict_nack(void)
{
    uint32_t found = 0xFFFFu;
    /* a clone that NACKs every failure: the search goes on to the right key */
    setup(MF1_TYPE_1K, UID4, 4);
    set_sector(1, KEY_A1, KEY_B1);
    fc.nack_all = true;
    const uint8_t k4[4][6] = { {1, 1, 1, 1, 1, 1}, {2, 2, 2, 2, 2, 2}, {3, 3, 3, 3, 3, 3},
                               {0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5} };
    CHECK_ST(mf1_dict_check(&pcd, &acard, 7, MF1_KEY_A, k4, 4, &found), RF_OK);
    CHECK(found == 3);
    CHECK(fc.n_nack == 3);
    CHECK(fc.st == S_AUTHED);

    /* FR-MF1-8 scale: 700 wrong keys then the right one against the darkside
     * rule (P(no NACK) = (255/256)^700 ~ 6 %); the run must have drawn at
     * least one NACK and still find the key */
    static uint8_t keys[701][6];
    uint32_t seed = 0xD1C7D1C7u;
    for (int i = 0; i < 700; i++) {
        rand_key6(&seed, keys[i]);
        if (memcmp(keys[i], KEY_A1, 6) == 0) keys[i][0] ^= 1u;
    }
    memcpy(keys[700], KEY_A1, 6);
    setup(MF1_TYPE_1K, UID7, 7);
    set_sector(1, KEY_A1, KEY_B1);
    fc.darkside = true;
    found = 0xFFFFu;
    CHECK_ST(mf1_dict_check(&pcd, &acard, 7, MF1_KEY_A, (const uint8_t (*)[6])keys, 701, &found), RF_OK);
    CHECK(found == 700);
    CHECK(fc.n_nack >= 1);
    CHECK(fc.n_auth_first == 701);
}

/* ------------------------------------------------- answer timing */
/* A genuine card ACKs the WRITE data phase and TRANSFER only after the
 * EEPROM was programmed (data sheet TTimeOut 10 ms): the reader's window
 * must cover it, else it reports RF_NORESP for a write that happened and
 * loses the session. */
static void test_slow_answers(void)
{
    setup(MF1_TYPE_1K, UID4, 4);
    set_sector(1, KEY_A1, KEY_B1);
    put_value(5, 100);
    CHECK_ST(mf1_reader_auth(&rd, 4, MF1_KEY_B, KEY_B1), RF_OK);
    CHECK(fc.last_wait == MF1_RX_WAIT_NFC);   /* AUTH: the short window */
    static const uint32_t delays[] = { 0, 2712 /* 0.2 ms */, 27120 /* 2 ms */,
                                       67800 /* 5 ms */, 132888 /* 9.8 ms */ };
    int32_t v = 100;
    for (size_t i = 0; i < sizeof delays / sizeof delays[0]; i++) {
        uint8_t w[16], b[16];
        for (int k = 0; k < 16; k++) w[k] = (uint8_t)(i * 31u + (uint32_t)k);
        fc.write2_delay = delays[i];
        fc.xfer_delay = delays[i];
        CHECK_ST(mf1_reader_write(&rd, 6, w), RF_OK);
        CHECK(rd.authed);
        CHECK(memcmp(fc.card.blocks[6], w, 16) == 0);
        CHECK(fc.last_wait >= 135600u);       /* data phase: ~10 ms */
        CHECK_ST(mf1_reader_value(&rd, MF1_CMD_DECREMENT, 5, 3), RF_OK);
        CHECK_ST(mf1_reader_transfer(&rd, 5), RF_OK);
        CHECK(rd.authed);
        CHECK(fc.last_wait >= 135600u);
        v -= 3;
        int32_t got;
        CHECK(mf1_value_valid(fc.card.blocks[5], &got, NULL) && got == v);
        CHECK_ST(mf1_reader_read(&rd, 6, b), RF_OK);   /* session still in step */
        CHECK(memcmp(b, w, 16) == 0);
        CHECK(fc.last_wait == MF1_RX_WAIT_NFC);
    }
    CHECK(fc.n_missed == 0);
    fc.write2_delay = fc.xfer_delay = 0;

    /* the value operand: silence = success, so a NAK that comes 0.4 ms
     * late must still be seen (fresh session) */
    reactivate();
    CHECK_ST(mf1_reader_auth(&rd, 4, MF1_KEY_B, KEY_B1), RF_OK);
    fc.nak_operand = true;
    fc.operand_delay = 5424;
    CHECK_ST(mf1_reader_value(&rd, MF1_CMD_INCREMENT, 5, 1), RF_NAK);
    CHECK(!rd.authed);
    CHECK(fc.n_missed == 0);

    /* an ACK beyond the window is lost: RF_NORESP, session dropped */
    reactivate();
    CHECK_ST(mf1_reader_auth(&rd, 4, MF1_KEY_B, KEY_B1), RF_OK);
    fc.write2_delay = 200000;
    uint8_t w[16] = { 0 };
    CHECK_ST(mf1_reader_write(&rd, 6, w), RF_NORESP);
    CHECK(!rd.authed);
    CHECK(fc.n_missed == 1);
    fc.write2_delay = 0;
}

int main(void)
{
    test_cards();
    test_auth_failures();
    test_nested();
    test_read_write();
    test_value();
    test_halt();
    test_get_nt();
    test_nr();
    test_dict();
    test_auth_nack();
    test_dict_nack();
    test_slow_answers();
    printf("test_mf1_reader: %d checks, %d failures\n", checks, fails);
    return fails ? 1 : 0;
}

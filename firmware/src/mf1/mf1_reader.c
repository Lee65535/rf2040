// SPDX-License-Identifier: MIT
/* MIFARE Classic reader transaction layer (see mf1_reader.h).
 * Ported from FeLeeCa mifare_reader.c (project owner's code, D11). */
#include "mf1_reader.h"

#include <string.h>

#include "iso14a.h"

#define NR_DEFAULT 0x5A17C3E9u

#define RX_BUF_BYTES 24u /* 192 framed bits >= the largest answer (READ = 162) */

static inline bool bit_get(const uint8_t *b, uint32_t i)
{
    return ((b[i >> 3] >> (i & 7u)) & 1u) != 0u;
}

/* Split n framed bytes (9n bits) into data bytes and parity bits (bit i of
 * *par = parity of byte i), without checking anything. */
static void raw_unframe(const uint8_t *fr, uint32_t n, uint8_t *bytes, uint8_t *par)
{
    uint8_t p = 0;
    for (uint32_t i = 0; i < n; i++) {
        uint8_t v = 0;
        for (uint32_t k = 0; k < 8u; k++)
            v = (uint8_t)(v | ((uint32_t)bit_get(fr, 9u * i + k) << k));
        bytes[i] = v;
        if (bit_get(fr, 9u * i + 8u))
            p = (uint8_t)(p | (1u << i));
    }
    if (par != NULL)
        *par = p;
}

static uint32_t xorshift32(uint32_t x)
{
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return x;
}

/* One transfer. expect_bits = receive window (0 = no answer expected),
 * wait_nfc = how long after FDT(n = 9) the answer may start (MF1_RX_WAIT_*).
 * Returns the transport status; RF_OK with nothing received while an answer
 * was expected becomes RF_NORESP. *nrx = framed bits received (0 on error). */
static rf_status_t xchg(mf1_reader_t *r, const uint8_t *txb, uint32_t ntx, uint32_t expect_bits,
                        uint32_t wait_nfc, uint8_t rx[RX_BUF_BYTES], uint32_t *nrx)
{
    iso14a_pcd_tx_t tx = {
        .bits = txb,
        .nbits = ntx,
        .fdt_n = ISO14A_PCD_FDT_N,
        .rx_wait_nfc = wait_nfc,
        .rx_max_bits = expect_bits,
    };
    iso14a_pcd_rx_t rr;
    memset(rx, 0, RX_BUF_BYTES);
    rr.bits = rx;
    rr.max_bits = RX_BUF_BYTES * 8u;
    rr.nbits = 0;
    rr.coll_bit = -1;
    *nrx = 0;
    rf_status_t st = r->pcd->xfer(r->pcd->ctx, &tx, &rr);
    if (st != RF_OK)
        return st;
    if (rr.nbits > rr.max_bits)
        return RF_OVERFLOW;
    *nrx = rr.nbits;
    if (rr.nbits == 0u && expect_bits != 0u)
        return RF_NORESP;
    return RF_OK;
}

static rf_status_t fail(mf1_reader_t *r, rf_status_t st)
{
    r->authed = false;
    return st;
}

static bool pcd_ok(const mf1_reader_t *r)
{
    return r != NULL && r->pcd != NULL && r->pcd->xfer != NULL;
}

void mf1_reader_init(mf1_reader_t *r, iso14a_pcd_t *pcd, const iso14a_card_t *card)
{
    memset(r, 0, sizeof *r);
    r->pcd = pcd;
    r->nr = NR_DEFAULT;
    if (card != NULL && card->uid_len >= 4u)
        r->uid = mf1_be32(&card->uid[card->uid_len - 4u]);
}

/* Encrypt a plain frame (data + CRC already appended) and send it. */
static rf_status_t send_enc(mf1_reader_t *r, const uint8_t *pt, uint32_t n, uint32_t expect_bits,
                            uint32_t wait_nfc, uint8_t rx[RX_BUF_BYTES], uint32_t *nrx)
{
    uint8_t fr[(9u * 18u + 7u) / 8u];
    uint32_t nb = mf1_enc_frame(&r->cs, pt, n, 0, fr);
    return xchg(r, fr, nb, expect_bits, wait_nfc, rx, nrx);
}

/* Interpret a 4-bit encrypted answer: RF_OK for ACK, RF_NAK otherwise. */
static rf_status_t eval_nibble(mf1_reader_t *r, const uint8_t rx[RX_BUF_BYTES], uint32_t nrx)
{
    if (nrx != 4u)
        return RF_FRAMEERR;
    return mf1_dec_nibble(&r->cs, rx[0] & 0x0Fu) == MF1_NIBBLE_ACK ? RF_OK : RF_NAK;
}

/* Encrypted command + 4-bit ACK expected within wait_nfc past FDT(9). */
static rf_status_t cmd_ack(mf1_reader_t *r, uint8_t cmd, uint8_t block, uint32_t wait_nfc)
{
    uint8_t f[4] = { cmd, block, 0, 0 };
    uint8_t rx[RX_BUF_BYTES];
    uint32_t nrx;
    iso14a_append_crc(f, 2);
    rf_status_t st = send_enc(r, f, 4, 4, wait_nfc, rx, &nrx);
    if (st == RF_OK)
        st = eval_nibble(r, rx, nrx);
    return st == RF_OK ? RF_OK : fail(r, st);
}

rf_status_t mf1_reader_auth(mf1_reader_t *r, uint8_t block, uint8_t keytype, const uint8_t key[6])
{
    if (!pcd_ok(r) || key == NULL || keytype > 1u)
        return RF_PARAM;
    const bool nested = r->authed;
    uint8_t rx[RX_BUF_BYTES];
    uint32_t nrx;
    uint8_t f[4] = { keytype ? MF1_CMD_AUTH_B : MF1_CMD_AUTH_A, block, 0, 0 };
    iso14a_append_crc(f, 2);

    memset(&r->last, 0, sizeof r->last);
    r->last.nested = nested;
    r->authed = false;

    rf_status_t st;
    if (nested) {
        st = send_enc(r, f, 4, MF1_NT_FRAMED_BITS, MF1_RX_WAIT_NFC, rx, &nrx);
    } else {
        uint8_t fr[5];
        size_t nb = iso14a_frame_bits(f, 32, true, fr, sizeof fr * 8u);
        st = xchg(r, fr, (uint32_t)nb, MF1_NT_FRAMED_BITS, MF1_RX_WAIT_NFC, rx, &nrx);
    }
    if (st != RF_OK)
        return st;
    if (nrx == 4u)
        return RF_NAK; /* NAK to the AUTH command itself (block / key refused).
                          Nested: the cipher is not used again, the session is gone */
    if (nrx != MF1_NT_FRAMED_BITS)
        return RF_FRAMEERR;

    uint32_t nt;
    memcpy(r->last.nt_framed, rx, 5);
    r->last.nt_framed[4] &= 0x0Fu;
    if (nested) {
        bool pok;
        nt = mf1_dec_nested_nt(&r->cs, key, r->uid, rx, &pok);
        r->last.nt = nt;
        if (!pok)
            return RF_PARITYERR;
    } else {
        uint8_t nb[4];
        size_t n = 0;
        rf_status_t us = iso14a_unframe(rx, MF1_NT_FRAMED_BITS, nb, sizeof nb, &n, NULL);
        if (n != 4u)
            return us == RF_OK ? RF_FRAMEERR : us;
        nt = mf1_be32(nb);
        r->last.nt = nt;
        if (us != RF_OK)
            return us;
        crypto1_init_key(&r->cs, key);
        (void)crypto1_word(&r->cs, r->uid ^ nt, false);
    }

    /* {nr}{ar}: nr is fed into the cipher, ar is not */
    uint8_t pt[8], fr[9], ct[8];
    mf1_put_be32(pt, r->nr);
    mf1_put_be32(pt + 4, crypto1_prng_successor(nt, 64));
    r->nr = xorshift32(r->nr != 0u ? r->nr : NR_DEFAULT); /* 0 is xorshift's fixed point */
    (void)mf1_enc_frame(&r->cs, pt, 8, 4, fr);
    raw_unframe(fr, 8, ct, &r->last.nrar_par);
    r->last.nr_enc = mf1_be32(ct);
    r->last.ar_enc = mf1_be32(ct + 4);

    st = xchg(r, fr, 72, MF1_NT_FRAMED_BITS, MF1_RX_WAIT_NFC, rx, &nrx);
    if (st == RF_NORESP)
        return RF_AUTHERR;
    if (st != RF_OK)
        return st;
    if (nrx == 4u) {
        /* The card refused {nr}{ar} with an encrypted NACK instead of
         * staying silent: non-hardened cards do so when all 8 encrypted
         * parities were right but ar was wrong (p = 1/256 per wrong key;
         * some clones on every failure). A failed authentication like
         * silence; the nibble is kept for M2c (darkside). */
        r->last.nack = true;
        r->last.nack_enc = (uint8_t)(rx[0] & 0x0Fu);
        return RF_AUTHERR;
    }
    if (nrx != MF1_NT_FRAMED_BITS)
        return RF_FRAMEERR;

    uint8_t at_ct[4], at[4];
    bool pok;
    raw_unframe(rx, 4, at_ct, &r->last.at_par);
    r->last.at_enc = mf1_be32(at_ct);
    (void)mf1_dec_frame(&r->cs, rx, MF1_NT_FRAMED_BITS, 0, at, &pok);
    if (mf1_be32(at) != crypto1_prng_successor(nt, 96))
        return RF_AUTHERR;
    if (!pok)
        return RF_PARITYERR;
    r->authed = true;
    return RF_OK;
}

rf_status_t mf1_reader_get_nt(mf1_reader_t *r, uint8_t block, uint8_t keytype, uint32_t *nt)
{
    if (!pcd_ok(r) || nt == NULL || keytype > 1u)
        return RF_PARAM;
    uint8_t f[4] = { keytype ? MF1_CMD_AUTH_B : MF1_CMD_AUTH_A, block, 0, 0 };
    uint8_t fr[5], rx[RX_BUF_BYTES], nb[4];
    uint32_t nrx;
    size_t n = 0;
    iso14a_append_crc(f, 2);
    size_t ntx = iso14a_frame_bits(f, 32, true, fr, sizeof fr * 8u);
    memset(&r->last, 0, sizeof r->last);
    r->authed = false;
    rf_status_t st = xchg(r, fr, (uint32_t)ntx, MF1_NT_FRAMED_BITS, MF1_RX_WAIT_NFC, rx, &nrx);
    if (st != RF_OK)
        return st;
    if (nrx == 4u)
        return RF_NAK;
    if (nrx != MF1_NT_FRAMED_BITS)
        return RF_FRAMEERR;
    memcpy(r->last.nt_framed, rx, 5);
    r->last.nt_framed[4] &= 0x0Fu;
    st = iso14a_unframe(rx, MF1_NT_FRAMED_BITS, nb, sizeof nb, &n, NULL);
    if (n != 4u)
        return st == RF_OK ? RF_FRAMEERR : st;
    r->last.nt = mf1_be32(nb);
    if (st != RF_OK)
        return st;
    *nt = r->last.nt;
    return RF_OK;
}

rf_status_t mf1_reader_read(mf1_reader_t *r, uint8_t block, uint8_t out[16])
{
    if (!pcd_ok(r) || out == NULL)
        return RF_PARAM;
    if (!r->authed)
        return RF_AUTHERR;
    uint8_t f[4] = { MF1_CMD_READ, block, 0, 0 };
    uint8_t rx[RX_BUF_BYTES], pt[18];
    uint32_t nrx;
    bool pok;
    iso14a_append_crc(f, 2);
    rf_status_t st = send_enc(r, f, 4, 18u * 9u, MF1_RX_WAIT_NFC, rx, &nrx);
    if (st != RF_OK)
        return fail(r, st);
    if (nrx == 4u)
        return fail(r, eval_nibble(r, rx, nrx) == RF_OK ? RF_FRAMEERR : RF_NAK);
    if (nrx != 18u * 9u)
        return fail(r, RF_FRAMEERR);
    (void)mf1_dec_frame(&r->cs, rx, nrx, 0, pt, &pok);
    if (!pok)
        return fail(r, RF_PARITYERR);
    if (!iso14a_check_crc(pt, 18))
        return fail(r, RF_CRCERR);
    memcpy(out, pt, 16);
    return RF_OK;
}

rf_status_t mf1_reader_write(mf1_reader_t *r, uint8_t block, const uint8_t in[16])
{
    if (!pcd_ok(r) || in == NULL)
        return RF_PARAM;
    if (!r->authed)
        return RF_AUTHERR;
    rf_status_t st = cmd_ack(r, MF1_CMD_WRITE, block, MF1_RX_WAIT_NFC);
    if (st != RF_OK)
        return st;
    uint8_t pt[18], rx[RX_BUF_BYTES];
    uint32_t nrx;
    memcpy(pt, in, 16);
    iso14a_append_crc(pt, 16);
    /* the ACK follows the EEPROM programming */
    st = send_enc(r, pt, 18, 4, MF1_RX_WAIT_WRITE_NFC, rx, &nrx);
    if (st == RF_OK)
        st = eval_nibble(r, rx, nrx);
    return st == RF_OK ? RF_OK : fail(r, st);
}

rf_status_t mf1_reader_value(mf1_reader_t *r, uint8_t cmd, uint8_t block, int32_t operand)
{
    if (!pcd_ok(r))
        return RF_PARAM;
    if (cmd != MF1_CMD_DECREMENT && cmd != MF1_CMD_INCREMENT && cmd != MF1_CMD_RESTORE)
        return RF_PARAM;
    if (!r->authed)
        return RF_AUTHERR;
    rf_status_t st = cmd_ack(r, cmd, block, MF1_RX_WAIT_NFC);
    if (st != RF_OK)
        return st;
    uint8_t pt[6], rx[RX_BUF_BYTES];
    uint32_t nrx;
    uint32_t u = (uint32_t)operand; /* little-endian on the wire */
    for (uint32_t i = 0; i < 4u; i++)
        pt[i] = (uint8_t)(u >> (8u * i));
    iso14a_append_crc(pt, 4);
    st = send_enc(r, pt, 6, 4, MF1_RX_WAIT_OPERAND_NFC, rx, &nrx);
    if (st == RF_NORESP)
        return RF_OK; /* silence (for the whole operand window) = success */
    if (st == RF_OK)
        st = eval_nibble(r, rx, nrx);
    return st == RF_OK ? RF_OK : fail(r, st);
}

rf_status_t mf1_reader_transfer(mf1_reader_t *r, uint8_t block)
{
    if (!pcd_ok(r))
        return RF_PARAM;
    if (!r->authed)
        return RF_AUTHERR;
    return cmd_ack(r, MF1_CMD_TRANSFER, block, MF1_RX_WAIT_WRITE_NFC); /* EEPROM write */
}

rf_status_t mf1_reader_halt(mf1_reader_t *r)
{
    if (!pcd_ok(r))
        return RF_PARAM;
    if (!r->authed)
        return RF_AUTHERR;
    uint8_t f[4] = { MF1_CMD_HALT, 0x00, 0, 0 };
    uint8_t rx[RX_BUF_BYTES];
    uint32_t nrx;
    iso14a_append_crc(f, 2);
    rf_status_t st = send_enc(r, f, 4, 4, MF1_RX_WAIT_NFC, rx, &nrx);
    r->authed = false;
    if (st == RF_NORESP)
        return RF_OK;
    if (st != RF_OK)
        return st;
    return nrx == 4u ? RF_NAK : RF_FRAMEERR; /* a HALTed card never answers */
}

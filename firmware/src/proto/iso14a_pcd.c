// SPDX-License-Identifier: MIT
/* ISO/IEC 14443-3 Type A reader logic over an injected bit-level transport
 * (docs/m2a-design.md §7, contract in iso14a_pcd.h). Pure C, flash.
 *
 * Clean-room: written from ISO/IEC 14443-2/-3 (public): short frame
 * REQA/WUPA, bit-oriented anticollision frames (SEL, NVB, partial UID-CLn),
 * BCC = XOR of the 4 UID-CLn bytes, SELECT/SAK with CRC_A, HLTA. */
#include <string.h>

#include "iso14a_pcd.h"
#include "iso14a.h"

#define CMD_REQA      0x26u
#define CMD_WUPA      0x52u
#define CMD_HLTA      0x50u
#define NVB_SELECT    0x70u
#define CL_BITS       40u   /* UID-CLn (4 bytes) + BCC */
#define ATQA_FRAMED   18u   /* 2 bytes + parity */
#define SAK_FRAMED    27u   /* SAK + CRC_A, with parity */
#define HLTA_RX_BITS   9u   /* short window: enough to see a NAK or a byte */

/* framed bit buffers: largest frame + slack so an over-long answer is
 * still observable (and rejected) instead of overrunning */
#define FRAMED_BYTES  ((ISO14A_MAX_FRAME_BITS + 7u) / 8u)
#define SMALL_RX_BYTES 16u

static const uint8_t s_sel[3] = { 0x93u, 0x95u, 0x97u };

static bool pcd_ok(const iso14a_pcd_t *p)
{
    return p != NULL && p->xfer != NULL;
}

/* One transport call with the module's fixed FDT class. Normalizes the
 * transport's out-parameters: RF_COLLISION needs 0 <= coll_bit < nbits
 * (else RF_FRAMEERR); a claimed nbits above the buffer -> RF_OVERFLOW. */
static rf_status_t pcd_xfer(iso14a_pcd_t *p, const uint8_t *txb, size_t ntx, uint32_t wait_nfc,
                            uint32_t rx_max_bits, uint8_t *rxb, size_t rx_bytes, iso14a_pcd_rx_t *rx)
{
    iso14a_pcd_tx_t tx = {
        .bits = txb,
        .nbits = (uint32_t)ntx,
        .fdt_n = ISO14A_PCD_FDT_N,
        .rx_wait_nfc = wait_nfc,
        .rx_max_bits = rx_max_bits,
    };
    memset(rxb, 0, rx_bytes);
    rx->bits = rxb;
    rx->max_bits = (uint32_t)(rx_bytes * 8u);
    rx->nbits = 0;
    rx->coll_bit = -1;
    rf_status_t st = p->xfer(p->ctx, &tx, rx);
    if (rx->nbits > rx->max_bits) {
        rx->nbits = rx->max_bits;
        return RF_OVERFLOW;
    }
    if (st == RF_COLLISION && (rx->coll_bit < 0 || (uint32_t)rx->coll_bit >= rx->nbits))
        return RF_FRAMEERR;
    return st;
}

rf_status_t iso14a_pcd_request(iso14a_pcd_t *p, bool wupa, uint8_t atqa[2])
{
    if (atqa == NULL)
        return RF_PARAM;
    atqa[0] = 0;
    atqa[1] = 0;
    if (!pcd_ok(p))
        return RF_PARAM;

    const uint8_t cmd = wupa ? CMD_WUPA : CMD_REQA;
    uint8_t txb[1];
    size_t ntx = iso14a_frame_bits(&cmd, 7u, false, txb, 8u); /* short frame */
    if (ntx != 7u)
        return RF_PARAM;

    uint8_t rxb[SMALL_RX_BYTES];
    iso14a_pcd_rx_t rx;
    rf_status_t st = pcd_xfer(p, txb, ntx, 0u, ATQA_FRAMED, rxb, sizeof rxb, &rx);
    if (st != RF_OK && st != RF_COLLISION)
        return st;

    /* best effort fill (collided ATQA = OR of the answers) */
    uint8_t a[2] = { 0, 0 };
    size_t nf = rx.nbits < ATQA_FRAMED ? rx.nbits : ATQA_FRAMED;
    rf_status_t us = iso14a_unframe_split(rxb, nf, 0u, a, sizeof a, NULL, NULL);
    atqa[0] = a[0];
    atqa[1] = a[1];

    if (st == RF_COLLISION)
        return RF_COLLISION;
    if (rx.nbits == 0u)
        return RF_NORESP;
    if (rx.nbits != ATQA_FRAMED)
        return RF_FRAMEERR;
    return us == RF_OK ? RF_OK : RF_PARITYERR;
}

/* Clear UID-CLn bits >= k (they are not known yet). */
static void cl_trim(uint8_t cl[5], uint32_t k)
{
    for (uint32_t b = k; b < CL_BITS; b++)
        cl[b >> 3] &= (uint8_t)~(1u << (b & 7u));
}

/* SELECT (SEL 70 UID-CLn BCC CRC_A) for one cascade level -> SAK. */
static rf_status_t pcd_select_cl(iso14a_pcd_t *p, uint8_t sel, const uint8_t cl[5], uint8_t *sak)
{
    uint8_t d[9];                 /* SEL NVB CLn(4) BCC CRC CRC */
    uint8_t fr[12];               /* framed TX: 9 bytes * 9 bits = 81 */
    uint8_t rxb[SMALL_RX_BYTES];
    iso14a_pcd_rx_t rx;
    d[0] = sel;
    d[1] = NVB_SELECT;
    memcpy(&d[2], cl, 5);
    iso14a_append_crc(d, 7u);
    size_t ntx = iso14a_frame_bits(d, 9u * 8u, true, fr, sizeof fr * 8u);
    if (ntx == 0u)
        return RF_PARAM;
    rf_status_t st = pcd_xfer(p, fr, ntx, 0u, SAK_FRAMED, rxb, sizeof rxb, &rx);
    if (st != RF_OK)
        return st;
    if (rx.nbits == 0u)
        return RF_NORESP;
    if (rx.nbits != SAK_FRAMED)
        return RF_FRAMEERR;
    uint8_t s[3];
    rf_status_t us = iso14a_unframe(rxb, SAK_FRAMED, s, sizeof s, NULL, NULL);
    if (us != RF_OK)
        return us;
    if (!iso14a_check_crc(s, 3u))
        return RF_CRCERR;
    *sak = s[0];
    return RF_OK;
}

/* Anticollision loop + SELECT for one cascade level. */
static rf_status_t pcd_level(iso14a_pcd_t *p, uint8_t sel, uint8_t cl[5], uint8_t *sak)
{
    uint8_t d[9];                 /* SEL NVB CLn(4) BCC [CRC CRC] */
    uint8_t fr[12];               /* framed TX: <= 9 bytes * 9 bits = 81 */
    uint8_t rxb[SMALL_RX_BYTES];
    iso14a_pcd_rx_t rx;
    rf_status_t st, us;
    uint32_t k = 0;               /* known UID-CLn bits */
    uint32_t colls = 0;

    memset(cl, 0, 5);
    while (k < CL_BITS) {
        d[0] = sel;
        d[1] = (uint8_t)(((2u + (k >> 3)) << 4) | (k & 7u)); /* NVB */
        memcpy(&d[2], cl, 5);
        size_t ntx = iso14a_frame_split(d, 0u, 16u + k, fr, sizeof fr * 8u);
        if (ntx == 0u)
            return RF_PARAM;
        /* PICC answers data bits k..39, split-framed */
        const uint32_t exp = (CL_BITS - k) + (5u - (k >> 3));

        st = pcd_xfer(p, fr, ntx, 0u, exp, rxb, sizeof rxb, &rx);
        if (st == RF_OK) {
            if (rx.nbits == 0u)
                return RF_NORESP;
            if (rx.nbits != exp)
                return RF_FRAMEERR;
            us = iso14a_unframe_split(rxb, exp, k, cl, 5u, NULL, NULL);
            if (us != RF_OK)
                return us;
            k = CL_BITS;
        } else if (st == RF_COLLISION) {
            if (++colls > ISO14A_PCD_MAX_COLL_ROUNDS)
                return RF_COLLISION;
            const uint32_t c = (uint32_t)rx.coll_bit;
            if (c >= exp)
                return RF_FRAMEERR;
            /* keep everything received before the collision; the byte that
             * holds it has no parity in [0, c), so its (OR-garbled) parity
             * is never checked; earlier whole bytes are. */
            us = iso14a_unframe_split(rxb, c, k, cl, 5u, NULL, NULL);
            if (us != RF_OK)
                return us;
            const size_t db = iso14a_framed_to_data_bit(c, k);
            if (db < k || db >= CL_BITS)
                return RF_FRAMEERR;
            const bool parity_pos = c > 0u && iso14a_framed_to_data_bit(c - 1u, k) == db;
            if (!parity_pos)
                cl[db >> 3] |= (uint8_t)(1u << (db & 7u));
            /* else: all 8 data bits of that byte arrived without collision */
            k = (uint32_t)db + 1u;
            cl_trim(cl, k);
        } else {
            return st;
        }
    }

    if ((uint8_t)(cl[0] ^ cl[1] ^ cl[2] ^ cl[3] ^ cl[4]) != 0u)
        return RF_CRCERR; /* BCC */
    return pcd_select_cl(p, sel, cl, sak);
}

rf_status_t iso14a_pcd_select(iso14a_pcd_t *p, iso14a_card_t *card)
{
    if (card == NULL)
        return RF_PARAM;
    card->uid_len = 0;
    if (!pcd_ok(p))
        return RF_PARAM;

    size_t n = 0;
    for (unsigned lvl = 0; lvl < 3u; lvl++) {
        uint8_t cl[5];
        uint8_t sak = 0;
        rf_status_t st = pcd_level(p, s_sel[lvl], cl, &sak);
        if (st != RF_OK)
            return st;
        if (sak & ISO14A_PCD_SAK_CASCADE) {
            if (lvl == 2u || cl[0] != ISO14A_PCD_CT)
                return RF_FRAMEERR;
            memcpy(&card->uid[n], &cl[1], 3);
            n += 3u;
        } else {
            memcpy(&card->uid[n], cl, 4);
            n += 4u;
            card->sak = sak;
            card->uid_len = (uint8_t)n;
            return RF_OK;
        }
    }
    return RF_FRAMEERR; /* not reached */
}

rf_status_t iso14a_pcd_activate(iso14a_pcd_t *p, bool wupa, iso14a_card_t *card)
{
    if (card == NULL)
        return RF_PARAM;
    card->uid_len = 0;
    rf_status_t st = iso14a_pcd_request(p, wupa, card->atqa);
    if (st != RF_OK && st != RF_COLLISION)
        return st;
    return iso14a_pcd_select(p, card);
}

rf_status_t iso14a_pcd_reselect(iso14a_pcd_t *p, bool wupa, iso14a_card_t *card)
{
    if (card == NULL || !pcd_ok(p))
        return RF_PARAM;
    const uint32_t len = card->uid_len;
    if (len != 4u && len != 7u && len != 10u)
        return RF_PARAM;
    const uint32_t nlev = len == 4u ? 1u : (len == 7u ? 2u : 3u);
    /* UID-CLn of every level as the card sent it during anticollision */
    uint8_t cls[3][5];
    for (uint32_t lvl = 0, n = 0; lvl < nlev; lvl++) {
        uint8_t *cl = cls[lvl];
        if (lvl + 1u < nlev) {
            cl[0] = ISO14A_PCD_CT;
            memcpy(&cl[1], &card->uid[n], 3);
            n += 3u;
        } else {
            memcpy(cl, &card->uid[n], 4);
        }
        cl[4] = (uint8_t)(cl[0] ^ cl[1] ^ cl[2] ^ cl[3]);   /* BCC */
    }

    rf_status_t st = iso14a_pcd_request(p, wupa, card->atqa);
    if (st != RF_OK && st != RF_COLLISION)
        return st;
    for (uint32_t lvl = 0; lvl < nlev; lvl++) {
        uint8_t sak = 0;
        st = pcd_select_cl(p, s_sel[lvl], cls[lvl], &sak);
        if (st != RF_OK)
            return st;
        const bool cascade = (sak & ISO14A_PCD_SAK_CASCADE) != 0u;
        if (cascade != (lvl + 1u < nlev))
            return RF_FRAMEERR;   /* the card's UID is not this long */
        if (!cascade)
            card->sak = sak;
    }
    return RF_OK;
}

rf_status_t iso14a_pcd_hlta(iso14a_pcd_t *p)
{
    if (!pcd_ok(p))
        return RF_PARAM;
    uint8_t d[4] = { CMD_HLTA, 0x00u, 0, 0 };
    iso14a_append_crc(d, 2u);
    uint8_t fr[5];
    size_t ntx = iso14a_frame_bits(d, 32u, true, fr, sizeof fr * 8u);
    if (ntx == 0u)
        return RF_PARAM;
    uint8_t rxb[SMALL_RX_BYTES];
    iso14a_pcd_rx_t rx;
    rf_status_t st = pcd_xfer(p, fr, ntx, 0u, HLTA_RX_BITS, rxb, sizeof rxb, &rx);
    if (st == RF_NORESP)
        return RF_OK;
    if (st == RF_OK)
        return rx.nbits == 0u ? RF_OK : RF_FRAMEERR;
    return st;
}

rf_status_t iso14a_pcd_transceive(iso14a_pcd_t *p, const uint8_t *tx, size_t tx_len, bool tx_crc,
                                  uint8_t *rx, size_t rx_max, size_t *rx_len, bool rx_crc,
                                  uint8_t *nibble, uint32_t wait_nfc)
{
    if (rx_len == NULL)
        return RF_PARAM;
    *rx_len = 0;
    if (!pcd_ok(p) || tx == NULL || tx_len == 0u || (rx_max != 0u && rx == NULL))
        return RF_PARAM;
    const size_t tcrc = tx_crc ? 2u : 0u;
    if (tx_len > ISO14A_MAX_FRAME_BYTES - tcrc)
        return RF_PARAM;

    uint8_t buf[ISO14A_MAX_FRAME_BYTES];
    memcpy(buf, tx, tx_len);
    if (tx_crc)
        iso14a_append_crc(buf, tx_len);
    uint8_t fr[FRAMED_BYTES];
    size_t ntx = iso14a_frame_bits(buf, (tx_len + tcrc) * 8u, true, fr, sizeof fr * 8u);
    if (ntx == 0u)
        return RF_PARAM;

    /* receive window */
    const size_t rcrc = rx_crc ? 2u : 0u;
    size_t win = rx_max > ISO14A_MAX_FRAME_BYTES ? ISO14A_MAX_FRAME_BYTES : rx_max;
    win += rcrc;
    if (win > ISO14A_MAX_FRAME_BYTES)
        win = ISO14A_MAX_FRAME_BYTES;
    uint32_t rx_bits = (uint32_t)win * 9u;
    if (nibble != NULL && rx_bits < 4u)
        rx_bits = 4u;

    uint8_t rfr[FRAMED_BYTES + 1u];
    iso14a_pcd_rx_t r;
    rf_status_t st = pcd_xfer(p, fr, ntx, wait_nfc, rx_bits, rfr, sizeof rfr, &r);

    if (rx_bits == 0u) { /* TX only */
        if (st == RF_NORESP)
            return RF_OK;
        if (st == RF_OK)
            return r.nbits == 0u ? RF_OK : RF_FRAMEERR;
        return st;
    }
    if (st != RF_OK)
        return st;
    if (r.nbits == 0u)
        return RF_NORESP;
    if (r.nbits == 4u) {
        if (nibble == NULL)
            return RF_FRAMEERR;
        *nibble = (uint8_t)(rfr[0] & 0x0Fu);
        return RF_OK;
    }
    if (r.nbits % 9u != 0u)
        return RF_FRAMEERR;

    uint8_t data[FRAMED_BYTES]; /* >= nbits / 9 bytes */
    size_t nb = 0;
    rf_status_t us = iso14a_unframe(rfr, r.nbits, data, sizeof data, &nb, NULL);
    if (us == RF_PARAM)
        return RF_PARAM;
    size_t dl = (rx_crc && nb >= 2u) ? nb - 2u : nb;
    if (dl > rx_max)
        return RF_PARAM;
    if (dl != 0u)
        memcpy(rx, data, dl);
    *rx_len = dl;
    if (us == RF_PARITYERR)
        return RF_PARITYERR;
    if (rx_crc && (nb < 2u || !iso14a_check_crc(data, nb)))
        return RF_CRCERR;
    return RF_OK;
}

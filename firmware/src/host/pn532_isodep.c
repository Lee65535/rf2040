// SPDX-License-Identifier: MIT
/* ISO/IEC 14443-4 PCD. NXP UM0701-02 §§7.2.1 and 7.3.8. RATS/ATTRIB
 * select CID 0 and 106 kbit/s. The PN532 host submits an APDU, the radio
 * sees I/R/S blocks. Each transfer uses the backend's CRC framing. */
#include "pn532_isodep.h"
#include "iso14b_pcd.h"
#include <string.h>

#define ISO_FSD_A  64u    /* RATS E0 50 in rf_pn532_be.c */
#define ISO_RETRY  3u
#define ISO_WTX_MAX 32u   /* bound one command even if a card issues WTX forever */
#define ISO_I      0x02u
#define ISO_CHAIN  0x10u
#define ISO_ACK    0xA2u
#define ISO_NAK    0xB2u
#define ISO_DESEL  0xC2u
#define ISO_WTX    0xF2u

_Static_assert(ISO14B_PCD_FSD <= ISO_FSD_A, "one RX buffer fits both protocols");

static void activate(pn532_t *p, uint8_t fsci, uint8_t fwi)
{
    /* The card can accept larger frames than our radio can transmit. */
    const uint16_t fsc = iso14b_fsc_bytes(fsci);
    p->iso_fsc = fsc > ISO_FSD_A ? ISO_FSD_A : (uint8_t)fsc;
    p->iso_fwi = fwi > 14u ? 4u : fwi;
    p->iso_seq = 0u;
}

bool pn532_iso_ats(pn532_t *p, const uint8_t *ats, uint16_t n)
{
    if (!ats || !n || ats[0] != n || n > ISO_FSD_A - 2u) return false;
    /* ATS without T0 uses FSCI 2. Without TB(1), FWI defaults to 4. */
    const uint8_t t0 = n == 1u ? 2u : ats[1];
    const unsigned tb = 2u + ((t0 >> 4) & 1u);
    if (n > 1u && n < tb + ((t0 >> 5) & 1u) + ((t0 >> 6) & 1u)) return false;
    activate(p, t0 & 15u, (t0 & 0x20u) ? ats[tb] >> 4 : 4u);
    return true;
}

/* FWT + 3 * 2^FWI etu (UM0701 p.132). Cap before multiplication.
 * The radio engine also budgets actual TX and RX duration within 50 ms. */
static uint32_t wait_nfc(const pn532_t *p, uint8_t wtx)
{
    const uint32_t fwt = (4096u + 3u * 128u) << p->iso_fwi;
    if (fwt >= PN532_WAIT_CAP_NFC) return PN532_WAIT_CAP_NFC;
    const uint32_t wait = fwt * wtx;
    return wait > PN532_WAIT_CAP_NFC ? PN532_WAIT_CAP_NFC : wait;
}

#if defined(RF_FIRMWARE) && defined(__GNUC__) && !defined(__clang__)
__attribute__((noinline, noclone))    /* stable indirect call site for stack_depth_app.cfg */
#endif
static rf_status_t iso_xfer(const pn532_be_t *be, void *c, uint8_t proto, uint32_t wait,
                            const uint8_t *tx, uint16_t tn, uint8_t *rx, uint16_t *rn)
{
    const uint16_t fsd = proto == RF_RD_14B ? ISO14B_PCD_FSD : ISO_FSD_A;
    const rf_xfer_job_t j = {
        .proto = proto, .flags = RF_XF_TX_CRC | RF_XF_RX_CRC, .wait_nfc = wait,
        .tx = tx, .tx_len = tn, .rx = rx, .rx_max = fsd
    };
    rf_xfer_out_t o = {0};
    *rn = 0u;
    if (be->beat) be->beat(c);
    if (be->abort && be->abort(c)) return RF_TIMEOUT;
    const rf_status_t st = be->xfer(c, &j, &o);
    if (be->abort && be->abort(c)) return RF_TIMEOUT;
    if (st != RF_OK) return st;
    if (o.rx_len > fsd - 2u) return RF_OVERFLOW;
    if (!o.rx_len || o.rx_last_bits) return RF_FRAMEERR;
    *rn = o.rx_len;
    return RF_OK;
}

uint16_t pn532_iso_attrib(pn532_t *p, const pn532_be_t *be, void *c, const uint8_t *atqb, uint16_t n, uint8_t *out)
{
    iso14b_atqb_t a;
    p->tg_iso_dep = 0u;
    out[0] = 0u;
    if (!iso14b_parse_atqb(atqb, n, &a) || !(a.proto_type & 1u)) return 1u;
    uint8_t cmd[ISO14B_ATTRIB_MIN], rx[ISO14B_PCD_FSD];
    uint16_t rn;
    activate(p, a.fsci, a.fwi);
    iso14b_build_attrib(cmd, sizeof cmd, a.pupi, 0u, ISO14B_PCD_FSDI, a.proto_type, 0u, NULL, 0u);
    if (iso_xfer(be, c, RF_RD_14B, wait_nfc(p, 1u), cmd, sizeof cmd, rx, &rn) != RF_OK ||
        (rx[0] & 15u) != 0u) return 1u;
    p->tg_iso_dep = 1u;
    out[0] = (uint8_t)rn;
    memcpy(out + 1, rx, rn);
    return rn + 1u;
}

static uint16_t status(pn532_t *p, uint8_t cmd, uint8_t st, uint8_t *out)
{
    p->last_err = st;
    return pn532_build_status(cmd, st, out);
}

static bool selected(const pn532_t *p)
{
    return p->tg_active && p->tg_iso_dep && p->field_on &&
           (p->tg_proto == RF_RD_14A || p->tg_proto == RF_RD_14B);
}

uint16_t pn532_iso_presence(pn532_t *p, const pn532_be_t *be, void *c, uint8_t *out)
{
    uint8_t st = PN532_ST_NOT_ACCEPT;
    if (selected(p)) {
        const uint8_t nak = ISO_NAK | p->iso_seq;
        uint8_t rx[ISO_FSD_A];
        uint16_t rn;
        const rf_status_t rc = iso_xfer(be, c, p->tg_proto, wait_nfc(p, 1u), &nak, 1u, rx, &rn);
        st = pn532_status_from_rf(rc);
        if (rc == RF_OK) {
            /* An R(ACK) or replay of the last I-block proves presence.
             * No new application data and no change of block number. */
            if (!(rn == 1u && (rx[0] & 0xFEu) == ISO_ACK) && (rx[0] & 0xFEu) != ISO_I)
                st = PN532_ST_FRAMING;
        } else if (rc == RF_FIELD_OFF) pn532_field_failed(p, rc);
    }
    return status(p, PN532_CMD_DIAGNOSE, st, out);
}

/* Exchange one APDU. Every accepted I-block advances the block number.
 * While chaining a response, repeat R(ACK) after a lost block. Outside
 * response chaining, R(NAK) asks the card to recover a lost reply. */
uint16_t pn532_iso_exchange(pn532_t *p, const pn532_be_t *be, void *c, const uint8_t *in, uint16_t n, uint8_t *out)
{
    if (!selected(p) || n < 4u || n > PN532_BODY_MAX || in[2] != 1u || p->iso_fsc < 16u || p->iso_fsc > ISO_FSD_A)
        return status(p, PN532_CMD_IN_DATA_EXCHANGE, PN532_ST_NOT_ACCEPT, out);

    uint8_t block[ISO_FSD_A], rx[ISO_FSD_A], ctrl[2];
    const uint8_t *tx = block;
    uint16_t tn = 0u, rn, sent = 3u, used = 3u;
    const unsigned max_inf = p->iso_fsc - 3u;
    unsigned retries = 0u, extensions = 0u;
    uint8_t wtx = 1u;
    bool receiving = false;
    uint8_t error = PN532_ST_FRAMING;
    for (;;) {
        if (!tn) {
            const unsigned left = n - sent;
            const unsigned count = left > max_inf ? max_inf : left;
            block[0] = ISO_I | p->iso_seq | (left > count ? ISO_CHAIN : 0u);
            memcpy(block + 1, in + sent, count);
            tx = block;
            tn = 1u + count;
        }
        const rf_status_t st = iso_xfer(be, c, p->tg_proto, wait_nfc(p, wtx), tx, tn, rx, &rn);
        wtx = 1u;
        if (st != RF_OK) {
            if (st == RF_FIELD_OFF) {
                pn532_field_failed(p, st);
                return status(p, PN532_CMD_IN_DATA_EXCHANGE, pn532_status_from_rf(st), out);
            }
            if (st == RF_OVERFLOW || st == RF_PARAM || ++retries > ISO_RETRY) {
                error = pn532_status_from_rf(st);
                break;
            }
            ctrl[0] = (receiving ? ISO_ACK : ISO_NAK) | p->iso_seq;
            tx = ctrl;
            tn = 1u;
            continue;
        }

        const uint8_t pcb = rx[0];
        if (pcb == ISO_WTX && rn == 2u) {
            wtx = rx[1] & 0x3Fu;
            if (!wtx || wtx > 59u || ++extensions > ISO_WTX_MAX) break;
            ctrl[0] = ISO_WTX;
            ctrl[1] = wtx;
            tx = ctrl;
            tn = 2u;
            continue;
        }
        if ((pcb & 0xEEu) == ISO_ACK && rn == 1u && !receiving) {
            if (pcb == (ISO_ACK | p->iso_seq) && n - sent > (int)max_inf) {
                sent += max_inf;
                p->iso_seq ^= 1u;
                tn = 0u;
                retries = 0u;
            } else {
                if (++retries > ISO_RETRY) break;
                tn = 0u; /* retransmit this I-block with the same number */
            }
            continue;
        }
        if ((pcb & 0xEEu) != ISO_I || n - sent > (int)max_inf) break;
        if ((pcb & 1u) != p->iso_seq) {
            if (++retries > ISO_RETRY) break;
        } else {
            const uint16_t size = rn - 1u;
            if (size > PN532_BODY_MAX - used) {
                error = PN532_ST_BUF_OVERFLOW;
                break;
            }
            if (!size && (pcb & ISO_CHAIN)) break;
            memcpy(out + used, rx + 1, size);
            used += size;
            p->iso_seq ^= 1u;
            if (!(pcb & ISO_CHAIN)) {
                status(p, PN532_CMD_IN_DATA_EXCHANGE, PN532_ST_OK, out);
                return used;
            }
            retries = 0u;
            receiving = true;
        }
        ctrl[0] = (receiving ? ISO_ACK : ISO_NAK) | p->iso_seq;
        tx = ctrl;
        tn = 1u;
    }

    /* UM0701 p.132: abort a failed exchange with S(DESELECT). Never
     * expose bytes from an incomplete response to the host. */
    const uint8_t deselect = ISO_DESEL;
    if (iso_xfer(be, c, p->tg_proto, PN532_DESELECT_WAIT_NFC, &deselect, 1u, rx, &rn) == RF_FIELD_OFF)
        pn532_field_failed(p, RF_FIELD_OFF);
    p->tg_active = 0u;
    p->tg_iso_dep = 0u;
    p->tg_released = 1u;
    p->tg_uid_len = 0u;
    p->tg_sak = 0u;
    return status(p, PN532_CMD_IN_DATA_EXCHANGE, error, out);
}

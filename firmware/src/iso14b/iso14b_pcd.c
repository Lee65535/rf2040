// SPDX-License-Identifier: MIT
/* ISO 14443-3 Type B reader transactions (iso14b_pcd.h; docs/m2c-iso14b-design.md §9.4). */
#include <string.h>

#include "iso14b_pcd.h"

/* One transaction: cmd (no CRC, n bytes) + CRC out, the answer (CRC checked and stripped) into rx. rx_wire_max
 * is the size of the transport buffer rx. */
static rf_status_t xchg(const iso14b_pcd_t *p, const uint8_t *cmd, uint32_t n, uint32_t wait_nfc,
                        uint8_t *rx, uint32_t rx_wire_max, uint32_t *rx_len)
{
    uint8_t wire[ISO14B_FRAME_MAX];
    if (n > sizeof(wire) - 2u)
        return RF_PARAM;
    memcpy(wire, cmd, n);
    iso14b_crc_append(wire, n);
    uint32_t got = 0;
    *rx_len = 0;
    rf_status_t st = p->xfer(p->ctx, wire, n + 2u, wait_nfc, rx, rx_wire_max, &got);
    if (st != RF_OK)
        return st;
    if (got > rx_wire_max)
        return RF_OVERFLOW;
    if (got < 3u)
        return got == 0u ? RF_NORESP : RF_FRAMEERR;
    if (!iso14b_crc_ok(rx, got))
        return RF_CRCERR;
    *rx_len = got - 2u;
    return RF_OK;
}

rf_status_t iso14b_pcd_detect(const iso14b_pcd_t *p, uint8_t afi, uint8_t n_exp, bool wupb,
                              iso14b_found_t *out, uint32_t max, uint32_t *n, uint32_t *collisions)
{
    if (n) *n = 0;
    if (collisions) *collisions = 0;
    if (!p || !p->xfer || !out || !n || n_exp > 4u)
        return RF_PARAM;

    uint32_t nout = 0, ncoll = 0;
    const uint32_t slots = 1u << n_exp;
    uint8_t cmd[3], rx[ISO14B_ATQB_MAX + 2u + 1u];
    for (uint32_t s = 1; s <= slots; s++) {
        const uint32_t cn = s == 1u ? iso14b_build_reqb(cmd, afi, n_exp, wupb, false)
                                    : iso14b_build_slot_marker(cmd, (uint8_t)s);
        uint32_t rl = 0;
        rf_status_t st = xchg(p, cmd, cn, ISO14B_WAIT_ATQB, rx, sizeof(rx), &rl);
        if (st == RF_NORESP)
            continue;
        iso14b_found_t f;
        if (st == RF_OK && iso14b_parse_atqb(rx, rl, &f.atqb)) {
            f.slot = (uint8_t)s;
            if (nout < max)
                out[nout++] = f;
        } else if (st == RF_OK || st == RF_CRCERR || st == RF_FRAMEERR || st == RF_OVERFLOW || st == RF_COLLISION) {
            ncoll++;
        } else {
            *n = nout;
            if (collisions) *collisions = ncoll;
            return st;
        }
    }
    *n = nout;
    if (collisions) *collisions = ncoll;
    return nout ? RF_OK : (ncoll ? RF_CRCERR : RF_NORESP);
}

rf_status_t iso14b_pcd_attrib(const iso14b_pcd_t *p, const iso14b_atqb_t *a, uint8_t cid, uint8_t *mbli_cid)
{
    if (!p || !p->xfer || !a)
        return RF_PARAM;
    if (!(a->fo & 0x01u))
        cid = 0;
    cid &= 0x0Fu;
    uint8_t cmd[ISO14B_ATTRIB_MIN];
    /* P1 00: default TR0/TR1, SOF/EOF kept; P2 0x02: FSDI 2 (32 B) in b4..b1, rate bits b8..b5 00 = 106 kbps both ways */
    (void)iso14b_build_attrib(cmd, sizeof(cmd), a->pupi, 0x00, (uint8_t)ISO14B_PCD_FSDI, (uint8_t)(a->proto_type & 0x0Fu),
                              cid, NULL, 0);
    uint8_t rx[8];
    uint32_t rl = 0;
    rf_status_t st = xchg(p, cmd, sizeof(cmd), iso14b_fwt_nfc(a->fwi), rx, sizeof(rx), &rl);
    if (st != RF_OK)
        return st;
    if (rl != 1u || (rx[0] & 0x0Fu) != cid)
        return RF_FRAMEERR;
    if (mbli_cid) *mbli_cid = rx[0];
    return RF_OK;
}

rf_status_t iso14b_pcd_hltb(const iso14b_pcd_t *p, const iso14b_atqb_t *a)
{
    if (!p || !p->xfer || !a)
        return RF_PARAM;
    uint8_t cmd[ISO14B_HLTB_LEN], rx[8];
    (void)iso14b_build_hltb(cmd, a->pupi);
    uint32_t rl = 0;
    rf_status_t st = xchg(p, cmd, sizeof(cmd), iso14b_fwt_nfc(a->fwi), rx, sizeof(rx), &rl);
    if (st != RF_OK)
        return st;
    if (rl != 1u)
        return RF_FRAMEERR;
    return rx[0] == 0x00u ? RF_OK : RF_NAK;
}

rf_status_t iso14b_pcd_raw(const iso14b_pcd_t *p, const iso14b_atqb_t *a, const uint8_t *tx, uint32_t n,
                           uint8_t *rx, uint32_t rx_max, uint32_t *rx_len)
{
    if (rx_len) *rx_len = 0;
    if (!p || !p->xfer || !a || !tx || !rx || !rx_len || n == 0u || n > ISO14B_FRAME_MAX - 2u)
        return RF_PARAM;
    uint8_t w[ISO14B_PCD_FSD];
    uint32_t rl = 0;
    rf_status_t st = xchg(p, tx, n, iso14b_fwt_nfc(a->fwi), w, sizeof(w), &rl);
    if (st != RF_OK)
        return st;
    if (rl > rx_max)
        return RF_OVERFLOW;
    memcpy(rx, w, rl);
    *rx_len = rl;
    return RF_OK;
}

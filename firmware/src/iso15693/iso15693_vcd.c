// SPDX-License-Identifier: MIT
/* ISO 15693-3 reader transactions (iso15693_vcd.h; docs/m2c-iso15693-design.md §9.5). Flash code (not on the tag
 * path): libc and division are fine here. */
#include <string.h>

#include "iso15693_vcd.h"

/* One transaction: cmd (no CRC, n bytes; n == 0: a lone EOF) + CRC out, the answer (CRC checked and stripped) into
 * rx. rx_wire_max is the window size handed to the transport (answer incl. CRC) and the size of rx. */
static rf_status_t xchg(iso15693_vcd_t *v, const uint8_t *cmd, uint32_t n, uint32_t wait, uint8_t *rx,
                        uint32_t rx_wire_max, uint32_t *rx_len)
{
    uint8_t wire[ISO15693_VCD_TX_MAX];
    wire[0] = 0;   /* a lone EOF (n == 0) passes an initialised, unused buffer */
    *rx_len = 0;
    if (n > sizeof(wire) - 2u)
        return RF_PARAM;
    if (n) {
        memcpy(wire, cmd, n);
        iso14b_crc_append(wire, n);
    }
    if (wait == ISO15693_WAIT_NONE)
        rx_wire_max = 0;
    uint32_t got = 0;
    const rf_status_t st = v->xfer(v->ctx, wire, n ? n + 2u : 0u, wait, rx, rx_wire_max, &got);
    if (st != RF_OK)
        return st;
    if (wait == ISO15693_WAIT_NONE)
        return RF_OK;
    if (got > rx_wire_max)
        return RF_OVERFLOW;
    if (got < 3u)
        return got == 0u ? RF_NORESP : RF_FRAMEERR;
    if (!iso14b_crc_ok(rx, got))
        return RF_CRCERR;
    *rx_len = got - 2u;
    return RF_OK;
}

/* A command answer (CRC stripped): `01 <err>` -> RF_NAK (last_err), other error shapes -> RF_FRAMEERR, an OK answer
 * must have ok_len bytes. */
static rf_status_t answer(iso15693_vcd_t *v, const uint8_t *rx, uint32_t rl, uint32_t ok_len)
{
    if (rl >= 1u && (rx[0] & ISO15693_RSP_ERROR)) {
        if (rl != 2u)
            return RF_FRAMEERR;
        v->last_err = rx[1];
        return RF_NAK;
    }
    return rl == ok_len ? RF_OK : RF_FRAMEERR;
}

static bool ok_vcd(const iso15693_vcd_t *v)
{
    return v && v->xfer;
}

rf_status_t iso15693_vcd_inventory(iso15693_vcd_t *v, bool afi_en, uint8_t afi, uint8_t depth_max,
                                   iso15693_inv_t *out, uint32_t max, uint32_t *n, uint32_t *collisions)
{
    if (n) *n = 0;
    if (collisions) *collisions = 0;
    if (!ok_vcd(v) || !n || (max && !out) || depth_max > ISO15693_VCD_DEPTH_MAX)
        return RF_PARAM;
    v->last_err = 0;
    uint32_t nout = 0, ncoll = 0, sp = 0;
    v->stack[sp++] = (iso15693_vcd_mask_t){ 0, 0, 0 };
    while (sp) {
        const iso15693_vcd_mask_t m = v->stack[--sp];
        const uint8_t mb[2] = { (uint8_t)m.mask, (uint8_t)(m.mask >> 8) };
        uint8_t req[ISO15693_INV_REQ_MAX];
        const size_t rn = iso15693_build_inventory(req, ISO15693_VCD_FLAGS_BASE, false, afi_en, afi, m.len, mb);
        uint32_t coll_slots = 0;
        for (uint32_t s = 0; s < 16u; s++) {
            uint8_t rx[ISO15693_INV_RSP_LEN + 2u];
            uint32_t rl = 0;
            const rf_status_t st = xchg(v, req, s == 0u ? (uint32_t)rn : 0u, ISO15693_WAIT_T1, rx, sizeof(rx), &rl);
            if (st == RF_NORESP)
                continue;
            iso15693_inv_t f;
            if (st == RF_OK && iso15693_parse_inventory_rsp(rx, rl, &f.dsfid, f.uid)) {
                bool dup = false;
                for (uint32_t i = 0; i < nout && !dup; i++)
                    dup = memcmp(out[i].uid, f.uid, 8) == 0;
                if (!dup && nout < max)
                    out[nout++] = f;
            } else if (st == RF_OK || st == RF_COLLISION || st == RF_FRAMEERR || st == RF_CRCERR ||
                       st == RF_OVERFLOW) {
                coll_slots |= 1u << s;
            } else {
                *n = nout;
                if (collisions) *collisions = ncoll;
                return st;
            }
        }
        /* children pushed 15..0 so that slot 0 is run first */
        for (uint32_t k = 16; k-- > 0u;) {
            if (!(coll_slots & (1u << k)))
                continue;
            if ((uint32_t)(m.len >> 2) < depth_max && sp < ISO15693_VCD_STACK)
                v->stack[sp++] = (iso15693_vcd_mask_t){ (uint16_t)(m.mask | (k << m.len)), (uint8_t)(m.len + 4u), 0 };
            else
                ncoll++;
        }
    }
    *n = nout;
    if (collisions) *collisions = ncoll;
    return nout ? RF_OK : (ncoll ? RF_COLLISION : RF_NORESP);
}

rf_status_t iso15693_vcd_sysinfo(iso15693_vcd_t *v, const uint8_t *uid, iso15693_sysinfo_t *s)
{
    if (!ok_vcd(v) || !s)
        return RF_PARAM;
    v->last_err = 0;
    uint8_t req[10], rx[ISO15693_SYSINFO_MAX + 2u];
    const size_t rn = iso15693_build_req(req, sizeof(req), ISO15693_VCD_FLAGS_BASE, ISO15693_CMD_SYSINFO, uid, NULL, 0);
    uint32_t rl = 0;
    const rf_status_t st = xchg(v, req, (uint32_t)rn, ISO15693_WAIT_T1, rx, sizeof(rx), &rl);
    if (st != RF_OK)
        return st;
    if (rx[0] & ISO15693_RSP_ERROR)
        return answer(v, rx, rl, 0);
    return iso15693_parse_sysinfo(rx, rl, s) ? RF_OK : RF_FRAMEERR;
}

/* one Read Single (k == 0) or Read Multiple of k blocks from blk into out / sec_out */
static rf_status_t read_blocks(iso15693_vcd_t *v, const uint8_t *uid, uint32_t blk, uint32_t k, bool multi,
                               uint32_t bsize, bool sec, uint8_t *out, uint8_t *sec_out)
{
    const uint32_t per = bsize + (sec ? 1u : 0u);
    const uint8_t par[2] = { (uint8_t)blk, (uint8_t)(k - 1u) };
    uint8_t req[12], rx[ISO15693_VCD_RX_MAX];
    const size_t rn = iso15693_build_req(req, sizeof(req), (uint8_t)(ISO15693_VCD_FLAGS_BASE | (sec ? ISO15693_REQ_OPTION : 0u)),
                                         multi ? ISO15693_CMD_READN : ISO15693_CMD_READ1, uid, par, multi ? 2u : 1u);
    uint32_t rl = 0;
    const rf_status_t st = xchg(v, req, (uint32_t)rn, ISO15693_WAIT_T1, rx, 1u + k * per + 2u, &rl);
    if (st != RF_OK)
        return st;
    const rf_status_t a = answer(v, rx, rl, 1u + k * per);
    if (a != RF_OK)
        return a;
    const uint8_t *p = rx + 1;
    for (uint32_t i = 0; i < k; i++) {
        if (sec) {
            if (sec_out)
                sec_out[i] = *p;
            p++;
        }
        memcpy(out + i * bsize, p, bsize);
        p += bsize;
    }
    return RF_OK;
}

rf_status_t iso15693_vcd_read(iso15693_vcd_t *v, const uint8_t *uid, uint8_t first, uint16_t count,
                              uint8_t bsize, bool sec, uint8_t *out, uint32_t out_max, uint8_t *sec_out)
{
    if (!ok_vcd(v) || !out || count == 0u || (uint32_t)first + count > 256u || bsize == 0u || bsize > 32u)
        return RF_PARAM;
    v->last_err = 0;
    if (out_max < (uint32_t)count * bsize)
        return RF_OVERFLOW;
    const uint32_t per = (uint32_t)bsize + (sec ? 1u : 0u);
    uint32_t chunk = (ISO15693_VCD_RX_MAX - 3u) / per;
    if (chunk > ISO15693_VCD_READ_CHUNK)
        chunk = ISO15693_VCD_READ_CHUNK;
    bool single = false;
    uint32_t done = 0;
    while (done < count) {
        uint32_t k = count - done;
        if (k > chunk)
            k = chunk;
        const uint32_t blk = (uint32_t)first + done;
        if (!single) {
            const rf_status_t st = read_blocks(v, uid, blk, k, true, bsize, sec, out + done * bsize,
                                               sec_out ? sec_out + done : NULL);
            if (st == RF_OK) {
                done += k;
                continue;
            }
            if (st != RF_NAK || (v->last_err != ISO15693_ERR_NOT_SUPP && v->last_err != ISO15693_ERR_FORMAT))
                return st;
            single = true;   /* Read Multiple not supported: Read Single from here on */
        }
        for (uint32_t i = 0; i < k; i++) {
            const rf_status_t st = read_blocks(v, uid, blk + i, 1, false, bsize, sec, out + (done + i) * bsize,
                                               sec_out ? sec_out + done + i : NULL);
            if (st != RF_OK)
                return st;
        }
        done += k;
    }
    return RF_OK;
}

/* write-class request (21, 22): option 0 -> WRITE window; option 1 -> T1 window, delay, lone EOF */
static rf_status_t write_class(iso15693_vcd_t *v, const uint8_t *req, uint32_t rn, bool option)
{
    uint8_t rx[4];
    uint32_t rl = 0;
    if (!option) {
        const rf_status_t st = xchg(v, req, rn, ISO15693_WAIT_WRITE, rx, sizeof(rx), &rl);
        return st != RF_OK ? st : answer(v, rx, rl, 1);
    }
    rf_status_t st = xchg(v, req, rn, ISO15693_WAIT_T1, rx, sizeof(rx), &rl);
    if (st == RF_OK)
        return answer(v, rx, rl, 1);   /* a VICC that answers at once (01 xx -> RF_NAK); no EOF */
    if (st != RF_NORESP)
        return st;
    if (v->delay)
        v->delay(v->ctx, ISO15693_VCD_OPT_EOF_DELAY_US);
    st = xchg(v, NULL, 0, ISO15693_WAIT_T1, rx, sizeof(rx), &rl);
    return st != RF_OK ? st : answer(v, rx, rl, 1);
}

rf_status_t iso15693_vcd_write(iso15693_vcd_t *v, const uint8_t *uid, uint8_t blk, const uint8_t *data,
                               uint8_t bsize, bool option)
{
    if (!ok_vcd(v) || !data || bsize == 0u || bsize > 32u)
        return RF_PARAM;
    v->last_err = 0;
    uint8_t par[33], req[2u + 8u + 33u];
    par[0] = blk;
    memcpy(par + 1, data, bsize);
    const size_t rn = iso15693_build_req(req, sizeof(req),
                                         (uint8_t)(ISO15693_VCD_FLAGS_BASE | (option ? ISO15693_REQ_OPTION : 0u)),
                                         ISO15693_CMD_WRITE1, uid, par, 1u + bsize);
    return write_class(v, req, (uint32_t)rn, option);
}

rf_status_t iso15693_vcd_lock(iso15693_vcd_t *v, const uint8_t *uid, uint8_t blk, bool option)
{
    if (!ok_vcd(v))
        return RF_PARAM;
    v->last_err = 0;
    uint8_t req[11];
    const size_t rn = iso15693_build_req(req, sizeof(req),
                                         (uint8_t)(ISO15693_VCD_FLAGS_BASE | (option ? ISO15693_REQ_OPTION : 0u)),
                                         ISO15693_CMD_LOCK, uid, &blk, 1);
    return write_class(v, req, (uint32_t)rn, option);
}

rf_status_t iso15693_vcd_simple(iso15693_vcd_t *v, uint8_t cmd, const uint8_t *uid)
{
    if (!ok_vcd(v))
        return RF_PARAM;
    if (cmd != ISO15693_CMD_STAY_QUIET && cmd != ISO15693_CMD_SELECT && cmd != ISO15693_CMD_RESET_RDY)
        return RF_PARAM;
    if (cmd != ISO15693_CMD_RESET_RDY && !uid)
        return RF_PARAM;
    v->last_err = 0;
    uint8_t req[10], rx[4];
    const size_t rn = iso15693_build_req(req, sizeof(req), ISO15693_VCD_FLAGS_BASE, cmd, uid, NULL, 0);
    uint32_t rl = 0;
    if (cmd == ISO15693_CMD_STAY_QUIET) {
        const rf_status_t st = xchg(v, req, (uint32_t)rn, ISO15693_WAIT_NONE, rx, 0, &rl);
        return (st == RF_OK || st == RF_NORESP) ? RF_OK : st;
    }
    const rf_status_t st = xchg(v, req, (uint32_t)rn, ISO15693_WAIT_T1, rx, sizeof(rx), &rl);
    return st != RF_OK ? st : answer(v, rx, rl, 1);
}

rf_status_t iso15693_vcd_raw(iso15693_vcd_t *v, const uint8_t *tx, uint32_t n, uint32_t wait,
                             uint8_t *rx, uint32_t rx_max, uint32_t *rx_len)
{
    if (rx_len) *rx_len = 0;
    if (!ok_vcd(v) || !rx_len || (n && !tx) || (rx_max && !rx) || n > ISO15693_VCD_TX_MAX - 2u ||
        wait > ISO15693_WAIT_NONE)
        return RF_PARAM;
    v->last_err = 0;
    uint8_t w[ISO15693_VCD_RX_MAX];
    const uint32_t wmax = rx_max > ISO15693_VCD_RX_MAX - 2u ? ISO15693_VCD_RX_MAX : rx_max + 2u;
    uint32_t rl = 0;
    const rf_status_t st = xchg(v, tx, n, wait, w, wmax, &rl);
    if (st != RF_OK)
        return st;
    if (rl > rx_max)
        return RF_OVERFLOW;
    if (rl)
        memcpy(rx, w, rl);
    *rx_len = rl;
    return RF_OK;
}

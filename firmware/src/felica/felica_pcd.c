// SPDX-License-Identifier: MIT
/* FeliCa reader transactions (docs/m2c-felica-design.md §9.4); contract and decisions in felica_pcd.h. */
#include <string.h>

#include "felica_pcd.h"

uint32_t felica_pmm_timeout_nfc(uint8_t mrti, uint32_t n)
{
    uint32_t e = (uint32_t)(mrti >> 6), b = (uint32_t)((mrti >> 3) & 7u), a = (uint32_t)(mrti & 7u);
    return (FELICA_PMM_T_NFC * ((b + 1u) * n + (a + 1u))) << (2u * e);   /* * 4^E */
}

rf_status_t felica_pcd_poll(const felica_pcd_t *p, uint16_t sc, uint8_t rc, uint8_t tsn,
                            felica_card_info_t *out, uint32_t max, uint32_t *n, uint32_t *collisions)
{
    uint32_t nout = 0, ncoll = 0;
    if (n) *n = 0;
    if (collisions) *collisions = 0;
    if (!p || !p->xfer || !p->poll_resp || !out || !n || tsn > 15 || rc > 2)
        return RF_PARAM;
    /* Polling responses of one transaction: the transport's scratch (felica_pcd_t.poll_resp, M3 §3.5) */
    felica_pcd_resp_t *const poll_resp = p->poll_resp;

    uint8_t cmd[FELICA_CMD_FRAME_MAX];
    (void)felica_cmd_build_poll((uint8_t)(sc >> 8), (uint8_t)sc, rc, tsn, cmd);
    felica_pcd_req_t rq = {
        .pkt = cmd,
        .rx_open_nfc = FELICA_SLOT0_NFC - FELICA_RD_EARLY_NFC,
        .rx_window_nfc = FELICA_RD_EARLY_NFC + FELICA_SLOT_NFC * ((uint32_t)tsn + 1u) + FELICA_RD_TAIL_NFC,
        .polling = 1,
    };
    uint32_t got = 0;
    rf_status_t st = p->xfer(p->ctx, &rq, poll_resp, FELICA_PCD_MAX_SLOTS, &got);
    if (st != RF_OK && st != RF_NORESP)
        return st;
    if (got > FELICA_PCD_MAX_SLOTS)
        got = FELICA_PCD_MAX_SLOTS;

    for (uint32_t i = 0; i < got; i++) {
        const felica_pcd_resp_t *r = &poll_resp[i];
        felica_card_info_t ci;
        memset(&ci, 0, sizeof(ci));
        if (r->st != RF_OK || r->len == 0 || felica_cmd_parse_poll(r->pkt, r->len, ci.idm, ci.pmm) != 0) {
            ncoll++;
            continue;
        }
        ci.slot = r->slot;
        if (rc == 1 && felica_cmd_poll_sc(r->pkt, r->len, ci.sc) == 0)
            ci.has_sc = 1;
        if (nout < max)
            out[nout++] = ci;
    }
    *n = nout;
    if (collisions) *collisions = ncoll;
    return nout ? RF_OK : RF_NORESP;
}

/* One command / one answer: the shared tail of read, write and rsc. The answer is checked for being a frame of the
 * expected response code from this card's IDm; *resp is the caller's buffer. */
static rf_status_t transact(const felica_pcd_t *p, const felica_card_info_t *card, const uint8_t *cmd,
                            uint8_t pmm_index, uint32_t blocks, uint8_t want_code, felica_pcd_resp_t *resp)
{
    felica_pcd_req_t rq = {
        .pkt = cmd,
        .rx_open_nfc = FELICA_RD_MIN_TURN_NFC,
        .rx_window_nfc = felica_pmm_timeout_nfc(card->pmm[pmm_index], blocks) + FELICA_PCD_MAX_FRAME_NFC,
        .polling = 0,
    };
    uint32_t got = 0;
    rf_status_t st = p->xfer(p->ctx, &rq, resp, 1, &got);
    if (st != RF_OK)
        return st;
    if (got == 0)
        return RF_NORESP;
    if (resp->st != RF_OK)
        return resp->st;
    if (resp->len < 10 || resp->pkt[0] != resp->len || resp->pkt[1] != want_code)
        return RF_FRAMEERR;
    if (memcmp(resp->pkt + 2, card->idm, 8) != 0)
        return RF_COLLISION;   /* another card answered */
    return RF_OK;
}

rf_status_t felica_pcd_read(const felica_pcd_t *p, const felica_card_info_t *card, uint16_t service,
                            const uint8_t *blocks, uint32_t n, uint8_t *out, uint8_t *sf1, uint8_t *sf2)
{
    if (!p || !p->xfer || !card || !blocks || !out || n < 1 || n > FELICA_CMD_MAX_BLOCKS)
        return RF_PARAM;
    uint8_t cmd[FELICA_CMD_FRAME_MAX];
    if (felica_cmd_build_read(card->idm, service, blocks, (int)n, cmd) < 0)
        return RF_PARAM;
    felica_pcd_resp_t resp;
    rf_status_t st = transact(p, card, cmd, 5, n, 0x07, &resp);
    if (st != RF_OK)
        return st;
    uint8_t f1 = 0, f2 = 0;
    if (felica_cmd_parse_read(resp.pkt, resp.len, (int)n, out, &f1, &f2) != 0)
        return RF_FRAMEERR;
    if (sf1) *sf1 = f1;
    if (sf2) *sf2 = f2;
    return f1 == 0 ? RF_OK : RF_NAK;
}

rf_status_t felica_pcd_write(const felica_pcd_t *p, const felica_card_info_t *card, uint16_t service,
                             uint8_t block, const uint8_t data[16], uint8_t *sf1, uint8_t *sf2)
{
    if (!p || !p->xfer || !card || !data)
        return RF_PARAM;
    uint8_t cmd[FELICA_CMD_FRAME_MAX];
    (void)felica_cmd_build_write(card->idm, service, block, data, cmd);
    felica_pcd_resp_t resp;
    rf_status_t st = transact(p, card, cmd, 6, 1, 0x09, &resp);
    if (st != RF_OK)
        return st;
    uint8_t f1 = 0, f2 = 0;
    if (felica_cmd_parse_write(resp.pkt, resp.len, &f1, &f2) != 0)
        return RF_FRAMEERR;
    if (sf1) *sf1 = f1;
    if (sf2) *sf2 = f2;
    return f1 == 0 ? RF_OK : RF_NAK;
}

rf_status_t felica_pcd_rsc(const felica_pcd_t *p, const felica_card_info_t *card,
                           uint8_t *codes, uint32_t max, uint32_t *n)
{
    if (n) *n = 0;
    if (!p || !p->xfer || !card || !codes || !n)
        return RF_PARAM;
    uint8_t cmd[FELICA_CMD_FRAME_MAX];
    (void)felica_cmd_build_rsc(card->idm, cmd);
    felica_pcd_resp_t resp;
    rf_status_t st = transact(p, card, cmd, 2, 1, 0x0D, &resp);
    if (st != RF_OK)
        return st;
    int got = felica_cmd_parse_rsc(resp.pkt, resp.len, codes, (int)(max > FELICA_CMD_SYSTEMS_MAX ? FELICA_CMD_SYSTEMS_MAX : max));
    if (got < 0)
        return RF_FRAMEERR;
    *n = (uint32_t)got;
    return RF_OK;
}

/* ---- transport helpers (S4) ---- */

uint8_t felica_pcd_slot_of(uint32_t t_nfc)
{
    const uint32_t lo = FELICA_SLOT0_NFC - FELICA_RD_EARLY_NFC;
    if (t_nfc < lo)
        return 0;
    const uint32_t s = (t_nfc - lo) / FELICA_SLOT_NFC;
    return (uint8_t)(s < FELICA_PCD_MAX_SLOTS ? s : FELICA_PCD_MAX_SLOTS - 1u);
}

uint32_t felica_pcd_frames(const felica_env_ev_t *ev, uint32_t ne, const felica_env_cfg_t *cfg, uint32_t t0_nfc,
                           uint8_t polling, felica_pcd_resp_t *resp, uint32_t max, uint32_t *first_nfc)
{
    uint32_t k = 0, pos = 0;
    if (first_nfc)
        *first_nfc = 0;
    if (!ev || !cfg || !resp)
        return 0;
    const uint32_t cpf = cfg->cycles_per_fc ? cfg->cycles_per_fc : (uint32_t)RF_SYS_PER_FC;
    /* every successful call advances pos (O-S1.6); the bound covers a decoder that would not */
    for (uint32_t guard = 0; k < max && pos < ne && guard <= ne; guard++) {
        felica_pcd_resp_t *r = &resp[k];
        felica_rx_info_t info;
        const uint32_t before = pos;
        const rf_status_t st = felica_env_decode(ev, ne, &pos, cfg, r->pkt, FELICA_PKT_MAX, &info);
        if (st == RF_NORESP)
            break;
        r->st = st;
        r->len = st == RF_OK ? r->pkt[0] : 0u;
        const uint32_t t = t0_nfc + info.first_cyc / cpf;
        r->slot = polling ? felica_pcd_slot_of(t) : 0u;
        if (k == 0 && first_nfc)
            *first_nfc = t;
        k++;
        if (pos <= before)
            break;
    }
    return k;
}

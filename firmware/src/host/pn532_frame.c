// SPDX-License-Identifier: MIT
/* PN532 frame parser / builder (docs/m3-design.md §6.1). Pure: no SDK, no libc calls. See
 * pn532_frame.h for the wire format and the resync rules. */
#include "pn532_frame.h"

enum {
    S_SCAN = 0,   /* outside a frame: hunting "00 FF" */
    S_LEN,        /* after the sync */
    S_ACK,        /* LEN 00: expect FF (ACK) */
    S_FF,         /* LEN FF: 00 NACK, FF extended, 01 normal 255, else bad */
    S_LCS,        /* normal frame LCS */
    S_XLM, S_XLL, S_XLCS,   /* extended header */
    S_BODY, S_DCS
};

#define PN_Q_MAX 16u

void pn_rx_reset(pn_rx_t *p)
{
    p->st = S_SCAN;
    p->len = 0u; p->idx = 0u; p->sum = 0u;
    p->prev = 0x01u;        /* not 00: a leading FF does not sync */
    p->wake_run = 0u;
    p->hn = 0u; p->pn = 0u; p->pi = 0u;
}

void pn_rx_init(pn_rx_t *p)
{
    pn_rx_reset(p);
    p->bad_lcs = 0u; p->bad_dcs = 0u; p->resync = 0u; p->wake = 0u;
    for (uint32_t i = 0; i < PN532_BODY_MAX; i++) p->body[i] = 0u;
}

static void to_scan(pn_rx_t *p, uint8_t prev)
{
    p->st = S_SCAN;
    p->prev = prev;
    p->hn = 0u;
    p->wake_run = 0u;
}

static void start_body(pn_rx_t *p)
{
    p->idx = 0u;
    p->sum = 0u;
    p->st = S_BODY;
}

/* One byte. *fail = a header check failed: the caller rescans hdr[0..hn) + b. */
static pn_rx_ev_t step(pn_rx_t *p, uint8_t b, bool *fail)
{
    *fail = false;
    switch (p->st) {
    case S_SCAN:
        if (b == 0x55u) {
            if (p->wake_run < 0xFFu) p->wake_run++;
            if (p->wake_run == 2u) p->wake++;
        } else {
            p->wake_run = 0u;
        }
        if (b == 0xFFu && p->prev == 0x00u) {
            p->st = S_LEN;
            p->hn = 0u;
        }
        p->prev = b;
        return PN_RX_NONE;
    case S_LEN:
        p->hdr[p->hn++] = b;
        if (b == 0x00u) {
            p->st = S_ACK;
        } else if (b == 0xFFu) {
            p->st = S_FF;
        } else {
            p->len = b;
            p->st = S_LCS;
        }
        return PN_RX_NONE;
    case S_ACK:
        if (b == 0xFFu) { to_scan(p, b); return PN_RX_ACK; }
        p->bad_lcs++;
        *fail = true;
        return PN_RX_BAD;
    case S_FF:
        if (b == 0x00u) { to_scan(p, 0x01u); return PN_RX_NACK; }   /* the 00 is LCS, not a preamble */
        if (b == 0xFFu) { p->hdr[p->hn++] = b; p->st = S_XLM; return PN_RX_NONE; }
        if (b == 0x01u) { p->len = 0xFFu; start_body(p); return PN_RX_NONE; }   /* normal LEN 255 */
        p->bad_lcs++;
        *fail = true;
        return PN_RX_BAD;
    case S_LCS:
        if ((uint8_t)(p->len + b) == 0u) { start_body(p); return PN_RX_NONE; }
        p->bad_lcs++;
        *fail = true;
        return PN_RX_BAD;
    case S_XLM:
        p->hdr[p->hn++] = b;
        p->len = (uint16_t)((uint16_t)b << 8);
        p->st = S_XLL;
        return PN_RX_NONE;
    case S_XLL:
        p->hdr[p->hn++] = b;
        p->len = (uint16_t)(p->len | b);
        p->st = S_XLCS;
        return PN_RX_NONE;
    case S_XLCS:
        if ((uint8_t)((uint8_t)(p->len >> 8) + (uint8_t)p->len + b) != 0u ||
            p->len == 0u || p->len > PN532_BODY_MAX) {
            p->bad_lcs++;
            *fail = true;
            return PN_RX_BAD;
        }
        start_body(p);
        return PN_RX_NONE;
    case S_BODY:
        p->body[p->idx++] = b;
        p->sum = (uint8_t)(p->sum + b);
        if (p->idx >= p->len) p->st = S_DCS;
        return PN_RX_NONE;
    case S_DCS:
        to_scan(p, 0x01u);   /* a DCS of 00 is not a preamble */
        if ((uint8_t)(p->sum + b) != 0u) { p->bad_dcs++; return PN_RX_BAD; }
        if (p->len == 1u && p->body[0] == 0x7Fu) return PN_RX_ERRFRAME;
        return PN_RX_FRAME;
    default:
        to_scan(p, 0x01u);
        return PN_RX_NONE;
    }
}

pn_rx_ev_t pn_rx_byte(pn_rx_t *p, uint8_t b)
{
    uint8_t q[PN_Q_MAX];
    uint32_t qn = 0u, qi = 0u;
    while (p->pi < p->pn && qn < PN_Q_MAX - 1u) q[qn++] = p->pend[p->pi++];
    p->pi = 0u; p->pn = 0u;
    q[qn++] = b;

    pn_rx_ev_t ev = PN_RX_NONE;
    while (qi < qn) {
        uint8_t c = q[qi++];
        bool fail;
        pn_rx_ev_t e = step(p, c, &fail);
        if (fail) {
            /* rescan: the header bytes after the failed sync, the failing byte, then the rest */
            uint8_t t[PN_Q_MAX];
            uint32_t tn = 0u;
            for (uint32_t k = 0; k < p->hn && tn < PN_Q_MAX; k++) t[tn++] = p->hdr[k];
            if (tn < PN_Q_MAX) t[tn++] = c;
            while (qi < qn && tn < PN_Q_MAX) t[tn++] = q[qi++];
            for (uint32_t k = 0; k < tn; k++) q[k] = t[k];
            qn = tn; qi = 0u;
            p->resync++;
            to_scan(p, 0xFFu);   /* the scan resumes after the FF of the failed sync */
            ev = PN_RX_BAD;
            continue;
        }
        if (e != PN_RX_NONE) {
            ev = e;
            while (qi < qn && p->pn < (uint8_t)sizeof p->pend) p->pend[p->pn++] = q[qi++];
            break;
        }
    }
    return ev;
}

uint32_t pn_build_frame(uint8_t *out, const uint8_t *body, uint16_t n)
{
    if (n == 0u || n > PN532_BODY_MAX) return 0u;
    uint32_t o = 0u;
    out[o++] = 0x00u; out[o++] = 0x00u; out[o++] = 0xFFu;
    if (n <= PN532_NORMAL_MAX) {
        out[o++] = (uint8_t)n;
        out[o++] = (uint8_t)(0u - n);
    } else {
        out[o++] = 0xFFu; out[o++] = 0xFFu;
        uint8_t hi = (uint8_t)(n >> 8), lo = (uint8_t)n;
        out[o++] = hi; out[o++] = lo;
        out[o++] = (uint8_t)(0u - (uint32_t)hi - lo);
    }
    uint8_t sum = 0u;
    for (uint32_t i = 0; i < n; i++) { out[o++] = body[i]; sum = (uint8_t)(sum + body[i]); }
    out[o++] = (uint8_t)(0u - sum);
    out[o++] = 0x00u;
    return o;
}

uint32_t pn_build_ack(uint8_t *out)
{
    out[0] = 0x00u; out[1] = 0x00u; out[2] = 0xFFu; out[3] = 0x00u; out[4] = 0xFFu; out[5] = 0x00u;
    return PN532_ACK_LEN;
}

uint32_t pn_build_nack(uint8_t *out)
{
    out[0] = 0x00u; out[1] = 0x00u; out[2] = 0xFFu; out[3] = 0xFFu; out[4] = 0x00u; out[5] = 0x00u;
    return PN532_NACK_LEN;
}

uint32_t pn_build_error(uint8_t *out)
{
    out[0] = 0x00u; out[1] = 0x00u; out[2] = 0xFFu; out[3] = 0x01u;
    out[4] = 0xFFu; out[5] = 0x7Fu; out[6] = 0x81u; out[7] = 0x00u;
    return PN532_ERR_LEN;
}

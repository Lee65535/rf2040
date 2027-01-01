// SPDX-License-Identifier: MIT
/* ISO 14443-3 Type B command builders / parsers (iso14b_cmd.h; docs/m2c-iso14b-design.md §9.1). */
#include <string.h>

#include "iso14b_cmd.h"

size_t iso14b_build_reqb(uint8_t *out, uint8_t afi, uint8_t n_exp, bool wupb, bool ext)
{
    if (!out || n_exp > 4u)
        return 0;
    out[0] = ISO14B_CMD_REQB;
    out[1] = afi;
    out[2] = (uint8_t)(n_exp | (wupb ? 0x08u : 0u) | (ext ? 0x10u : 0u));
    return 3;
}

size_t iso14b_build_slot_marker(uint8_t *out, uint8_t slot)
{
    if (!out || slot < 2u || slot > 16u)
        return 0;
    out[0] = (uint8_t)(((slot - 1u) << 4) | 0x05u);
    return 1;
}

size_t iso14b_build_attrib(uint8_t *out, size_t max, const uint8_t pupi[4], uint8_t p1, uint8_t p2,
                           uint8_t p3, uint8_t p4, const uint8_t *inf, size_t inf_len)
{
    if (!out || !pupi || (inf_len && !inf) || inf_len > max || max - inf_len < ISO14B_ATTRIB_MIN)
        return 0;
    out[0] = ISO14B_CMD_ATTRIB;
    memcpy(out + 1, pupi, 4);
    out[5] = p1; out[6] = p2; out[7] = p3; out[8] = p4;
    if (inf_len)
        memcpy(out + 9, inf, inf_len);
    return ISO14B_ATTRIB_MIN + inf_len;
}

size_t iso14b_build_hltb(uint8_t *out, const uint8_t pupi[4])
{
    if (!out || !pupi)
        return 0;
    out[0] = ISO14B_CMD_HLTB;
    memcpy(out + 1, pupi, 4);
    return ISO14B_HLTB_LEN;
}

size_t iso14b_build_atqb(uint8_t *out, const iso14b_atqb_t *a)
{
    if (!out || !a || (a->proto_len != 3u && a->proto_len != 4u))
        return 0;
    out[0] = ISO14B_CMD_ATQB;
    memcpy(out + 1, a->pupi, 4);
    memcpy(out + 5, a->app, 4);
    memcpy(out + 9, a->proto, a->proto_len);
    return 9u + a->proto_len;
}

bool iso14b_parse_atqb(const uint8_t *d, size_t n, iso14b_atqb_t *a)
{
    if (!d || !a || (n != ISO14B_ATQB_MIN && n != ISO14B_ATQB_MAX) || d[0] != ISO14B_CMD_ATQB)
        return false;
    memset(a, 0, sizeof(*a));
    memcpy(a->pupi, d + 1, 4);
    memcpy(a->app, d + 5, 4);
    a->proto_len = (uint8_t)(n - 9u);
    memcpy(a->proto, d + 9, a->proto_len);
    a->bitrate = d[9];
    a->fsci = (uint8_t)(d[10] >> 4);
    a->proto_type = (uint8_t)(d[10] & 0x0Fu);
    a->fwi = (uint8_t)(d[11] >> 4);
    a->adc = (uint8_t)((d[11] >> 2) & 3u);
    a->fo = (uint8_t)(d[11] & 3u);
    a->sfgi = n == ISO14B_ATQB_MAX ? (uint8_t)(d[12] >> 4) : 0u;
    return true;
}

bool RF_RAMFUNC(iso14b_parse_reqb)(const uint8_t *d, size_t n, uint8_t *afi, uint8_t *n_exp, bool *wupb, bool *ext)
{
    if (!d || n != 3u || d[0] != ISO14B_CMD_REQB)
        return false;
    const uint8_t param = d[2];
    if ((param & 0xE0u) != 0u || (param & 7u) > 4u)   /* RFU bits b8..b6, N = 2^n with n 5..7 RFU */
        return false;
    if (afi) *afi = d[1];
    if (n_exp) *n_exp = (uint8_t)(param & 7u);
    if (wupb) *wupb = (param & 0x08u) != 0u;
    if (ext) *ext = (param & 0x10u) != 0u;
    return true;
}

int RF_RAMFUNC(iso14b_parse_slot_marker)(const uint8_t *d, size_t n)
{
    if (!d || n != 1u || (d[0] & 0x0Fu) != 0x05u || (d[0] >> 4) == 0u)
        return -1;
    return (int)(d[0] >> 4) + 1;
}

bool RF_RAMFUNC(iso14b_afi_match)(uint8_t req_afi, uint8_t card_afi)
{
    if (req_afi == 0u)
        return true;
    if ((req_afi & 0x0Fu) == 0u)
        return (req_afi & 0xF0u) == (card_afi & 0xF0u);
    return req_afi == card_afi;
}

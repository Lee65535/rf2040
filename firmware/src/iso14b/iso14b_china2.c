// SPDX-License-Identifier: MIT
/* CHINA_II personality and generic Type B card (iso14b_china2.h; docs/m2c-iso14b-design.md §9.3). */
#include <string.h>

#include "iso14b_china2.h"
#include "rf_types.h"   /* RF_APP_RAMFUNC (M3-S8, docs/m3-design.md §15.21) */

void iso14b_china2_card(iso14b_card_t *c, const uint8_t uid[ISO14B_CHINA2_UID_LEN])
{
    static const uint8_t app[4] = { 0xD1, 0x03, 0x86, 0x0C };
    static const uint8_t proto[3] = { 0x00, 0x80, 0x80 };
    memset(c, 0, sizeof(*c));
    memcpy(c->app, app, 4);
    memcpy(c->proto, proto, 3);
    c->proto_len = 3;
    c->afi = 0x00;
    c->attrib_cid_echo = 1;
    c->on_frame = iso14b_china2_frame;
    c->ctx = (void *)uid;
}

uint32_t RF_APP_RAMFUNC(iso14b_china2_frame)(void *ctx, const uint8_t *in, uint32_t n, uint8_t *out, uint32_t max)
{
    static const uint8_t cmd[5] = { 0x00, 0x36, 0x00, 0x00, 0x08 };
    if (!ctx || !in || !out || n != sizeof(cmd) || memcmp(in, cmd, sizeof(cmd)) != 0 ||
        max < ISO14B_CHINA2_UID_LEN + 2u)
        return 0;
    memcpy(out, ctx, ISO14B_CHINA2_UID_LEN);
    out[8] = 0x90;
    out[9] = 0x00;
    return ISO14B_CHINA2_UID_LEN + 2u;
}

void iso14b_generic_card(iso14b_card_t *c, const uint8_t pupi[4])
{
    static const uint8_t proto[3] = { 0x00, 0x50, 0x40 };
    memset(c, 0, sizeof(*c));
    memcpy(c->pupi, pupi, 4);
    memcpy(c->proto, proto, 3);
    c->proto_len = 3;
}

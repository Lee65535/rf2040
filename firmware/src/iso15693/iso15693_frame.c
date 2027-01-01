// SPDX-License-Identifier: MIT
/* ISO 15693 frame helpers (iso15693_frame.h; docs/m2c-iso15693-design.md §3). The CRC is iso14b_crc* (C2). */
#include "iso15693_frame.h"

bool RF_RAMFUNC(iso15693_afi_match)(uint8_t req_afi, uint8_t card_afi)
{
    if (req_afi == 0u)
        return true;                                       /* 00: every card */
    if ((req_afi & 0x0Fu) == 0u)
        return (card_afi & 0xF0u) == req_afi;              /* X0: family X, any sub-family */
    return card_afi == req_afi;                            /* 0Y and XY: exact */
}

void iso15693_uid_to_msb(const uint8_t air[8], uint8_t msb[8])
{
    uint8_t t[8];
    for (uint32_t i = 0; i < 8u; i++)
        t[i] = air[7u - i];
    for (uint32_t i = 0; i < 8u; i++)
        msb[i] = t[i];                                     /* air == msb (in place) works */
}

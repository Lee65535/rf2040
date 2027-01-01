// SPDX-License-Identifier: MIT
/* FeliCa wire-frame helpers (felica_frame.h; docs/m2c-felica-design.md §3).
 * Written fresh from the CRC-16/XMODEM definition (contract §0: no RFAL
 * code). RF_RAMFUNC: no libc, no division (the tag TX encoder calls these
 * from SRAM). */
#include "felica_frame.h"

uint16_t RF_RAMFUNC(felica_crc)(const uint8_t *p, size_t n)
{
    uint16_t crc = 0u;
    for (size_t i = 0; i < n; i++)
        crc = felica_crc_byte(crc, p[i]);
    return crc;
}

size_t RF_RAMFUNC(felica_frame_body)(const uint8_t *pkt, uint8_t *out, size_t max)
{
    if (pkt == NULL || out == NULL)
        return 0;
    const size_t len = pkt[0];
    if (len < 2u || len > FELICA_PKT_MAX || max < len + 4u)
        return 0;
    /* volatile stores: the copy loop must never become a memcpy call */
    volatile uint8_t *o = out;
    o[0] = FELICA_SYNC0;
    o[1] = FELICA_SYNC1;
    uint16_t crc = 0u;
    for (size_t i = 0; i < len; i++) {
        const uint8_t b = pkt[i];
        o[2u + i] = b;
        crc = felica_crc_byte(crc, b);
    }
    o[2u + len] = (uint8_t)(crc >> 8);
    o[3u + len] = (uint8_t)crc;
    return len + 4u;
}

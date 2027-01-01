// SPDX-License-Identifier: MIT
/* ISO 14443-B CRC and timing helpers (iso14b_frame.h; docs/m2c-iso14b-design.md §3). Written fresh from the
 * CRC-16/X-25 definition. The CRC functions are RF_RAMFUNC (tag path): no libc, no division. */
#include "iso14b_frame.h"

/* One byte of the reflected 0x8408 CRC without a loop (the nibble-folding form of the polynomial). */
static inline __attribute__((always_inline)) uint16_t crc_step(uint16_t crc, uint8_t b)
{
    uint8_t q = (uint8_t)(b ^ (uint8_t)crc);
    q = (uint8_t)(q ^ (uint8_t)(q << 4));
    return (uint16_t)((crc >> 8) ^ ((uint16_t)q << 8) ^ ((uint16_t)q << 3) ^ (uint16_t)(q >> 4));
}

uint16_t RF_RAMFUNC(iso14b_crc)(const uint8_t *d, size_t n)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < n; i++)
        crc = crc_step(crc, d[i]);
    return (uint16_t)~crc;
}

void RF_RAMFUNC(iso14b_crc_append)(uint8_t *d, size_t n)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < n; i++)
        crc = crc_step(crc, d[i]);
    crc = (uint16_t)~crc;
    d[n] = (uint8_t)crc;
    d[n + 1u] = (uint8_t)(crc >> 8);
}

bool RF_RAMFUNC(iso14b_crc_ok)(const uint8_t *d, size_t n)
{
    if (n < 3u)
        return false;
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < n - 2u; i++)
        crc = crc_step(crc, d[i]);
    crc = (uint16_t)~crc;
    return d[n - 2u] == (uint8_t)crc && d[n - 1u] == (uint8_t)(crc >> 8);
}

uint32_t iso14b_fwt_nfc(uint8_t fwi)
{
    if (fwi > 14u)
        fwi = 4u;
    return 4096u << fwi;
}

uint16_t iso14b_fsc_bytes(uint8_t fsci)
{
    static const uint16_t t[9] = { 16, 24, 32, 40, 48, 64, 96, 128, 256 };
    return fsci > 8u ? 256u : t[fsci];
}

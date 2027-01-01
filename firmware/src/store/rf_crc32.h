// SPDX-License-Identifier: MIT
/* CRC-32 (IEEE 802.3: reflected polynomial 0xEDB88320, init and xorout 0xFFFFFFFF), the checksum of
 * the settings record (docs/m3-design.md §4.2: "IEEE reflected, init/xorout 0xFFFFFFFF"), the flash
 * journal / commit-log records (§4.1, §4.3) and anything FAT12 (§7.2) needs. Check value:
 * rf_crc32("123456789", 9) == 0xCBF43926.
 *
 * §4.2 declares rf_crc32 in rf_settings.h; it lives in its own pure module so that storage (M3-S2)
 * and FAT12 (M3-S5) share it without one including the other's header. rf_settings.h (M3-S2)
 * includes this header, so the §4.2 declaration is visible there unchanged (M3-P0, §15.1).
 *
 * Pure C, no SDK, no libc; a 16-entry nibble table (64 B, .rodata), two lookups per byte. Runs from
 * flash (not RF_RAMFUNC). */
#ifndef RF_CRC32_H
#define RF_CRC32_H

#include <stdint.h>

/* CRC-32 of p[0..n-1]. p may be NULL when n == 0. */
uint32_t rf_crc32(const uint8_t *p, uint32_t n);

/* Streaming form, zlib crc32() convention: start with crc = 0 (or a previous result) and feed the
 * data in pieces; rf_crc32_update(rf_crc32_update(0, a, na), b, nb) == rf_crc32(a||b). */
uint32_t rf_crc32_update(uint32_t crc, const uint8_t *p, uint32_t n);

#endif /* RF_CRC32_H */

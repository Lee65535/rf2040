// SPDX-License-Identifier: MIT
/* FeliCa reader / PCD command logic — see felica_cmd.h. Ported from FeLeeCa felica_reader.c (D11). */
#include "felica_cmd.h"
#include "felica_card.h"
#include "felica_mac.h"
#include <string.h>

int felica_cmd_build_poll(uint8_t sc_hi, uint8_t sc_lo, uint8_t request_code, uint8_t tsn, uint8_t *tx)
{
    tx[0] = 6;
    tx[1] = 0x00;        /* Polling */
    tx[2] = sc_hi;
    tx[3] = sc_lo;
    tx[4] = request_code;
    tx[5] = tsn > 15 ? 15 : tsn;   /* time slot: highest slot number */
    return 6;
}

/* LEN of a received frame, or -1 if it is truncated / shorter than min. */
static int rx_len(const uint8_t *rx, int rxlen, int min)
{
    if (!rx || rxlen < min || rx[0] < min || rx[0] > rxlen)
        return -1;
    return rx[0];
}

int felica_cmd_parse_poll(const uint8_t *rx, int rxlen, uint8_t idm[8], uint8_t pmm[8])
{
    int len = rx_len(rx, rxlen, 18);
    if (len < 0 || rx[1] != 0x01)
        return -1;
    memcpy(idm, rx + 2, 8);
    memcpy(pmm, rx + 10, 8);
    return 0;
}

static int build_block_list(uint8_t *p, const uint8_t *block_nums, int n)
{
    int j = 0;
    for (int i = 0; i < n; i++) {
        p[j++] = 0x80;              /* 2-byte element, service index 0 */
        p[j++] = block_nums[i];
    }
    return j;
}

int felica_cmd_build_read(const uint8_t idm[8], uint16_t service,
                             const uint8_t *block_nums, int n, uint8_t *tx)
{
    if (n < 1 || n > FELICA_CMD_MAX_BLOCKS)
        return -1;
    int i = 1;
    tx[i++] = 0x06;                 /* Read Without Encryption */
    memcpy(tx + i, idm, 8); i += 8;
    tx[i++] = 1;                    /* one service */
    tx[i++] = (uint8_t)(service & 0xff);
    tx[i++] = (uint8_t)(service >> 8);
    tx[i++] = (uint8_t)n;           /* block count */
    i += build_block_list(tx + i, block_nums, n);
    tx[0] = (uint8_t)i;
    return i;
}

int felica_cmd_parse_read(const uint8_t *rx, int rxlen, int n, uint8_t *out, uint8_t *sf1, uint8_t *sf2)
{
    int len = rx_len(rx, rxlen, 12);
    if (len < 0 || rx[1] != 0x07)
        return -1;
    if (sf1) *sf1 = rx[10];
    if (sf2) *sf2 = rx[11];
    if (rx[10] != 0x00)
        return 0;                   /* status error: no block data */
    if (n < 1 || len < 13 + 16 * n || rx[12] != (uint8_t)n)
        return -1;
    if (out)
        memcpy(out, rx + 13, 16 * n);
    return 0;
}

int felica_cmd_build_write(const uint8_t idm[8], uint16_t service, uint8_t block_num,
                              const uint8_t data[16], uint8_t *tx)
{
    int i = 1;
    tx[i++] = 0x08;                 /* Write Without Encryption */
    memcpy(tx + i, idm, 8); i += 8;
    tx[i++] = 1;                    /* one service */
    tx[i++] = (uint8_t)(service & 0xff);
    tx[i++] = (uint8_t)(service >> 8);
    tx[i++] = 1;                    /* one block */
    tx[i++] = 0x80;
    tx[i++] = block_num;
    memcpy(tx + i, data, 16); i += 16;
    tx[0] = (uint8_t)i;
    return i;
}

int felica_cmd_parse_write(const uint8_t *rx, int rxlen, uint8_t *sf1, uint8_t *sf2)
{
    int len = rx_len(rx, rxlen, 12);
    if (len < 0 || rx[1] != 0x09)
        return -1;
    if (sf1) *sf1 = rx[10];
    if (sf2) *sf2 = rx[11];
    return 0;
}

/* ---- discovery ---- */

int felica_cmd_build_rsc(const uint8_t idm[8], uint8_t *tx)
{
    tx[0] = 10;
    tx[1] = 0x0C;                   /* Request System Code */
    memcpy(tx + 2, idm, 8);
    return 10;
}

int felica_cmd_parse_rsc(const uint8_t *rx, int rxlen, uint8_t *codes, int max)
{
    int len = rx_len(rx, rxlen, 11);
    if (len < 0 || rx[1] != 0x0D || len < 11 + 2 * rx[10])
        return -1;
    int n = rx[10] < max ? rx[10] : max;
    memcpy(codes, rx + 11, (size_t)(2 * n));
    return n;
}

int felica_cmd_build_ssc(const uint8_t idm[8], uint16_t index, uint8_t *tx)
{
    tx[0] = 12;
    tx[1] = 0x0A;                   /* Search Service Code */
    memcpy(tx + 2, idm, 8);
    tx[10] = (uint8_t)(index & 0xff);
    tx[11] = (uint8_t)(index >> 8);
    return 12;
}

int felica_cmd_parse_ssc(const uint8_t *rx, int rxlen, uint16_t *code, uint16_t *end)
{
    int len = rx_len(rx, rxlen, 12);
    if (len < 0 || rx[1] != 0x0B || (len != 12 && len != 14))
        return -1;
    *code = (uint16_t)(rx[10] | rx[11] << 8);
    if (len == 14) {
        *end = (uint16_t)(rx[12] | rx[13] << 8);
        return FELICA_SSC_AREA;
    }
    return *code == 0xFFFF ? FELICA_SSC_END : FELICA_SSC_SERVICE;
}

int felica_cmd_poll_sc(const uint8_t *rx, int rxlen, uint8_t sc[2])
{
    int len = rx_len(rx, rxlen, 20);
    if (len < 0 || rx[1] != 0x01)
        return -1;
    sc[0] = rx[18];
    sc[1] = rx[19];
    return 0;
}

/* ---- the Lite-S MAC of a read ---- */

_Static_assert(FELICA_CMD_MAC_BLOCKS == FELICA_MAC_BLOCKS_MAX, "a read with MAC names at most the blocks a Lite-S takes");

/* Zeroes n bytes in a way the compiler keeps (the session key and the MAC worked out). */
static void wipe(void *p, size_t n)
{
    volatile uint8_t *v = p;
    while (n--)
        *v++ = 0;
}

__attribute__((noinline)) bool felica_cmd_mac_check(const uint8_t ck[16], const uint8_t rc[16], const uint8_t *nums,
                                                       int n, const uint8_t *blocks)
{
    if (n < 2 || n > FELICA_CMD_MAC_BLOCKS || (nums[n - 1] != FELICA_BLK_MAC && nums[n - 1] != FELICA_BLK_MAC_A))
        return false;
    felica_session_t s;
    memset(&s, 0, sizeof(s));       /* ram NULL: the core runs from flash */
    felica_mac_session(&s, rc, ck);
    uint8_t hm[8];                  /* MAC_A's first input, then the MAC worked out (felica_mac() reads it before) */
    memset(hm, 0xFF, sizeof(hm));   /* each block number read, 00, FF after the last (felica_card.c mac_a_head()) */
    for (int i = 0; i < n; i++) {
        hm[2 * i] = nums[i];
        hm[2 * i + 1] = 0x00;
    }
    felica_mac(&s, nums[n - 1] == FELICA_BLK_MAC_A ? hm : NULL, blocks, 2 * (n - 1), false, hm);
    uint8_t diff = 0;
    for (int i = 0; i < 8; i++)
        diff |= (uint8_t)(hm[i] ^ blocks[16 * (n - 1) + i]);
    wipe(&s, sizeof(s));
    wipe(hm, sizeof(hm));
    return diff == 0;
}

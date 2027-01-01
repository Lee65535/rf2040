// SPDX-License-Identifier: MIT
/* Host tests for src/iso15693/iso15693_generic.[ch] (docs/m2c-iso15693-design.md §9.3): UID from the flash unique
 * ID with the SLIX type bits forced, geometry, T5T CC and empty NDEF TLV, defaults, the mem pointer kept, and the
 * card answering through iso15693_vicc (inventory, sysinfo, read of the CC, own-mfg custom -> 01). */
#include <stdio.h>
#include <string.h>

#include "iso15693_generic.h"

static int checks, fails;
#define CHECK(c) do { checks++; if (!(c)) { fails++; if (fails < 60) \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static void test_image(void)
{
    const uint8_t fid[8] = { 0xE6, 0x61, 0x38, 0x97, 0x5B, 0x29, 0x3A, 0x2F };
    uint8_t mem[ISO15693_GENERIC_MEM + 4];
    memset(mem, 0xCC, sizeof mem);
    iso15693_card_t c;
    memset(&c, 0x5A, sizeof c);
    iso15693_generic_card(&c, mem, fid);
    /* air order: fid[3..6], then fid[7] with bits 4..3 = 10b, 01, 04, E0 */
    const uint8_t uid[8] = { 0x97, 0x5B, 0x29, 0x3A, (uint8_t)((0x2F & 0xE7) | 0x10), 0x01, 0x04, 0xE0 };
    CHECK(!memcmp(c.uid, uid, 8));
    CHECK(c.uid[4] == 0x37);
    CHECK(((c.uid[4] >> 3) & 3u) == 2u);   /* UID bits 37..36 (1-indexed) = 10b: SLIX */
    CHECK(c.nblocks == 28 && c.bsize == 4 && c.ic_ref == 0x01 && c.dsfid == 0 && c.afi == 0);
    CHECK(!c.afi_locked && !c.dsfid_locked && c.on_custom == NULL && c.ctx == NULL);
    for (unsigned i = 0; i < sizeof c.lock; i++) CHECK(c.lock[i] == 0);
    CHECK(c.mem == mem);
    const uint8_t cc[8] = { 0xE1, 0x40, 0x0D, 0x01, 0x03, 0x00, 0xFE, 0x00 };
    CHECK(!memcmp(mem, cc, 8));
    CHECK(mem[2] == (ISO15693_GENERIC_MEM - 4u) / 8u);   /* MLEN = floor(T5T_Area without the CC / 8) = 13 */
    for (unsigned i = 8; i < ISO15693_GENERIC_MEM; i++) CHECK(mem[i] == 0);
    CHECK(mem[ISO15693_GENERIC_MEM] == 0xCC);   /* no write past 112 bytes */
    /* type bits forced for every fid[7] */
    for (int b = 0; b < 256; b++) {
        uint8_t f[8] = { 0 };
        f[7] = (uint8_t)b;
        iso15693_generic_card(&c, mem, f);
        CHECK(((c.uid[4] >> 3) & 3u) == 2u && (c.uid[4] & 0xE7u) == ((unsigned)b & 0xE7u));
        CHECK(c.uid[5] == 0x01 && c.uid[6] == 0x04 && c.uid[7] == 0xE0);
    }
    /* re-initialisation resets a used image */
    mem[50] = 0x77;
    c.lock[0] = 1;
    c.afi = 9;
    iso15693_generic_card(&c, mem, fid);
    CHECK(mem[50] == 0 && c.lock[0] == 0 && c.afi == 0);
}

static void test_answers(void)
{
    const uint8_t fid[8] = { 0, 0, 0, 0x78, 0x56, 0x34, 0x12, 0x48 };
    uint8_t mem[ISO15693_GENERIC_MEM];
    iso15693_card_t c;
    iso15693_generic_card(&c, mem, fid);
    /* 0x48 & 0xE7 | 0x10 = 0x50: the §3.2 UID E004015012345678 */
    const uint8_t uid[8] = { 0x78, 0x56, 0x34, 0x12, 0x50, 0x01, 0x04, 0xE0 };
    CHECK(!memcmp(c.uid, uid, 8));
    iso15693_vicc_t v;
    CHECK(iso15693_card_ok(&c) && iso15693_vicc_init(&v, &c));
    iso15693_ans_t a;
    uint8_t b[16];
    size_t n = iso15693_build_inventory(b, ISO15693_VCD_FLAGS_BASE, true, false, 0, 0, NULL);
    iso15693_vicc_prepare(&v, b, (uint32_t)n, &a);
    iso15693_vicc_commit(&v, b, (uint32_t)n, &a, true);
    CHECK(a.kind == ISO15693_ANS_NOW && a.len == 10 && a.buf[1] == 0 && !memcmp(a.buf + 2, uid, 8));
    iso14b_crc_append(a.buf, a.len);
    CHECK(a.buf[10] == 0xAF && a.buf[11] == 0x96);   /* §3.2 inventory answer vector */
    n = iso15693_build_req(b, sizeof b, ISO15693_VCD_FLAGS_BASE, ISO15693_CMD_SYSINFO, uid, NULL, 0);
    iso15693_vicc_prepare(&v, b, (uint32_t)n, &a);
    iso15693_vicc_commit(&v, b, (uint32_t)n, &a, true);
    const uint8_t si[15] = { 0x00, 0x0F, 0x78, 0x56, 0x34, 0x12, 0x50, 0x01, 0x04, 0xE0, 0x00, 0x00, 0x1B, 0x03, 0x01 };
    CHECK(a.kind == ISO15693_ANS_NOW && a.len == 15 && !memcmp(a.buf, si, 15));
    iso14b_crc_append(a.buf, a.len);
    CHECK(a.buf[15] == 0x2C && a.buf[16] == 0xE2);   /* §3.2 sysinfo vector */
    const uint8_t p[2] = { 0x00, 0x01 };
    n = iso15693_build_req(b, sizeof b, ISO15693_VCD_FLAGS_BASE, ISO15693_CMD_READN, NULL, p, 2);
    iso15693_vicc_prepare(&v, b, (uint32_t)n, &a);
    const uint8_t rd[9] = { 0x00, 0xE1, 0x40, 0x0D, 0x01, 0x03, 0x00, 0xFE, 0x00 };
    CHECK(a.kind == ISO15693_ANS_NOW && a.len == 9 && !memcmp(a.buf, rd, 9));
    iso15693_vicc_commit(&v, b, (uint32_t)n, &a, true);
    /* block 27 is the last; 28 is not available (phone write-to-full stops at 27) */
    const uint8_t w27[5] = { 27, 1, 2, 3, 4 }, w28[5] = { 28, 1, 2, 3, 4 };
    n = iso15693_build_req(b, sizeof b, ISO15693_VCD_FLAGS_BASE, ISO15693_CMD_WRITE1, NULL, w27, 5);
    iso15693_vicc_prepare(&v, b, (uint32_t)n, &a);
    iso15693_vicc_commit(&v, b, (uint32_t)n, &a, true);
    CHECK(a.kind == ISO15693_ANS_NOW && a.len == 1 && a.buf[0] == 0 && !memcmp(mem + 108, w27 + 1, 4));
    n = iso15693_build_req(b, sizeof b, ISO15693_VCD_FLAGS_BASE, ISO15693_CMD_WRITE1, NULL, w28, 5);
    iso15693_vicc_prepare(&v, b, (uint32_t)n, &a);
    iso15693_vicc_commit(&v, b, (uint32_t)n, &a, true);
    CHECK(a.kind == ISO15693_ANS_NOW && a.len == 2 && a.buf[0] == 1 && a.buf[1] == ISO15693_ERR_BLK_NA);
    /* own-mfg (04) custom command: no hook -> error 01 */
    const uint8_t cp[2] = { 0x04, 0x00 };
    n = iso15693_build_req(b, sizeof b, ISO15693_VCD_FLAGS_BASE, 0xB2, NULL, cp, 2);
    iso15693_vicc_prepare(&v, b, (uint32_t)n, &a);
    CHECK(a.kind == ISO15693_ANS_NOW && a.len == 2 && a.buf[0] == 1 && a.buf[1] == ISO15693_ERR_NOT_SUPP);
}

int main(void)
{
    test_image();
    test_answers();
    printf("test_iso15693_generic: %d checks, %d failures\n", checks, fails);
    return fails ? 1 : 0;
}

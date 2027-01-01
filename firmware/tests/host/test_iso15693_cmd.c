// SPDX-License-Identifier: MIT
/* Host tests for src/iso15693/iso15693_cmd.[ch] (docs/m2c-iso15693-design.md §9.1, §13 S2): builder byte equality
 * per command (block counts as count - 1), parser rejects, b5/b6 interpreted by b3, slot / mask vectors (8/7/6 and
 * slots straddling a byte) against a 64-bit model, build -> parse round trips, response parsers (inventory,
 * system information, error answers). */
#include <stdio.h>
#include <string.h>

#include "iso15693_cmd.h"

static int checks, fails;
#define CHECK(c) do { checks++; if (!(c)) { fails++; if (fails < 60) \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static const uint8_t UID[8] = { 0x78, 0x56, 0x34, 0x12, 0x50, 0x01, 0x04, 0xE0 };   /* E004015012345678 */

static int hexb(const char *s, uint8_t *o)
{
    int n = 0;
    while (*s) {
        if (*s == ' ') { s++; continue; }
        unsigned v;
        if (sscanf(s, "%2x", &v) != 1) break;
        o[n++] = (uint8_t)v;
        s += 2;
    }
    return n;
}

static bool eqhex(const uint8_t *b, size_t n, const char *hex)
{
    uint8_t w[80];
    const int m = hexb(hex, w);
    return (size_t)m == n && memcmp(b, w, n) == 0;
}

static uint64_t u64(const uint8_t u[8])
{
    uint64_t x = 0;
    for (int i = 7; i >= 0; i--) x = (x << 8) | u[i];
    return x;
}

static uint32_t rnd(uint32_t *x) { *x ^= *x << 13; *x ^= *x >> 17; *x ^= *x << 5; return *x; }

static void test_builders(void)
{
    uint8_t b[80];
    size_t n;
    n = iso15693_build_inventory(b, ISO15693_VCD_FLAGS_BASE, true, false, 0, 0, NULL);
    CHECK(eqhex(b, n, "26 01 00"));
    n = iso15693_build_inventory(b, ISO15693_VCD_FLAGS_BASE, false, false, 0, 0, NULL);
    CHECK(eqhex(b, n, "06 01 00"));
    n = iso15693_build_inventory(b, ISO15693_VCD_FLAGS_BASE, false, true, 0x00, 0, NULL);
    CHECK(eqhex(b, n, "16 01 00 00"));
    const uint8_t m4[1] = { 0xF8 }, m8[1] = { 0x78 }, m12[2] = { 0x78, 0xF6 };
    n = iso15693_build_inventory(b, ISO15693_VCD_FLAGS_BASE, false, false, 0, 4, m4);
    CHECK(eqhex(b, n, "06 01 04 08"));                 /* pad bits cleared */
    n = iso15693_build_inventory(b, ISO15693_VCD_FLAGS_BASE, false, false, 0, 8, m8);
    CHECK(eqhex(b, n, "06 01 08 78"));
    n = iso15693_build_inventory(b, ISO15693_VCD_FLAGS_BASE, false, true, 0x35, 12, m12);
    CHECK(eqhex(b, n, "16 01 35 0C 78 06"));
    const uint8_t m64[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };
    n = iso15693_build_inventory(b, ISO15693_VCD_FLAGS_BASE, true, true, 0x10, 64, m64);
    CHECK(eqhex(b, n, "36 01 10 40 01 02 03 04 05 06 07 08") && n == ISO15693_INV_REQ_MAX);
    CHECK(iso15693_build_inventory(b, ISO15693_VCD_FLAGS_BASE, false, false, 0, 61, m64) == 0);
    CHECK(iso15693_build_inventory(b, ISO15693_VCD_FLAGS_BASE, false, false, 0, 60, m64) == 11);
    CHECK(iso15693_build_inventory(b, ISO15693_VCD_FLAGS_BASE, true, false, 0, 65, m64) == 0);
    CHECK(iso15693_build_inventory(b, ISO15693_VCD_FLAGS_BASE, true, false, 0, 4, NULL) == 0);
    CHECK(iso15693_build_inventory(NULL, ISO15693_VCD_FLAGS_BASE, true, false, 0, 0, NULL) == 0);

    n = iso15693_build_req(b, sizeof b, 0x02, ISO15693_CMD_SYSINFO, NULL, NULL, 0);
    CHECK(eqhex(b, n, "02 2B"));
    n = iso15693_build_req(b, sizeof b, 0x02, ISO15693_CMD_SYSINFO, UID, NULL, 0);
    CHECK(eqhex(b, n, "22 2B 78 56 34 12 50 01 04 E0"));
    n = iso15693_build_req(b, sizeof b, 0x22, ISO15693_CMD_SYSINFO, NULL, NULL, 0);   /* Address follows uid */
    CHECK(eqhex(b, n, "02 2B"));
    const uint8_t p20[1] = { 0x00 }, p23[2] = { 0x00, 0x03 }, p21[5] = { 0x05, 0x11, 0x22, 0x33, 0x44 };
    n = iso15693_build_req(b, sizeof b, 0x02, ISO15693_CMD_READ1, NULL, p20, 1);
    CHECK(eqhex(b, n, "02 20 00"));
    n = iso15693_build_req(b, sizeof b, 0x02, ISO15693_CMD_READN, NULL, p23, 2);   /* read 4 blocks from 0 */
    CHECK(eqhex(b, n, "02 23 00 03"));
    n = iso15693_build_req(b, sizeof b, 0x02, ISO15693_CMD_STAY_QUIET, UID, NULL, 0);
    CHECK(eqhex(b, n, "22 02 78 56 34 12 50 01 04 E0"));
    n = iso15693_build_req(b, sizeof b, 0x02, ISO15693_CMD_SELECT, UID, NULL, 0);
    CHECK(eqhex(b, n, "22 25 78 56 34 12 50 01 04 E0"));
    n = iso15693_build_req(b, sizeof b, 0x42, ISO15693_CMD_WRITE1, NULL, p21, 5);
    CHECK(eqhex(b, n, "42 21 05 11 22 33 44"));
    n = iso15693_build_req(b, sizeof b, 0x42, ISO15693_CMD_WRITE1, UID, p21, 5);
    CHECK(eqhex(b, n, "62 21 78 56 34 12 50 01 04 E0 05 11 22 33 44"));
    /* custom: the mfg code (par[0]) precedes the UID */
    const uint8_t pc[3] = { 0x04, 0xAA, 0xBB };
    n = iso15693_build_req(b, sizeof b, 0x02, 0xA2, UID, pc, 3);
    CHECK(eqhex(b, n, "22 A2 04 78 56 34 12 50 01 04 E0 AA BB"));
    n = iso15693_build_req(b, sizeof b, 0x02, 0xA2, NULL, pc, 3);
    CHECK(eqhex(b, n, "02 A2 04 AA BB"));
    /* max */
    CHECK(iso15693_build_req(b, 9, 0x02, ISO15693_CMD_SYSINFO, UID, NULL, 0) == 0);
    CHECK(iso15693_build_req(b, 10, 0x02, ISO15693_CMD_SYSINFO, UID, NULL, 0) == 10);
    CHECK(iso15693_build_req(b, 6, 0x42, ISO15693_CMD_WRITE1, NULL, p21, 5) == 0);
    CHECK(iso15693_build_req(b, 7, 0x42, ISO15693_CMD_WRITE1, NULL, p21, 5) == 7);
    CHECK(iso15693_build_req(b, 10, 0x02, ISO15693_CMD_READ1, NULL, NULL, 1) == 0);
    CHECK(iso15693_build_req(b, (size_t)-1, 0x02, ISO15693_CMD_READ1, NULL, p21, (size_t)-1) == 0);
}

static void test_parse_basic(void)
{
    iso15693_req_t r;
    uint8_t b[80];
    int n;
    n = hexb("26 01 00", b);
    CHECK(iso15693_parse_req(b, (uint32_t)n, &r));
    CHECK(r.inventory && r.nslots == 1 && !r.afi_present && r.mask_len == 0 && r.par_len == 0 && r.cmd == 1);
    CHECK(!r.addressed && !r.selected);
    n = hexb("06 01 00", b);
    CHECK(iso15693_parse_req(b, (uint32_t)n, &r) && r.nslots == 16);
    /* b5/b6 by b3: flags 0x36 = inventory + AFI + one slot; 0x32 = select + address (no inventory) */
    n = hexb("36 01 47 08 78", b);
    CHECK(iso15693_parse_req(b, (uint32_t)n, &r));
    CHECK(r.inventory && r.afi_present && r.afi == 0x47 && r.nslots == 1 && r.mask_len == 8 && r.mask[0] == 0x78);
    CHECK(!r.addressed && !r.selected);
    n = hexb("32 20 78 56 34 12 50 01 04 E0 07", b);
    CHECK(iso15693_parse_req(b, (uint32_t)n, &r));
    CHECK(!r.inventory && r.addressed && r.selected && !r.afi_present && r.nslots == 0);
    CHECK(!memcmp(r.uid, UID, 8) && r.par_len == 1 && r.par[0] == 0x07 && r.par == b + 10);
    n = hexb("12 20 07", b);   /* select flag only */
    CHECK(iso15693_parse_req(b, (uint32_t)n, &r) && r.selected && !r.addressed && r.par_len == 1);
    /* the parser keys on b3, never on the command: Inventory without b3 parses as a plain command */
    n = hexb("22 01 78 56 34 12 50 01 04 E0", b);
    CHECK(iso15693_parse_req(b, (uint32_t)n, &r) && !r.inventory && r.addressed && r.par_len == 0);
    /* and a read with b3 set parses as an inventory-flag request */
    n = hexb("06 20 00", b);
    CHECK(iso15693_parse_req(b, (uint32_t)n, &r) && r.inventory && r.cmd == 0x20 && r.mask_len == 0);
    /* custom + inventory flag (NXP Inventory Read style): cmd, mfg, [AFI], mask_len, mask, par */
    n = hexb("16 A0 04 33 04 05 00 03", b);
    CHECK(iso15693_parse_req(b, (uint32_t)n, &r));
    CHECK(r.inventory && r.mfg == 0x04 && r.afi_present && r.afi == 0x33 && r.mask_len == 4 && r.mask[0] == 0x05);
    CHECK(r.par_len == 2 && r.par[0] == 0x00 && r.par[1] == 0x03);
    /* custom addressed: mfg before the UID */
    n = hexb("22 A2 04 78 56 34 12 50 01 04 E0 AA", b);
    CHECK(iso15693_parse_req(b, (uint32_t)n, &r) && r.mfg == 0x04 && !memcmp(r.uid, UID, 8) && r.par_len == 1);
    /* pad bits above mask_len cleared */
    n = hexb("06 01 05 FF", b);
    CHECK(iso15693_parse_req(b, (uint32_t)n, &r) && r.mask_len == 5 && r.mask[0] == 0x1F && r.mask[1] == 0);
    n = hexb("06 01 3C 01 02 03 04 05 06 07 FF", b);   /* 60 bits */
    CHECK(iso15693_parse_req(b, (uint32_t)n, &r) && r.mask_len == 60 && r.mask[7] == 0x0F);
    n = hexb("26 01 40 01 02 03 04 05 06 07 08", b);   /* 64 bits, one slot */
    CHECK(iso15693_parse_req(b, (uint32_t)n, &r) && r.mask_len == 64 && r.mask[7] == 0x08 && r.par_len == 0);
    /* option / RFU bits are carried in flags */
    n = hexb("C2 20 01", b);
    CHECK(iso15693_parse_req(b, (uint32_t)n, &r) && r.flags == 0xC2);
}

static void test_parse_rejects(void)
{
    iso15693_req_t r;
    uint8_t b[300] = { 0 };
    int n;
    CHECK(!iso15693_parse_req(b, 0, &r));
    b[0] = 0x02;
    CHECK(!iso15693_parse_req(b, 1, &r));
    CHECK(!iso15693_parse_req(NULL, 2, &r));
    n = hexb("06 01", b);                  /* inventory without mask_len */
    CHECK(!iso15693_parse_req(b, (uint32_t)n, &r));
    n = hexb("16 01 00", b);               /* AFI flag: AFI present, then no mask_len */
    CHECK(!iso15693_parse_req(b, (uint32_t)n, &r));
    n = hexb("06 01 3D 01 02 03 04 05 06 07 08", b);   /* 61 bits with 16 slots */
    CHECK(!iso15693_parse_req(b, (uint32_t)n, &r));
    n = hexb("26 01 41 01 02 03 04 05 06 07 08 09", b);   /* 65 bits with 1 slot */
    CHECK(!iso15693_parse_req(b, (uint32_t)n, &r));
    n = hexb("06 01 10 01", b);            /* 16 bits, 1 mask byte */
    CHECK(!iso15693_parse_req(b, (uint32_t)n, &r));
    n = hexb("06 01 09 01", b);            /* 9 bits, 1 mask byte */
    CHECK(!iso15693_parse_req(b, (uint32_t)n, &r));
    n = hexb("22 20 78 56 34 12 50 01 04", b);   /* Address with < 10 bytes */
    CHECK(!iso15693_parse_req(b, (uint32_t)n, &r));
    n = hexb("22 2B 78 56 34 12 50 01 04 E0", b);
    CHECK(iso15693_parse_req(b, (uint32_t)n, &r));
    CHECK(!iso15693_parse_req(b, (uint32_t)n - 1u, &r));
    n = hexb("02 A0", b);                  /* custom without mfg */
    CHECK(!iso15693_parse_req(b, (uint32_t)n, &r));
    n = hexb("06 A0", b);
    CHECK(!iso15693_parse_req(b, (uint32_t)n, &r));
    n = hexb("22 A2 04 78 56 34 12 50 01 04", b);   /* custom addressed, UID short */
    CHECK(!iso15693_parse_req(b, (uint32_t)n, &r));
    /* par_len is a uint8_t: 255 OK, 256 rejected */
    memset(b, 0, sizeof b);
    b[0] = 0x02; b[1] = 0x24;
    CHECK(iso15693_parse_req(b, 257, &r) && r.par_len == 255);
    CHECK(!iso15693_parse_req(b, 258, &r));
}

static void test_slot_mask(void)
{
    /* §9.1 vectors: UID E004015012345678 -> slot 8 (len 0), 7 (len 4, mask 0x08), 6 (len 8, mask 0x78) */
    CHECK(iso15693_inv_slot(UID, 0) == 8);
    CHECK(iso15693_inv_slot(UID, 4) == 7);
    CHECK(iso15693_inv_slot(UID, 8) == 6);
    const uint8_t m4 = 0x08, m8 = 0x78;
    CHECK(iso15693_mask_match(UID, &m4, 4) && iso15693_mask_match(UID, &m8, 8));
    const uint8_t m4b = 0x07;
    CHECK(!iso15693_mask_match(UID, &m4b, 4));
    CHECK(iso15693_mask_match(UID, NULL, 0));
    const uint8_t pad = 0xF8;              /* pad bits above mask_len ignored */
    CHECK(iso15693_mask_match(UID, &pad, 4) && iso15693_mask_match(UID, &pad, 3));
    CHECK(iso15693_inv_slot(UID, 61) == 0);
    CHECK(!iso15693_mask_match(UID, UID, 65));
    CHECK(iso15693_mask_match(UID, UID, 64));
    /* exhaustive against the 64-bit model: every mask_len (incl. straddling slots 5..7, 13..15, ...) */
    uint32_t x = 0xC0FFEEu;
    for (int it = 0; it < 3000; it++) {
        uint8_t u[8], m[8];
        for (int i = 0; i < 8; i++) { u[i] = (uint8_t)rnd(&x); m[i] = u[i]; }
        const uint64_t U = u64(u);
        for (unsigned L = 0; L <= 60; L++)
            CHECK(iso15693_inv_slot(u, (uint8_t)L) == (uint8_t)((U >> L) & 0xFu));
        const unsigned L = rnd(&x) % 65u;
        CHECK(iso15693_mask_match(u, m, (uint8_t)L));
        if (L) {
            const unsigned flip = rnd(&x) % L;              /* a bit inside the mask -> no match */
            m[flip >> 3] ^= (uint8_t)(1u << (flip & 7));
            CHECK(!iso15693_mask_match(u, m, (uint8_t)L));
            m[flip >> 3] ^= (uint8_t)(1u << (flip & 7));
        }
        if (L < 64) {
            const unsigned flip = L + rnd(&x) % (64u - L);  /* a bit outside -> still a match */
            m[flip >> 3] ^= (uint8_t)(1u << (flip & 7));
            CHECK(iso15693_mask_match(u, m, (uint8_t)L));
        }
    }
}

static void test_roundtrip(void)
{
    uint32_t x = 99;
    for (int it = 0; it < 4000; it++) {
        uint8_t b[80], mask[8], uid[8], par[40];
        iso15693_req_t r;
        const bool one = rnd(&x) & 1, afi_en = rnd(&x) & 1;
        const uint8_t afi = (uint8_t)rnd(&x);
        const uint8_t L = (uint8_t)(rnd(&x) % (one ? 65u : 61u));
        for (int i = 0; i < 8; i++) mask[i] = (uint8_t)rnd(&x);
        size_t n = iso15693_build_inventory(b, ISO15693_VCD_FLAGS_BASE, one, afi_en, afi, L, mask);
        CHECK(n == 3u + (afi_en ? 1u : 0u) + ((L + 7u) >> 3));
        CHECK(iso15693_parse_req(b, (uint32_t)n, &r));
        CHECK(r.inventory && r.nslots == (one ? 1 : 16) && r.afi_present == afi_en && (!afi_en || r.afi == afi));
        CHECK(r.mask_len == L && r.par_len == 0);
        for (int i = 0; i < 8; i++) uid[i] = mask[i];
        CHECK(iso15693_mask_match(uid, r.mask, L));
        /* plain commands */
        const uint8_t cmd = (uint8_t)(0x20 + rnd(&x) % 13u);
        const size_t pl = rnd(&x) % 34u;
        for (size_t i = 0; i < pl; i++) par[i] = (uint8_t)rnd(&x);
        const bool addr = rnd(&x) & 1;
        const uint8_t fl = (uint8_t)(0x02 | (rnd(&x) & 0x50u));
        n = iso15693_build_req(b, sizeof b, fl, cmd, addr ? uid : NULL, par, pl);
        CHECK(n == 2u + (addr ? 8u : 0u) + pl);
        CHECK(iso15693_parse_req(b, (uint32_t)n, &r));
        CHECK(!r.inventory && r.addressed == addr && r.cmd == cmd && r.par_len == pl && !memcmp(r.par, par, pl));
        CHECK(r.selected == ((fl & 0x10) != 0) && (r.flags & ISO15693_REQ_OPTION) == (fl & 0x40));
        CHECK(!addr || !memcmp(r.uid, uid, 8));
    }
}

static void test_responses(void)
{
    uint8_t b[40], u[8], dsfid = 0xEE;
    int n = hexb("00 2A 78 56 34 12 50 01 04 E0", b);
    CHECK(iso15693_parse_inventory_rsp(b, (size_t)n, &dsfid, u) && dsfid == 0x2A && !memcmp(u, UID, 8));
    CHECK(!iso15693_parse_inventory_rsp(b, 9, &dsfid, u));
    CHECK(!iso15693_parse_inventory_rsp(b, 11, &dsfid, u));
    b[0] = 0x01;
    CHECK(!iso15693_parse_inventory_rsp(b, 10, &dsfid, u));

    iso15693_sysinfo_t s;
    n = hexb("00 0F 78 56 34 12 50 01 04 E0 00 00 1B 03 01", b);
    CHECK(iso15693_parse_sysinfo(b, (size_t)n, &s));
    CHECK(s.has == 0x0F && s.nblocks == 28 && s.bsize == 4 && s.ic_ref == 0x01 && s.dsfid == 0 && s.afi == 0);
    CHECK(!memcmp(s.uid, UID, 8));
    CHECK(!iso15693_parse_sysinfo(b, (size_t)n - 1u, &s));
    CHECK(!iso15693_parse_sysinfo(b, (size_t)n + 1u, &s));
    n = hexb("00 04 78 56 34 12 50 01 04 E0 FF 1F", b);   /* memory size only: 256 blocks of 32 B */
    CHECK(iso15693_parse_sysinfo(b, (size_t)n, &s) && s.has == 0x04 && s.nblocks == 256 && s.bsize == 32);
    n = hexb("00 0B 78 56 34 12 50 01 04 E0 11 22 33", b);   /* DSFID, AFI, IC ref */
    CHECK(iso15693_parse_sysinfo(b, (size_t)n, &s) && s.dsfid == 0x11 && s.afi == 0x22 && s.ic_ref == 0x33 &&
          s.nblocks == 0);
    n = hexb("00 00 78 56 34 12 50 01 04 E0", b);
    CHECK(iso15693_parse_sysinfo(b, (size_t)n, &s) && s.has == 0);
    n = hexb("00 E4 78 56 34 12 50 01 04 E0 1B 63", b);   /* high info bits ignored, bsize field 5 bits */
    CHECK(iso15693_parse_sysinfo(b, (size_t)n, &s) && s.has == 0x04 && s.nblocks == 28 && s.bsize == 4);
    n = hexb("01 0F", b);
    CHECK(!iso15693_parse_sysinfo(b, (size_t)n, &s));

    n = hexb("00", b);
    CHECK(iso15693_rsp_error(b, (size_t)n) == 0);
    n = hexb("00 11 22", b);
    CHECK(iso15693_rsp_error(b, (size_t)n) == 0);
    n = hexb("01 0F", b);
    CHECK(iso15693_rsp_error(b, (size_t)n) == 0x0F);
    n = hexb("01 12", b);
    CHECK(iso15693_rsp_error(b, (size_t)n) == 0x12);
    n = hexb("01", b);
    CHECK(iso15693_rsp_error(b, (size_t)n) == -1);
    n = hexb("01 10 00", b);
    CHECK(iso15693_rsp_error(b, (size_t)n) == -1);
    n = hexb("01 00", b);
    CHECK(iso15693_rsp_error(b, (size_t)n) == -1);
    CHECK(iso15693_rsp_error(b, 0) == -1);
}

int main(void)
{
    test_builders();
    test_parse_basic();
    test_parse_rejects();
    test_slot_mask();
    test_roundtrip();
    test_responses();
    printf("test_iso15693_cmd: %d checks, %d failures\n", checks, fails);
    return fails ? 1 : 0;
}

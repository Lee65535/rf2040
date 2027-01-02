// SPDX-License-Identifier: MIT
/* Host test of the two-copy settings codec (docs/m3-design.md §4.2, §12.1 test_settings;
 * src/store/rf_settings.[ch]) over the in-memory NOR model (nor_model.h):
 *  - rf_crc32("123456789") = 0xCBF43926; sizeof 32, offsetof(crc32) 28; codec == packed layout;
 *  - defaults; every single-byte corruption of a sealed record is invalid; version / len checks;
 *  - pick with torn / invalid / equal / wrapped seqs; save target alternates A, B, A, ...;
 *  - torn copies: a power cut at every byte of the record (and inside the erase) leaves either the
 *    previous record or the new one winning, never the defaults (once something was saved);
 *  - seq wrap through real saves; stale foreign data in both copies -> defaults, first save -> A seq 1;
 *  - a verify failure is reported (RF_FL_VERIFY);
 *  - M3-S2 backend contract: a read-only device (writers NULL: core1's SettingsCtl 2 view) loads like the
 *    full one and refuses a save with RF_FL_NOT_READY (no NULL call); the host's shadow edit (SettingsCtl
 *    1: junk magic / crc / seq in the 32 B shadow) is re-sealed with seq = winner + 1 and the sealed
 *    record handed back (*saved) is exactly what the next load returns; a failed write (lockout) leaves
 *    the previous winner and *saved untouched.
 * Pure: links src/store/rf_settings.c, rf_flash_log.c, rf_crc32.c (run.sh M3_PURE). */
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "nor_model.h"
#include "rf_settings.h"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 60) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

static rf_settings_t mk(uint32_t seq, uint8_t led)
{
    rf_settings_t s;
    rf_settings_defaults(&s);
    s.seq = seq;
    s.led_level = led;
    rf_settings_seal(&s);
    return s;
}

static void test_layout(void)
{
    CHECK(rf_crc32((const uint8_t *)"123456789", 9) == 0xCBF43926u, "crc check value");
    CHECK(sizeof(rf_settings_t) == 32u, "sizeof %zu", sizeof(rf_settings_t));
    CHECK(offsetof(rf_settings_t, crc32) == 28u, "offsetof crc32");
    CHECK(offsetof(rf_settings_t, seq) == 8u && offsetof(rf_settings_t, boot_mode) == 16u &&
          offsetof(rf_settings_t, usb_flags) == 24u, "field offsets");

    rf_settings_t s;
    rf_settings_defaults(&s);
    CHECK(rf_settings_valid(&s), "defaults valid");
    CHECK(s.magic == RF_SET_MAGIC && s.version == 1 && s.len == 32 && s.seq == 0, "defaults header");
    CHECK(s.transport == 0 && s.uart_baud == 0 && s.diag == 0 && s.led_level == 255 && s.boot_mode == 0 &&
          s.boot_rfconfig == 0 && s.boot_tag_addr == 0, "defaults fields");
    CHECK(rf_settings_usb_msc_on(&s) && s.usb_flags == 0, "defaults: USB MSC on");
    uint8_t raw[32];
    memcpy(raw, &s, 4);
    CHECK(memcmp(raw, "RFS1", 4) == 0, "magic is \"RFS1\" on flash");

    /* codec == the packed in-memory layout (LE host), round trip */
    s.seq = 0x11223344u; s.transport = 2; s.uart_baud = 1; s.diag = 2; s.led_level = 0x40;
    s.boot_mode = 0x0204; s.boot_rfconfig = 0x0101; s.boot_tag_addr = 0x3000;
    rf_settings_seal(&s);
    rf_settings_encode(&s, raw);
    CHECK(memcmp(raw, &s, 32) == 0, "encode == layout");
    rf_settings_t d;
    rf_settings_decode(raw, &d);
    CHECK(memcmp(&d, &s, 32) == 0 && rf_settings_valid(&d), "decode round trip");
    CHECK(s.crc32 == rf_crc32(raw, 28), "crc over [0, 28)");

    /* every single-byte change of a sealed record is detected */
    for (int i = 0; i < 32; i++) {
        for (int b = 0; b < 8; b++) {
            uint8_t m[32];
            memcpy(m, raw, 32);
            m[i] ^= (uint8_t)(1u << b);
            rf_settings_decode(m, &d);
            CHECK(!rf_settings_valid(&d), "byte %d bit %d flip still valid", i, b);
        }
    }
    /* version / len with a correct CRC are still rejected */
    d = s; d.version = 2; d.crc32 = rf_crc32((const uint8_t *)&d, 28);
    CHECK(!rf_settings_valid(&d), "version 2");
    d = s; d.len = 33; d.crc32 = rf_crc32((const uint8_t *)&d, 28);
    CHECK(!rf_settings_valid(&d), "len 33");
    d = s;
    d.led_mode = 4;
    d.led_speed = 0;
    d.led_rgb[0] = 18;
    d.led_rgb[1] = 52;
    d.led_rgb[2] = 86;
    rf_settings_set_usb_msc(&d, false);
    rf_settings_seal(&d);
    rf_settings_encode(&d, raw);
    CHECK(!memcmp(raw + 22, "\x04\x00\x01\x12\x34\x56", 6), "RGB and MSC wire layout");
    rf_settings_decode(raw, &s);
    CHECK(!memcmp(&s, &d, sizeof s) && rf_settings_valid(&s), "RGB round trip");
    CHECK(!rf_settings_valid(NULL), "NULL invalid");
    /* USB MSC flag: usb_flags bit 0 (off); old records (0) mean on; seal normalizes the reserved bits */
    s = mk(5, 255);
    CHECK(rf_settings_usb_msc_on(&s), "MSC on in a fresh record");
    rf_settings_set_usb_msc(&s, false);
    s.usb_flags |= 0xFEu;
    rf_settings_seal(&s);
    CHECK(!rf_settings_usb_msc_on(&s) && s.usb_flags == RF_SET_USB_MSC_OFF &&
          s.led_mode == 0 && s.led_speed == 0 && !memcmp(s.led_rgb, "\0\0\0", 3) && rf_settings_valid(&s),
          "seal keeps the MSC off flag and clears the reserved bits");
    rf_settings_encode(&s, raw);
    rf_settings_decode(raw, &d);
    CHECK(!rf_settings_usb_msc_on(&d) && rf_settings_valid(&d), "MSC off round trip");
    rf_settings_set_usb_msc(&s, true);
    rf_settings_seal(&s);
    CHECK(rf_settings_usb_msc_on(&s) && s.usb_flags == 0u && rf_settings_valid(&s), "MSC on cleared");
    memset(raw, 0xFF, 32);
    rf_settings_decode(raw, &d);
    CHECK(!rf_settings_valid(&d), "erased copy invalid");
}

static void test_pick(void)
{
    rf_settings_t a = mk(5, 1), b = mk(6, 2), bad = mk(9, 3);
    bad.crc32 ^= 1;
    CHECK(rf_settings_pick(&a, &b) == &b, "higher seq wins");
    CHECK(rf_settings_pick(&b, &a) == &b, "higher seq wins (swapped)");
    CHECK(rf_settings_pick(&a, &bad) == &a, "torn b -> a");
    CHECK(rf_settings_pick(&bad, &b) == &b, "torn a -> b");
    CHECK(rf_settings_pick(&bad, &bad) == NULL, "neither");
    CHECK(rf_settings_pick(NULL, &a) == &a && rf_settings_pick(&a, NULL) == &a, "NULL copy");
    CHECK(rf_settings_pick(NULL, NULL) == NULL, "NULL both");
    rf_settings_t e1 = mk(7, 1), e2 = mk(7, 2);
    CHECK(rf_settings_pick(&e1, &e2) == &e1, "equal seq -> A");
    /* wrap */
    rf_settings_t w1 = mk(0xFFFFFFFFu, 1), w2 = mk(0u, 2);
    CHECK(rf_settings_pick(&w1, &w2) == &w2 && rf_settings_pick(&w2, &w1) == &w2, "0 newer than FFFFFFFF");
    rf_settings_t x1 = mk(0x7FFFFFFFu, 1), x2 = mk(0x80000000u, 2);
    CHECK(rf_settings_pick(&x1, &x2) == &x2 && rf_settings_pick(&x2, &x1) == &x2, "80000000 newer than 7FFFFFFF");
    rf_settings_t y1 = mk(0xFFFFFFF0u, 1), y2 = mk(0x10u, 2);
    CHECK(rf_settings_pick(&y1, &y2) == &y2, "wrap distance 0x20");

    uint32_t seq = 0;
    CHECK(rf_settings_target(&a, &b, &seq) == RF_SET_COPY_A && seq == 7, "target: b wins -> write A seq 7");
    CHECK(rf_settings_target(&b, &a, &seq) == RF_SET_COPY_B && seq == 7, "target: a(=6) wins -> write B");
    CHECK(rf_settings_target(&bad, &bad, &seq) == RF_SET_COPY_A && seq == 1, "target: none -> A seq 1");
    CHECK(rf_settings_target(&a, &bad, &seq) == RF_SET_COPY_B && seq == 6, "target: torn B is overwritten");
    CHECK(rf_settings_target(&w1, &bad, &seq) == RF_SET_COPY_B && seq == 0, "target: seq wraps to 0");
}

static void test_saves(void)
{
    nor_reset();
    rf_settings_t cur, saved;
    CHECK(rf_settings_load_dev(&nor_dev, &cur) == RF_SET_COPY_NONE, "blank flash: none");
    CHECK(rf_settings_valid(&cur) && cur.seq == 0 && cur.led_level == 255, "blank flash: defaults");
    uint8_t expect_copy = RF_SET_COPY_A;
    for (uint32_t i = 1; i <= 50; i++) {
        rf_settings_t s = cur;
        s.led_level = (uint8_t)i;
        s.boot_mode = (uint16_t)(0x0200 + i);
        rf_settings_set_usb_msc(&s, (i & 1u) != 0u);
        uint32_t ops0 = nor.ops;
        CHECK(rf_settings_save_dev(&nor_dev, &s, &saved) == RF_FL_OK, "save %u", i);
        CHECK(nor.ops == ops0 + 1, "one flash op per save");
        CHECK(saved.seq == i, "seq %u", saved.seq);
        uint8_t c = rf_settings_load_dev(&nor_dev, &cur);
        CHECK(c == expect_copy, "save %u went to copy %u (expected %u)", i, c, expect_copy);
        CHECK(cur.seq == i && cur.led_level == (uint8_t)i && cur.boot_mode == 0x0200 + i, "load after save %u", i);
        CHECK(rf_settings_usb_msc_on(&cur) == ((i & 1u) != 0u), "MSC flag after save %u", i);
        /* the record at offset 0, then 0xFF to the end of the sector */
        const uint8_t *p = nor.mem + rf_settings_copy_off(c);
        int tail_ff = 1;
        for (uint32_t k = 32; k < RF_FLASH_SECTOR; k++) if (p[k] != 0xFF) tail_ff = 0;
        CHECK(tail_ff, "0xFF after the record");
        expect_copy = expect_copy == RF_SET_COPY_A ? RF_SET_COPY_B : RF_SET_COPY_A;
    }
    CHECK(nor.erase_count[RF_FLASH_SET_A_OFF / RF_FLASH_SECTOR] == 25 &&
          nor.erase_count[RF_FLASH_SET_B_OFF / RF_FLASH_SECTOR] == 25, "wear split over both copies");
}

/* Power cut while saving: every byte position of the record, mid-page, and inside the erase. */
static void test_torn(void)
{
    static const int32_t cuts[] = { 0, 1, 4, 8, 12, 16, 27, 28, 29, 31, 32, 33, 100, 256 };
    static const int32_t ecuts[] = { 0, 1, 16, 31, 32, 2048, 4095 };
    for (int have_prev = 0; have_prev < 3; have_prev++) {
        for (int mode = 0; mode < 2; mode++) {
            int n = mode ? (int)(sizeof ecuts / sizeof ecuts[0]) : (int)(sizeof cuts / sizeof cuts[0]);
            for (int k = 0; k < n; k++) {
                nor_reset();
                rf_settings_t prev, cur, s;
                rf_settings_load_dev(&nor_dev, &cur);
                /* have_prev 0: nothing saved; 1: one save (A); 2: two saves (A, B) */
                for (int j = 0; j < have_prev; j++) {
                    s = cur; s.led_level = (uint8_t)(10 + j);
                    CHECK(rf_settings_save_dev(&nor_dev, &s, NULL) == RF_FL_OK, "pre-save");
                    rf_settings_load_dev(&nor_dev, &cur);
                }
                prev = cur;
                s = cur; s.led_level = 0x77; s.diag = 2;
                nor.cut_op = nor.ops + 1;
                if (mode) { nor.cut_erase_bytes = ecuts[k]; } else { nor.cut_bytes = cuts[k]; }
                CHECK(rf_settings_save_dev(&nor_dev, &s, NULL) == RF_FL_LOCKOUT, "cut save reports the lockout");
                nor_reboot();
                uint8_t c = rf_settings_load_dev(&nor_dev, &cur);
                int new_complete = !mode && cuts[k] >= 32;
                if (new_complete) {
                    CHECK(cur.led_level == 0x77 && cur.diag == 2 && cur.seq == prev.seq + 1,
                          "prev %d cut %d: complete record wins", have_prev, cuts[k]);
                } else if (have_prev == 0) {
                    CHECK(c == RF_SET_COPY_NONE && cur.seq == 0 && cur.led_level == 255,
                          "prev 0 cut %d/%d: defaults", mode, k);
                } else {
                    CHECK(c != RF_SET_COPY_NONE && memcmp(&cur, &prev, 32) == 0,
                          "prev %d mode %d cut %d: previous record wins", have_prev, mode, k);
                }
                /* the next save after the reboot works and wins */
                s = cur; s.led_level = 0x55;
                CHECK(rf_settings_save_dev(&nor_dev, &s, NULL) == RF_FL_OK, "save after reboot");
                rf_settings_t after;
                rf_settings_load_dev(&nor_dev, &after);
                CHECK(after.led_level == 0x55 && after.seq == cur.seq + 1, "after reboot: new save wins");
            }
        }
    }
}

static void test_wrap_and_stale(void)
{
    /* seq wrap through real saves: copy A holds seq FFFFFFFE */
    nor_reset();
    rf_settings_t s = mk(0xFFFFFFFEu, 9), cur;
    uint8_t page[RF_FLASH_PAGE];
    memset(page, 0xFF, sizeof page);
    rf_settings_encode(&s, page);
    CHECK(nor_write_sector(0, RF_FLASH_SET_A_OFF, page, RF_FLASH_PAGE) == RF_FL_OK, "seed A");
    CHECK(rf_settings_load_dev(&nor_dev, &cur) == RF_SET_COPY_A && cur.seq == 0xFFFFFFFEu, "seed loads");
    s.led_level = 1;
    CHECK(rf_settings_save_dev(&nor_dev, &s, NULL) == RF_FL_OK, "save FFFFFFFF");
    CHECK(rf_settings_load_dev(&nor_dev, &cur) == RF_SET_COPY_B && cur.seq == 0xFFFFFFFFu, "B = FFFFFFFF");
    s.led_level = 2;
    CHECK(rf_settings_save_dev(&nor_dev, &s, NULL) == RF_FL_OK, "save 0");
    CHECK(rf_settings_load_dev(&nor_dev, &cur) == RF_SET_COPY_A && cur.seq == 0u && cur.led_level == 2, "A = 0 wins");
    s.led_level = 3;
    CHECK(rf_settings_save_dev(&nor_dev, &s, NULL) == RF_FL_OK, "save 1");
    CHECK(rf_settings_load_dev(&nor_dev, &cur) == RF_SET_COPY_B && cur.seq == 1u && cur.led_level == 3, "B = 1 wins");

    /* stale foreign data (S11 keeps tag slots 0 and 1 here, G-53) in both copies */
    nor_reset();
    for (uint32_t i = 0; i < 2u * RF_FLASH_SECTOR; i++) nor.mem[RF_FLASH_SET_A_OFF + i] = (uint8_t)nor_rand();
    memcpy(nor.mem + RF_FLASH_SET_A_OFF, "RFS1", 4);   /* even with our magic */
    CHECK(rf_settings_load_dev(&nor_dev, &cur) == RF_SET_COPY_NONE && cur.seq == 0, "stale -> defaults");
    s = cur; s.transport = 1;
    CHECK(rf_settings_save_dev(&nor_dev, &s, NULL) == RF_FL_OK, "first save over stale data");
    CHECK(rf_settings_load_dev(&nor_dev, &cur) == RF_SET_COPY_A && cur.seq == 1 && cur.transport == 1,
          "first save -> A seq 1");

    /* verify failure: a stuck bit inside the record */
    nor_reset();
    rf_settings_defaults(&s);
    nor.stuck_off = (int32_t)(RF_FLASH_SET_A_OFF + 13);   /* uart_baud 0 -> reads back 1 */
    CHECK(rf_settings_save_dev(&nor_dev, &s, NULL) == RF_FL_VERIFY, "verify failure reported");
    nor.stuck_off = -1;
    CHECK(rf_settings_load_dev(&nor_dev, &cur) == RF_SET_COPY_NONE, "bad copy is not picked");
}

/* M3-S2: the contract rf_settings_flash.c / rf_store.c (SETTINGS_SAVE) and rf_app_hooks.c (SettingsCtl 2)
 * rely on. */
static const uint8_t *ro_ptr(void *ctx, uint32_t off) { return nor_ptr(ctx, off); }
static const rf_fl_dev_t ro_dev = { ro_ptr, NULL, NULL, NULL };

static void test_s2_backend(void)
{
    nor_reset();
    rf_settings_t cur, ro, saved;
    CHECK(rf_settings_load_dev(&ro_dev, &ro) == RF_SET_COPY_NONE && rf_settings_valid(&ro) && ro.seq == 0,
          "read-only device: blank -> defaults");
    rf_settings_t s = mk(0, 7);
    CHECK(rf_settings_save_dev(&ro_dev, &s, &saved) == RF_FL_NOT_READY && nor.ops == 0,
          "read-only device: save refused, nothing written");
    CHECK(rf_settings_save_dev(&nor_dev, &s, NULL) == RF_FL_OK, "first save");
    /* the shadow round trip with host junk in the non-content fields */
    uint8_t shadow[RF_SET_REC_SIZE];
    rf_settings_load_dev(&nor_dev, &cur);
    rf_settings_encode(&cur, shadow);
    shadow[0] ^= 0x5Au;                                     /* magic */
    shadow[28] = shadow[29] = shadow[30] = shadow[31] = 0;  /* crc32 */
    rf_settings_t edit;
    rf_settings_decode(shadow, &edit);
    edit.seq = 777u;                                        /* the host cannot choose the seq */
    edit.led_level = 99u;
    edit.transport = RF_SET_TRANSPORT_I2C;
    memset(&saved, 0, sizeof saved);
    CHECK(rf_settings_save_dev(&nor_dev, &edit, &saved) == RF_FL_OK, "shadow edit saved");
    CHECK(rf_settings_valid(&saved) && saved.seq == 2u && saved.led_level == 99u &&
          saved.transport == RF_SET_TRANSPORT_I2C, "re-sealed: valid, seq = winner + 1 (%u)", saved.seq);
    CHECK(rf_settings_load_dev(&nor_dev, &cur) == RF_SET_COPY_B && memcmp(&cur, &saved, sizeof cur) == 0,
          "*saved is exactly the next load");
    CHECK(rf_settings_load_dev(&ro_dev, &ro) == RF_SET_COPY_B && memcmp(&ro, &cur, sizeof cur) == 0,
          "read-only device loads the same winner");
    /* a failed write: previous winner kept, *saved untouched */
    nor.dead = 1;                                           /* every write op: RF_FL_LOCKOUT */
    rf_settings_t keep = saved;
    edit.led_level = 1u;
    CHECK(rf_settings_save_dev(&nor_dev, &edit, &saved) == RF_FL_LOCKOUT, "lockout reported");
    CHECK(memcmp(&saved, &keep, sizeof saved) == 0, "*saved untouched on failure");
    nor_reboot();
    CHECK(rf_settings_load_dev(&nor_dev, &cur) == RF_SET_COPY_B && cur.seq == 2u && cur.led_level == 99u,
          "previous winner kept after a failed save");
}

int main(void)
{
    test_layout();
    test_pick();
    test_saves();
    test_torn();
    test_wrap_and_stale();
    test_s2_backend();
    printf("test_settings: %d checks, %d failures\n", g_checks, g_fail);
    return g_fail ? EXIT_FAILURE : EXIT_SUCCESS;
}

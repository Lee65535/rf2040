// SPDX-License-Identifier: MIT
/* Cross-module host test of the M3 pure modules after the integration of the slices (docs/m3-design.md
 * §15.6). Each slice tested its module against fakes of the others; this test links the REAL modules
 * (run.sh M3_PURE) and checks the seams that no slice test covers:
 *  - settings shadow (regmap, M3-S3) <-> settings record codec + flash device (store, M3-S2): the
 *    32-byte shadow at 0x2000 is an rf_settings_t; SettingsCtl 1 posts the shadow on the flash lane and
 *    rf_settings_save_dev (re-sealing, so a host-edited shadow with a stale CRC still saves) writes it;
 *    SettingsCtl 2 reloads the active record, 3 the defaults; a power cut mid-save keeps the old record;
 *  - sniff fetch (regmap 0x0100 with byte 0 = 0x00 during a sniff session) <-> record ring (sniff,
 *    M3-S6): core0's rf_sniff_rec_get fills the lent 256-byte data port; whole records, a 296-byte
 *    record delivered cut (never a stalled ring), RxLen = bytes, host parses with rf_sniff_rec_parse.
 * The PN532 <-> regmap tunnel seam is in test_pn532_cmd.c (test_tunnel, test_i2c_tunnel).
 * Pure: host gcc, ASan/UBSan (run.sh M3_CFLAGS); the core0 side is modelled inline. */
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "regmap.h"
#include "nfcstatus.h"
#include "rf_settings.h"
#include "sniff_rec.h"
#include "sniff14a.h"   /* rf_sniff_mode_built */
#include "m3_fake_status.h"
#include "nor_model.h"

_Static_assert(RM_SET_LEN == RF_SET_REC_SIZE, "regmap settings shadow = one rf_settings_t record");
_Static_assert(sizeof(rf_settings_t) == RM_SET_LEN, "rf_settings_t is the shadow layout");
_Static_assert(RM_A_SETCTL == RM_A_SET + RM_SET_LEN, "SettingsCtl right after the shadow");

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 80) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

/* ================================================================ regmap + backend */
static rm_t M;
static uint8_t g_win[RM_WINDOW_LEN];
static struct {
    rf_req_t rq[64]; rf_lane_t lane[64]; int n;
    uint16_t seq;
    int nlocal; uint16_t lst, lrx;
} B;
static bool be_post(void *c, rf_lane_t l, const rf_req_t *rq)
{
    (void)c;
    if (B.n < 64) { B.rq[B.n] = *rq; B.lane[B.n] = l; }
    B.n++;
    return true;
}
static bool be_busy_post(void *c, uint16_t seq, uint8_t ep) { (void)c; return rf_status_busy_post(seq, ep); }
static void be_busy_undo(void *c, uint16_t seq) { (void)c; rf_status_busy_undo(seq); }
static void be_local(void *c, uint16_t st, uint16_t rx)
{
    (void)c;
    rf_status_publish(st, rx);
    B.nlocal++; B.lst = st; B.lrx = rx;
}
static void be_clear(void *c) { (void)c; rf_status_clear(); }
static const rf_pers_desc_t *be_lookup(void *c, uint16_t mode, uint16_t rfc, rf_pers_desc_t *d)
{
    (void)c; (void)mode; (void)rfc; (void)d;
    return NULL;
}
static uint16_t be_next_seq(void *c) { (void)c; if (++B.seq == 0u) B.seq = 1u; return B.seq; }
static void be_abort(void *c, uint16_t seq) { (void)c; (void)seq; }
/* SettingsCtl 2 / 3 on core1 (§4.2): the active record from flash / the defaults, as shadow bytes */
static bool be_settings_ctl(void *c, uint8_t code, uint8_t sh[RM_SET_LEN])
{
    (void)c;
    rf_settings_t s;
    if (code == 2u) (void)rf_settings_load_dev(&nor_dev, &s);
    else if (code == 3u) rf_settings_defaults(&s);
    else return false;
    rf_settings_encode(&s, sh);
    return true;
}
static const rm_backend_t BE = {
    .post = be_post, .busy_post = be_busy_post, .busy_undo = be_busy_undo, .status_local = be_local,
    .status_clear = be_clear, .lookup = be_lookup, .next_seq = be_next_seq, .abort_upto = be_abort,
    .settings_ctl = be_settings_ctl,
};
static void setup(void)
{
    m3_fake_status_reset();
    memset(&B, 0, sizeof B);
    memset(g_win, 0, sizeof g_win);
    rm_init(&M, g_win, &BE, NULL);
}
static void bw(uint16_t a, const uint8_t *d, int n)
{
    rm_isr_start(&M);
    rm_isr_write_byte(&M, (uint8_t)(a >> 8), true);
    rm_isr_write_byte(&M, (uint8_t)a, false);
    for (int i = 0; i < n; i++) rm_isr_write_byte(&M, d[i], false);
    rm_isr_stop(&M);
}
static void bw8(uint16_t a, uint8_t v) { bw(a, &v, 1); }
static void br(uint16_t a, uint8_t *out, int n)
{
    rm_isr_start(&M);
    rm_isr_write_byte(&M, (uint8_t)(a >> 8), true);
    rm_isr_write_byte(&M, (uint8_t)a, false);
    rm_isr_restart(&M);
    for (int i = 0; i < n; i++) out[i] = rm_isr_read_byte(&M);
    rm_isr_stop(&M);
}
static uint16_t br16(uint16_t a) { uint8_t b[2]; br(a, b, 2); return (uint16_t)(b[0] | (b[1] << 8)); }
/* the S1 dispatcher's completion of one posted request */
static void complete(const rf_req_t *rq, uint16_t st, uint16_t rx_len, int32_t rc)
{
    rf_status_done(RF_SRC_I2C, rq->seq, true, st, rx_len, 0);
    rf_rsp_t rs = { rq->op, RF_SRC_I2C, rq->seq, st, rx_len, rc };
    rm_thread_complete(&M, &rs);
}

/* ================================================================ settings */
static void read_shadow(rf_settings_t *s)
{
    uint8_t b[RM_SET_LEN];
    br(RM_A_SET, b, (int)RM_SET_LEN);
    rf_settings_decode(b, s);
}

/* core0 RF_OP_SETTINGS_SAVE (the S2 wrapper over rf_settings_save_dev): the lent shadow bytes */
static rf_fl_err_t core0_save(const rf_req_t *rq)
{
    rf_settings_t s;
    rf_settings_decode((const uint8_t *)rq->p, &s);
    return rf_settings_save_dev(&nor_dev, &s, NULL);
}

static void test_settings_shadow(void)
{
    /* boot: a saved record (transport I2C, boot Mode 0x0100) is the shadow's snapshot */
    nor_reset();
    rf_settings_t s0, cur;
    rf_settings_defaults(&s0);
    s0.transport = RF_SET_TRANSPORT_I2C;
    s0.boot_mode = 0x0100;
    CHECK(rf_settings_save_dev(&nor_dev, &s0, NULL) == RF_FL_OK, "boot record saved");
    CHECK(rf_settings_load_dev(&nor_dev, &cur) == RF_SET_COPY_A && cur.seq == 1, "boot load (copy A, seq 1)");
    setup();
    uint8_t rec[RM_SET_LEN];
    rf_settings_encode(&cur, rec);
    rm_settings_set(&M, rec);
    rf_settings_t sh;
    read_shadow(&sh);
    CHECK(rf_settings_valid(&sh) && sh.transport == RF_SET_TRANSPORT_I2C && sh.boot_mode == 0x0100 && sh.seq == 1,
          "host reads the active record at 0x2000");

    /* the host edits two fields in place (the CRC in the shadow is now stale), then SettingsCtl 1 */
    bw8((uint16_t)(RM_A_SET + offsetof(rf_settings_t, transport)), RF_SET_TRANSPORT_UART);
    bw8((uint16_t)(RM_A_SET + offsetof(rf_settings_t, uart_baud)), RF_SET_BAUD_115200);
    read_shadow(&sh);
    CHECK(!rf_settings_valid(&sh), "edited shadow has a stale CRC");
    bw8(RM_A_SETCTL, 1);
    rm_thread_poll(&M);
    CHECK(B.n == 1 && B.rq[0].op == RF_OP_SETTINGS_SAVE && B.lane[0] == RF_LANE_FLASH && B.rq[0].p == M.set_shadow,
          "SettingsCtl 1 -> RF_OP_SETTINGS_SAVE on the flash lane with the shadow");
    /* while the save is outstanding the shadow is lent: a host write to it is refused */
    uint32_t d0 = M.dropped;
    bw8((uint16_t)(RM_A_SET + offsetof(rf_settings_t, diag)), RF_SET_DIAG_ALWAYS);
    CHECK(M.dropped == d0 + 1 && M.set_shadow[offsetof(rf_settings_t, diag)] == s0.diag, "shadow lent while saving");
    CHECK(core0_save(&B.rq[0]) == RF_FL_OK, "core0 save");
    complete(&B.rq[0], RM_ST_DONE, 0, RF_RC_OK);
    CHECK(br16(RM_A_NFCSTATUS) == RM_ST_DONE, "NFCStatus done");
    CHECK(rf_settings_load_dev(&nor_dev, &cur) == RF_SET_COPY_B && rf_settings_valid(&cur) && cur.seq == 2 &&
          cur.transport == RF_SET_TRANSPORT_UART && cur.uart_baud == RF_SET_BAUD_115200 && cur.boot_mode == 0x0100,
          "saved to the other copy, seq 2, edits kept, CRC resealed");

    /* SettingsCtl 3: defaults into the shadow (RAM only, flash unchanged) */
    bw8(RM_A_SETCTL, 3);
    rm_thread_poll(&M);
    rf_settings_t def;
    rf_settings_defaults(&def);
    read_shadow(&sh);
    CHECK(B.lst == RM_ST_DONE && memcmp(&sh, &def, sizeof sh) == 0, "SettingsCtl 3 -> defaults");
    CHECK(rf_settings_load_dev(&nor_dev, &cur) == RF_SET_COPY_B && cur.transport == RF_SET_TRANSPORT_UART,
          "defaults are not saved");
    /* SettingsCtl 2: reload the active record */
    bw8(RM_A_SETCTL, 2);
    rm_thread_poll(&M);
    read_shadow(&sh);
    CHECK(B.lst == RM_ST_DONE && rf_settings_valid(&sh) && sh.seq == 2 && sh.transport == RF_SET_TRANSPORT_UART,
          "SettingsCtl 2 -> the active record");

    /* a power cut in the middle of the next save: the active record stays the old one */
    bw8((uint16_t)(RM_A_SET + offsetof(rf_settings_t, led_level)), 7);
    bw8(RM_A_SETCTL, 1);
    rm_thread_poll(&M);
    CHECK(B.n == 2 && B.rq[1].op == RF_OP_SETTINGS_SAVE, "second save posted");
    nor.cut_op = nor.ops + 1u;
    nor.cut_bytes = 9;
    CHECK(core0_save(&B.rq[1]) != RF_FL_OK, "cut save fails");
    nor_reboot();
    CHECK(rf_settings_load_dev(&nor_dev, &cur) == RF_SET_COPY_B && cur.seq == 2 && cur.led_level != 7,
          "after the cut: the old record (copy B, seq 2)");
    complete(&B.rq[1], RM_ST_WRITEERR, 0, RF_RC_OK);
    CHECK(rm_idle(&M), "regmap idle after the failed save");
}

/* ================================================================ sniff fetch */
static uint8_t g_ring_buf[16384];

static void test_sniff_fetch(void)
{
    rf_sniff_ring_t ring;
    CHECK(rf_sniff_ring_init(&ring, g_ring_buf, sizeof g_ring_buf), "ring");
    /* core0 captured: REQA (7 bits), ATQA (16 bits), one long frame (2048 bits = 296-byte record), READ */
    rf_sniff_rec_t h;
    uint8_t d[256];
    memset(&h, 0, sizeof h);
    h.proto = RF_SNIFF_PROTO_14A;
    h.t_nfc = 100; h.nbits = 7; d[0] = 0x26;
    CHECK(rf_sniff_rec_put(&ring, &h, d, NULL) == 10, "REQA stored");
    h.t_nfc = 200; h.nbits = 16; h.flags = RF_SNIFF_F_DIR_T2R; d[0] = 0x04; d[1] = 0x00;
    CHECK(rf_sniff_rec_put(&ring, &h, d, NULL) == 11, "ATQA stored");
    for (int i = 0; i < 256; i++) d[i] = (uint8_t)i;
    h.t_nfc = 300; h.nbits = 2048; h.flags = 0;
    CHECK(rf_sniff_rec_put(&ring, &h, d, NULL) == RF_SNIFF_REC_MAX, "long record stored (296 B)");
    h.t_nfc = 400; h.nbits = 32; d[0] = 0x30; d[1] = 0x04; d[2] = 0x26; d[3] = 0xEE;
    CHECK(rf_sniff_rec_put(&ring, &h, d, NULL) == 13, "READ stored");

    setup();
    /* Use tag-off only in builds which explicitly disable tag-on. */
    const bool tagon = rf_sniff_mode_built(RM_SC_TAGONSNIFF);
    const uint8_t sc_start = tagon ? 0x05 : 0x06, sc_quit = tagon ? 0x07 : 0x08;
    bw(RM_A_SHORTCUT, (const uint8_t[]){ sc_start, 0x00 }, 2);
    rm_thread_poll(&M);
    CHECK(B.n == 1 && B.rq[0].op == RF_OP_SNIFF_START && rm_reg16(&M, RM_A_MODE) == RM_MODE_SNIFF, "sniff started");
    complete(&B.rq[0], RM_ST_DONE, 0, RF_RC_OK);

    /* fetches until RxLen 0: core0 runs rf_sniff_rec_get into the lent data port */
    rf_sniff_rec_t got[8];
    uint8_t first_data[8];
    int nrec = 0, nfetch = 0;
    for (;;) {
        int k = B.n;
        bw8(RM_A_DATA, 0x00);
        rm_thread_poll(&M);
        CHECK(B.n == k + 1 && B.rq[k].op == RF_OP_SNIFF_FETCH && B.rq[k].p == M.rx && B.rq[k].a[0] == RM_DATA_MAX,
              "fetch %d -> RF_OP_SNIFF_FETCH into the data port", nfetch);
        if (B.n != k + 1) break;
        uint32_t got_n = rf_sniff_rec_get(&ring, (uint8_t *)B.rq[k].p, B.rq[k].a[0]);
        CHECK(got_n <= RM_DATA_MAX, "fetch fits the data port (%u)", got_n);
        complete(&B.rq[k], RM_ST_DONE, (uint16_t)got_n, RF_RC_OK);
        uint16_t rl = br16(RM_A_RXLEN);
        CHECK(rl == got_n, "RxLen = fetched bytes (%u %u)", rl, got_n);
        if (rl == 0 || ++nfetch > 8) break;
        uint8_t buf[RM_DATA_MAX];
        br(RM_A_DATA, buf, rl);
        uint32_t o = 0;
        while (o < rl && nrec < 8) {
            const uint8_t *dp, *pp;
            uint32_t len = rf_sniff_rec_parse(buf + o, rl - o, &got[nrec], &dp, &pp);
            CHECK(len != 0, "a whole record at %u", o);
            if (len == 0) break;
            first_data[nrec] = got[nrec].nbits ? dp[0] : 0;
            nrec++;
            o += len;
        }
    }
    CHECK(nrec == 4 && nfetch == 3, "4 records in 3 fetches (%d %d)", nrec, nfetch);
    CHECK(got[0].t_nfc == 100 && got[0].nbits == 7 && first_data[0] == 0x26, "REQA");
    CHECK(got[1].t_nfc == 200 && (got[1].flags & RF_SNIFF_F_DIR_T2R) && first_data[1] == 0x04, "ATQA");
    CHECK(got[2].t_nfc == 300 && (got[2].flags & RF_SNIFF_F_TRUNC) && got[2].nbits < 2048 &&
          rf_sniff_rec_bytes(got[2].nbits) <= RM_DATA_MAX && first_data[2] == 0x00, "long record cut, flagged");
    CHECK(got[3].t_nfc == 400 && got[3].nbits == 32 && first_data[3] == 0x30, "READ after the long record");
    CHECK(rf_sniff_ring_used(&ring) == 0, "ring drained");

    /* quit (0x0007 / 0x0008): Mode mirror back to 0 at the commit, SNIFF_STOP posted */
    int k = B.n;
    bw(RM_A_SHORTCUT, (const uint8_t[]){ sc_quit, 0x00 }, 2);
    rm_thread_poll(&M);
    CHECK(B.n == k + 1 && B.rq[k].op == RF_OP_SNIFF_STOP && rm_reg16(&M, RM_A_MODE) == RM_MODE_DEFAULT, "sniff quit");
    complete(&B.rq[k], RM_ST_DONE, 0, RF_RC_OK);
    /* outside a sniff session the same data-port write is not a fetch */
    k = B.n;
    bw8(RM_A_DATA, 0x00);
    rm_thread_poll(&M);
    CHECK(B.n == k && B.lst == RM_ST_NOTEXEC, "no fetch outside a sniff session (0x0040)");
}

int main(void)
{
    (void)nor_rand;   /* nor_model.h helper not used here */
    test_settings_shadow();
    test_sniff_fetch();
    printf("test_m3_integration (r%d): %d checks, %d failed\n", (int)RF_SYS_PER_FC, g_checks, g_fail);
    return g_fail ? EXIT_FAILURE : EXIT_SUCCESS;
}

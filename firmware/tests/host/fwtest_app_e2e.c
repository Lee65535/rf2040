// SPDX-License-Identifier: MIT
/* fwtest_app_e2e (docs/m3-design.md §12.3 e2e row, §6.4-§6.6, §5.9, §15.17 D-S7c.1 .. D-S7c.6; M3-S7c).
 *
 * The three hosts of the app in ONE image, every host-side module REAL: fwtest_host_both's harness
 * (included with FWTEST_APP: the I2C slave on the DW_apb_i2c model, the UART host on the PL011 + DMA
 * model, host_link, rf_core1, regmap / PN532 tunnel, rf_dispatch, rf_pn532_be, rf_mf1_exec through
 * -Wl,--wrap, rf_reader, the 14A air with the MIFARE Classic 1K emulator or an NTAG215) plus the real
 * src/host/usb_app.c / usb_cdc.c / usb_msc.c / usb_desc.c on the mock TinyUSB (mock_tusb.c) and the real
 * /stats code (src/app/rf_stats.c, rf_stats_c0.c, rf_stats_c1.c). Faked: the RF HAL and personality
 * runtime (host_both), the store (flash ops answer OK), the flash park's core side and its stats, and
 * the counters of the modules not linked here (rf_flash_stats, rf_store_stats, rf_sniff_stats,
 * rf_sniff_dec_stats: distinct values, so core0's groups are checked field by field through the real
 * RF_OP_STATS round trip; the dispatcher's own counters are real).
 * Scenarios (each fork()ed):
 *   three_hosts  auto transport, CDC open: "/stats" before anything (sys lock=0); the S11 T2 script over
 *                I2C (Mode 0x0100, RFConfig 0x0101, RFOn 1, TxLastBit 7, data 0x26, NFCStatus / RxLen,
 *                read: the Classic's ATQA 04 00) locks I2C; a UART PN532 frame is not answered; over CDC
 *                (not a transport, §6.4) a PN532 MF1 session with KNOWN keys through rf_pn532_be and
 *                S3's real rf_mf1_exec: InListPassiveTarget, AUTH A block 4 default key, READ 4, nested
 *                AUTH B sector 2 with the card's key, READ 8; the I2C T2 REQA again afterwards; after a
 *                DTR edge "/stats": lock=2 (I2C), i2c / hlink notes, the CDC command count, the MF1 hook
 *                visible in the dispatcher's request count;
 *   uart_cdc     a UART host locks (wake-up + SAMConfiguration): the slave goes off, an I2C write is
 *                NACKed; UART InList + AUTH A + READ 4 and then a CDC InList + AUTH B + READ 8, both
 *                through rf_mf1_exec; "/stats": lock=1, hlink i2c_off=1, uart tx_frames > 0;
 *   ntag_cdc     NTAG215: UART InListPassiveTarget + InDataExchange READ 4 and the same over CDC in one
 *                image (the §12.3 PN532 script on both PN532 transports with the USB stack linked);
 *   tg_abort     UART ACK cancellation, HSU wake-up and CDC DTR loss during passive target activation;
 *   tg_owners    another reader selects our target over virtual 14A air. Exercise UART and CDC takeovers,
 *                including stale commands and disconnects from the previous owner;
 *   tg_tunnel    leave the I2C tunnel before and after the target answers TgInitAsTarget;
 *   tg_felica    an external NFC-F reader polls the target, then exchanges raw commands over UART;
 *   tg_f_switch  abort after Polling, take over an active NFC-F target and select the next NFC-A target;
 *   stats_map    every core1 group: distinct values poked into each stable counter struct (i2c, regmap,
 *                uart except baud, hlink, msc, park, log fake) and every key's printed value compared
 *                with its field BY NAME; core0's groups (flash / store / sniff / sdec fakes, disp real)
 *                likewise; S7b's hook (rf_hook_stats_more): since the S7 integration (§15.18 D-S7.1) the
 *                real src/app/rf_stats_stack.c over the real src/app/rf_stack.c, on two painted host arrays
 *                standing in for core0's SCRATCH_Y and core1's stack: "/stats stack" equals rf_stack_stats
 *                and the expected high-water / size / painted bytes, and a deeper use shows in the next dump;
 *   wd_cause     (review fix, D-S7c.7) the reset cause on a watchdog register model: after /reboot / UF2
 *                (REASON set, SCRATCH4 without the SDK's non-reboot magic) wd_reboot=0, wd_any=1, though a
 *                read at /stats time would say 1 (this boot's watchdog_enable wrote the magic); stats_map
 *                covers starvation (1 / 1), three_hosts power-on (0 / 0);
 *   stats_guard  (review fix) the real rf_hook_stats_c0 guard: RF_OP_STATS with a buffer 1 B short and with
 *                NULL through the real dispatcher: REJECTED, nothing written into or past the buffer;
 *   + fwtest_host_both's eight scenarios with the USB stack linked (no USB host attached). */
#define FWTEST_APP 1
#include "fwtest_host_both.c"

#include "mock_tusb.h"
#include "pn532_target.h"
#include "felica_cmd.h"
#include "usb_app.h"
#include "rf_flash.h"
#include "rf_store.h"
#include "rf_stats.h"
#include "sniff14a.h"
#include "sniff14a_dec.h"
#include "rf_stack.h"

/* usb_msc.c reads the volume through rf_flash_ptr (idle here) */
static uint8_t g_fl[RF_FLASH_SIZE_MIN];
uint8_t *rf_flash_host_mem = g_fl;

void rf_core1_host_wfe(void)
{
    g_c1_nested++;
    const uint32_t t0 = g_now;
    (void)rf_dispatch_iter();
    if (g_now == t0) g_now += 100u;
    core1_catchup();
    g_c1_nested--;
}
void usb_cdc_host_reboot(bool bootsel) { (void)bootsel; }

/* ---------------------------------------------------------------- counters of modules not linked here */
/* the watchdog block's reset cause (review fix, D-S7c.7): REASON and SCRATCH4 as pico-sdk watchdog.c reads /
 * writes them. watchdog_enable() writes the non-reboot magic to SCRATCH4, watchdog_reboot() and the bootrom
 * (UF2, picotool) leave something else; REASON is 0 after a power-on / RUN reset. uboot runs main.c's order:
 * rf_stats_boot_latch, then watchdog_enable. */
#define WD_NON_REBOOT_MAGIC 0x6ab73121u
static uint32_t g_wd_reason, g_wd_scratch4;
bool rf_stats_host_wd_enable_caused_reboot(void) { return g_wd_reason != 0u && g_wd_scratch4 == WD_NON_REBOOT_MAGIC; }
bool rf_stats_host_wd_caused_reboot(void) { return g_wd_reason != 0u; }
static void wd_model_enable(void) { g_wd_scratch4 = WD_NON_REBOOT_MAGIC; }
static rf_flash_stats_t g_fs;
static rf_store_stats_t g_ss;
static rf_sniff_stats_t g_sn;
static rf_sniff_dec_stats_t g_sd;
static rf_flash_park_stats_t g_ps;
const rf_flash_stats_t *rf_flash_stats(void) { return &g_fs; }
const rf_store_stats_t *rf_store_stats(void) { return &g_ss; }
const rf_sniff_stats_t *rf_sniff_stats(void) { return &g_sn; }
const rf_sniff_dec_stats_t *rf_sniff_dec_stats(void) { return &g_sd; }
const rf_flash_park_stats_t *rf_flash_park_stats(void) { return &g_ps; }
/* S7b's hook: the real one (src/app/rf_stats_stack.c, linked; S7 integration D-S7.1). Its stacks here: two
 * host arrays painted through the real rf_stack_paint_core (core0 like main(): 128 B below a fake SP) */
static uint32_t g_stk0[4096u / 4u] __attribute__((aligned(32)));
static uint32_t g_stk1[8192u / 4u] __attribute__((aligned(32)));
static void stk_touch(uint32_t *stk, uint32_t words, uint32_t depth)   /* a stack used down to top - depth */
{
    for (uint32_t k = 1u; k <= depth / 4u; k++) stk[words - k] = 0x1000u + k;
}

/* ---------------------------------------------------------------- the CDC host side */
static pn_rx_t g_ch;
static uint32_t g_cin_rd;
static ev_t g_cev[EV_MAX];
static unsigned g_cev_n, g_cev_rd;
static char g_ctext[32768];
static uint32_t g_ctext_n;
static void cdc_poll(void)
{
    while (g_cin_rd < mtu.host_in_n) {
        const uint8_t b = mtu.host_in[g_cin_rd++];
        if (g_ctext_n < sizeof g_ctext - 1u) g_ctext[g_ctext_n++] = b != 0u ? (char)b : '.';
        const pn_rx_ev_t e = pn_rx_byte(&g_ch, b);
        if (e == PN_RX_NONE || e == PN_RX_BAD) continue;
        if (g_cev_n < EV_MAX) {
            ev_t *v = &g_cev[g_cev_n++];
            v->kind = (uint8_t)e;
            v->t = g_c1_last;
            v->n = e == PN_RX_FRAME ? g_ch.len : 0u;
            if (e == PN_RX_FRAME) memcpy(v->body, g_ch.body, g_ch.len);
        }
    }
}
static void crun(uint32_t ms)
{
    const uint32_t end = g_now + ms * 1000u;
    while ((int32_t)(g_now - end) < 0) {
        h_step();
        cdc_poll();
    }
}
static const ev_t *cnext(uint32_t ms)
{
    const uint32_t end = g_now + ms * 1000u;
    while (g_cev_rd >= g_cev_n && (int32_t)(g_now - end) < 0) {
        h_step();
        cdc_poll();
    }
    if (g_cev_rd >= g_cev_n) return (const ev_t *)0;
    return &g_cev[g_cev_rd++];
}
static uint16_t ccmd(const uint8_t *body, uint16_t n, uint8_t *ans, uint32_t ms, const char *what)
{
    cdc_poll();
    g_cev_rd = g_cev_n;
    uint8_t f[PN532_FRAME_MAX];
    mtu_cdc_host_write(f, pn_build_frame(f, body, n));
    const ev_t *a = cnext(50u);
    CHECK(a != (const ev_t *)0 && a->kind == PN_RX_ACK, "CDC %s: ACK", what);
    if (a == (const ev_t *)0 || a->kind != PN_RX_ACK) return 0u;
    const ev_t *r = cnext(ms);
    CHECK(r != (const ev_t *)0 && r->kind == PN_RX_FRAME, "CDC %s: answer frame", what);
    if (r == (const ev_t *)0 || r->kind != PN_RX_FRAME) return 0u;
    memcpy(ans, r->body, r->n);
    return r->n;
}
#define CCMD(ans, ms, what, ...) ccmd((const uint8_t[]){ __VA_ARGS__ }, \
    (uint16_t)sizeof((const uint8_t[]){ __VA_ARGS__ }), ans, ms, what)
static void cline(const char *s) { mtu_cdc_host_write(s, (uint32_t)strlen(s)); }

static void uboot(uint8_t transport, bool mf1)
{
    mtu_reset();
    pn_rx_init(&g_ch);
    g_cin_rd = 0u;
    g_cev_n = g_cev_rd = 0u;
    g_ctext_n = 0u;
    rf_stats_boot_latch();                      /* main.c: the latch, then watchdog_enable, then core1 */
    wd_model_enable();
    boot(transport, 0u, mf1);
    mtu_plug_mount();
    mtu_dtr(true);
    crun(5u);
    CHECK(tud_cdc_connected(), "CDC port open");
}
/* a DTR edge: the console is back (after PN532 frames the CDC port is a PN532 port, §6.4) */
static void reopen(void)
{
    mtu_dtr(false);
    crun(3u);
    mtu_dtr(true);
    crun(3u);
}

/* ---------------------------------------------------------------- /stats parsing */
static uint32_t g_dump_from;
/* "/stats" and wait for "/stats end"; true if it came */
static bool stats_dump(void)
{
    cdc_poll();
    g_dump_from = g_ctext_n;
    cline("/stats\r\n");
    for (unsigned i = 0; i < 200u; i++) {
        crun(1u);
        g_ctext[g_ctext_n] = 0;
        if (strstr(&g_ctext[g_dump_from], "/stats end\r\n") != (char *)0) return true;
    }
    return false;
}
/* the line of group grp in the last dump, NUL-terminated copy */
static char g_line[512];
static const char *stats_line(const char *grp)
{
    char pfx[40];
    (void)snprintf(pfx, sizeof pfx, "/stats %s ", grp);
    g_ctext[g_ctext_n] = 0;
    const char *p = strstr(&g_ctext[g_dump_from], pfx);
    if (p == (const char *)0) return (const char *)0;
    const char *e = strstr(p, "\r\n");
    if (e == (const char *)0 || (size_t)(e - p) >= sizeof g_line) return (const char *)0;
    memcpy(g_line, p, (size_t)(e - p));
    g_line[e - p] = 0;
    return g_line;
}
/* key's value in group grp (-1 when absent) */
static int64_t sval(const char *grp, const char *key)
{
    const char *l = stats_line(grp);
    if (l == (const char *)0) return -1;
    char k[48];
    (void)snprintf(k, sizeof k, " %s=", key);
    const char *p = strstr(l, k);
    if (p == (const char *)0) return -1;
    p += strlen(k);
    int64_t v = 0;
    unsigned d = 0;
    for (; *p >= '0' && *p <= '9'; p++, d++) v = v * 10 + (*p - '0');
    return d != 0u && (*p == ' ' || *p == 0) ? v : -1;
}
static unsigned keys_in(const char *grp)
{
    const char *l = stats_line(grp);
    unsigned n = 0;
    for (const char *p = l; p != (const char *)0 && (p = strchr(p, '=')) != (const char *)0; p++) n++;
    return n;
}

/* ---------------------------------------------------------------- MF1 known-key sessions */
/* one PN532 command over the UART (host_both's cmd) or CDC */
static uint16_t pcmd(bool cdc, const uint8_t *b, uint16_t n, uint8_t *a, const char *what)
{
    return cdc ? ccmd(b, n, a, 300u, what) : cmd(b, n, a, 300u, what);
}
#define PC(cdc, a, what, ...) pcmd(cdc, (const uint8_t[]){ __VA_ARGS__ }, \
    (uint16_t)sizeof((const uint8_t[]){ __VA_ARGS__ }), a, what)
static void mf1_inlist(bool cdc, const char *via)
{
    uint8_t a[PN532_BODY_MAX];
    uint16_t n = PC(cdc, a, "field on", 0xD4, 0x32, 0x01, 0x01);
    CHECK(n == 2u && a[1] == 0x33 && g_field, "%s: field on", via);
    n = PC(cdc, a, "MaxRetries", 0xD4, 0x32, 0x05, 0xFF, 0x01, 0x02);
    CHECK(n == 2u, "%s: MaxRetries", via);
    const unsigned act0 = g_mf1_act;
    n = PC(cdc, a, "InList", 0xD4, 0x4A, 0x01, 0x00);
    CHECK(n == 12u && a[1] == 0x4B && a[2] == 1u && a[4] == 0x00 && a[5] == 0x04 && a[6] == 0x08 && a[7] == 4u &&
              memcmp(&a[8], g_muid, 4) == 0, "%s: InList -> MIFARE Classic 1K ATQA 0004 SAK 08 UID (n %u)", via, n);
    CHECK(g_mf1_act > act0, "%s: activated through rf_mf1_exec", via);
}
static void mf1_read_a4(bool cdc, const char *via)
{
    uint8_t a[PN532_BODY_MAX];
    const unsigned c0 = g_mf1_calls;
    uint16_t n = PC(cdc, a, "auth A", 0xD4, 0x40, 0x01, 0x60, 0x04, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xC3, 0x5A,
                    0x10, 0x7E);
    CHECK(n == 3u && a[2] == 0x00, "%s: AUTH A block 4, known default key -> 0x00 (n %u)", via, n);
    n = PC(cdc, a, "read 4", 0xD4, 0x40, 0x01, 0x30, 0x04);
    CHECK(n == 19u && a[2] == 0x00 && memcmp(&a[3], g_mcard.blocks[4], 16) == 0, "%s: READ 4 = the card (n %u)", via, n);
    CHECK(g_mf1_calls >= c0 + 2u, "%s: AUTH + READ through rf_mf1_exec (%u)", via, g_mf1_calls - c0);
}
static void mf1_read_b8(bool cdc, const char *via)
{
    uint8_t a[PN532_BODY_MAX];
    uint16_t n = PC(cdc, a, "auth B", 0xD4, 0x40, 0x01, 0x61, 0x08, 0x1A, 0x98, 0x2C, 0x7E, 0x45, 0x9A, 0xC3, 0x5A,
                    0x10, 0x7E);
    CHECK(n == 3u && a[2] == 0x00, "%s: AUTH B sector 2, the card's known key -> 0x00 (n %u)", via, n);
    n = PC(cdc, a, "read 8", 0xD4, 0x40, 0x01, 0x30, 0x08);
    CHECK(n == 19u && a[2] == 0x00 && memcmp(&a[3], g_mcard.blocks[8], 16) == 0, "%s: READ 8 under key B (n %u)", via, n);
}

/* the S11 T2 script (§12.3): Mode 0x0100, RFConfig 0x0101, RFOn 1, TxLastBit 7, data 0x26 -> ATQA */
static void t2_script(uint8_t atqa0, const char *what)
{
    bw16(RM_A_MODE, 0x0100u);
    run_ms(2u);
    bw16(RM_A_RFCONFIG, 0x0101u);
    bw8(RM_A_RFON, 1u);
    bw8(RM_A_TXLASTBIT, 7u);
    uint8_t rx[64];
    uint16_t rl = 0u;
    status_clear();
    bw(RM_A_DATA, (const uint8_t[]){ 0x26u }, 1u);
    const uint16_t st = poll_done(200u);
    rl = br16(RM_A_RXLEN);
    if (rl != 0u) br(RM_A_DATA, rx, rl > 64u ? 64u : rl);
    CHECK(st == RM_ST_DONE && rl == 2u && rx[0] == atqa0 && rx[1] == 0x00u, "%s: T2 REQA -> ATQA %02x 00 (%04x, %u)",
          what, atqa0, st, rl);
    bw8(RM_A_RFON, 0u);                         /* field off: the PICC resets before the next session */
    run_ms(10u);
    bw8(RM_A_TXLASTBIT, 0u);
}

/* ================================================================ scenarios */
static void sc_three_hosts(void)
{
    uboot(0u, true);
    CHECK(stats_dump(), "/stats before any host");
    CHECK(sval("sys", "lock") == 0 && sval("sys", "ratio") == RF_SYS_PER_FC && sval("sys", "board") == 0 &&
              sval("sys", "wd_reboot") == 0 && sval("sys", "wd_any") == 0,
          "sys: no lock yet, ratio, board Pico, no watchdog reset (power-on)");
    CHECK(sval("disp", "reqs") >= 1 && sval("hlink", "i2c_notes") == 0, "disp reqs counted (the STATS op itself)");
    const int64_t reader_hits_before = sval("reader", "hits");
    /* I2C: the T2 script, the first trigger locks I2C */
    t2_script(0x04u, "I2C");
    CHECK(host_link_lock()->t == RF_TRANSPORT_I2C && slave_on(), "locked to I2C, slave on");
    /* a UART PN532 host: not answered */
    ev_flush();
    host_send(g_wake, sizeof g_wake);
    host_frame((const uint8_t[]){ 0xD4, 0x02 }, 2u);
    run_ms(20u);
    CHECK(g_ev_rd == g_ev_n, "UART frame not answered under the I2C lock");
    /* CDC: a PN532 MF1 session with known keys (CDC is not a transport: still answered) */
    mf1_inlist(true, "CDC");
    mf1_read_a4(true, "CDC");
    mf1_read_b8(true, "CDC");
    uint8_t a[PN532_BODY_MAX];
    uint16_t n = CCMD(a, 50u, "field off", 0xD4, 0x32, 0x01, 0x00);
    CHECK(n == 2u && !g_field, "CDC field off");
    run_ms(10u);
    /* I2C still served */
    t2_script(0x04u, "I2C after CDC");
    CHECK(host_link_lock()->t == RF_TRANSPORT_I2C, "still locked to I2C");
    /* /stats after a DTR edge */
    reopen();
    CHECK(stats_dump(), "/stats after the sessions");
    rf_reader_diag_t rd;
    rf_reader_diag_get(&rd);                    /* the host harness runs both cores serially */
    CHECK(reader_hits_before >= 0 && sval("reader", "hits") == rd.hits && rd.hits > reader_hits_before &&
              sval("reader", "misses") == rd.misses && sval("reader", "peak") == rd.peak &&
              sval("reader", "duty") == rd.duty && sval("reader", "proto") == rd.proto &&
              sval("reader", "index") == 0 && sval("reader", "search_n") == rd.search_n &&
              sval("reader", "search_end") == rd.search_end && rd.proto == RF_RD_14A,
          "reader snapshot matches core0 after discovery, with more hits");
    CHECK(sval("tag", "switches") == g_tag_diag.switches && sval("tag", "duty") == g_tag_diag.duty &&
              sval("tag", "kind") == g_tag_diag.kind && sval("tag", "reply_chunk_end_us") == g_tag_diag.reply_chunk_end_us &&
              sval("tag", "reply_duty") == g_tag_diag.reply_duty &&
              sval("tag", "session_switches") == g_tag_diag.session_switches, "tag snapshot matches core0");
    CHECK(sval("tagrssi", "rssi_now") == g_tag_diag.rssi_now && sval("tagrssi", "rssi_start") == g_tag_diag.rssi_start &&
              sval("tagrssi", "rssi_first_frame") == g_tag_diag.rssi_first_frame &&
              sval("tagrssi", "rssi_min") == g_tag_diag.rssi_min && sval("tagrssi", "rssi_max") == g_tag_diag.rssi_max &&
              sval("tagrssi", "field_ms") == g_tag_diag.field_ms &&
              sval("tagrssi", "deaf_switches") == g_tag_diag.deaf_switches, "tag RSSI snapshot matches core0");
    CHECK(sval("sys", "lock") == (int64_t)RF_TRANSPORT_I2C, "sys lock=%d (I2C)", (int)sval("sys", "lock"));
    CHECK(sval("hlink", "i2c_notes") >= 1 && sval("hlink", "i2c_notes") == (int64_t)host_link_stats()->i2c_notes &&
              sval("i2c", "host_notes") == (int64_t)rf_i2c_slave_stats()->host_notes && sval("i2c", "host_notes") >= 2,
          "i2c / hlink notes (%d, %d)", (int)sval("i2c", "host_notes"), (int)sval("hlink", "i2c_notes"));
    CHECK(sval("hlink", "rx_dropped") >= 9 && sval("hlink", "i2c_off") == 0, "hlink: the UART bytes dropped, slave on");
    CHECK(sval("cdc", "cmds") >= 2 && sval("cdc", "disconnects") >= 1, "cdc: commands and the DTR edge counted");
    CHECK(sval("disp", "reqs") >= 10 && sval("disp", "reqs") <= (int64_t)rf_dispatch_stats()->reqs,
          "disp reqs (%d): the I2C, CDC PN532 and STATS requests", (int)sval("disp", "reqs"));
    CHECK(sval("core1", "steps") > 0 && sval("sys", "up_ms") > 0, "core1 steps, uptime");
}

static void sc_uart_cdc(void)
{
    uboot(0u, true);
    wake_and_sam();
    CHECK(host_link_lock()->t == RF_TRANSPORT_UART && slave_off(), "UART lock, the slave off");
    const unsigned nack0 = mi2c_stats()->nacked;
    CHECK(bus_w(RM_A_MODE, (const uint8_t[]){ 0x00u, 0x01u }, 2u) == 0u && mi2c_stats()->nacked == nack0 + 1u,
          "an I2C write is NACKed");
    mf1_inlist(false, "UART");
    mf1_read_a4(false, "UART");
    uint8_t a[PN532_BODY_MAX];
    (void)CMD(a, 50u, "field off", 0xD4, 0x32, 0x01, 0x00);
    run_ms(10u);
    mf1_inlist(true, "CDC");
    mf1_read_b8(true, "CDC");
    reopen();
    CHECK(stats_dump(), "/stats");
    CHECK(sval("sys", "lock") == (int64_t)RF_TRANSPORT_UART && sval("hlink", "i2c_off") == 1 &&
              sval("hlink", "uart_up") == 1, "lock=UART, slave off, UART up");
    CHECK(sval("uart", "tx_frames") >= 5 && sval("uart", "rx_bytes") > 0 && sval("hlink", "i2c_notes") == 0,
          "uart frames (%d)", (int)sval("uart", "tx_frames"));
}

static void sc_ntag_cdc(void)
{
    uboot(0u, false);
    wake_and_sam();
    uint8_t a[PN532_BODY_MAX];
    uint16_t n = CMD(a, 50u, "field on", 0xD4, 0x32, 0x01, 0x01);
    n = CMD(a, 200u, "InList", 0xD4, 0x4A, 0x01, 0x00);
    CHECK(n == 15u && a[2] == 1u && a[5] == 0x44 && memcmp(&a[8], g_uid7, 7) == 0, "UART: NTAG215 (n %u)", n);
    n = CMD(a, 100u, "READ 4", 0xD4, 0x40, 0x01, 0x30, 0x04);
    CHECK(n == 19u && a[2] == 0x00 && memcmp(&a[3], g_tag.pages[4], 16) == 0, "UART: READ 4 (n %u)", n);
    n = CCMD(a, 200u, "InList", 0xD4, 0x4A, 0x01, 0x00);
    CHECK(n == 15u && a[2] == 1u && a[5] == 0x44 && memcmp(&a[8], g_uid7, 7) == 0, "CDC: NTAG215 (n %u)", n);
    n = CCMD(a, 100u, "READ 8", 0xD4, 0x40, 0x01, 0x30, 0x08);
    CHECK(n == 19u && a[2] == 0x00 && memcmp(&a[3], g_tag.pages[8], 16) == 0, "CDC: READ 8 (n %u)", n);
    CHECK(usb_cdc_stats()->tx_dropped == 0u, "nothing dropped");
}

/* A second RF link: an external PCD sends REQA, anticollision, SELECT and
 * raw commands to the firmware's target. The delayed response is captured
 * at the tag engine boundary, before CRC_A and Manchester encoding. */
static air14a_t tg_air;
static iso14a_pcd_t tg_reader = { air14a_xfer, &tg_air };
static bool tg_listening;
static unsigned tg_starts, tg_stops, tg_sends;
static uint8_t tg_tx[FELICA_PKT_MAX];
static uint16_t tg_tx_len;
rf_status_t pn532_tg_start(const iso14a_picc_cfg_t *cfg)
{
    CHECK(!tg_listening && !g_field, "release the previous target or reader before target startup");
    air14a_init(&tg_air, &(air14a_cfg_t){ .seed = 0x2345u });
    if (!air14a_add_tag(&tg_air, cfg, 0, 0x1000u)) return RF_PARAM;
    tg_listening = true;
    tg_starts++;
    return RF_OK;
}
rf_status_t pn532_tg_listen(void) { return tg_listening && !g_field ? RF_OK : RF_PARAM; }
uint32_t pn532_tg_now_us(void) { return g_now; }
rf_status_t pn532_tg_send(const uint8_t *data, uint16_t n, bool crc, uint8_t last_bits)
{
    CHECK(crc && !last_bits, "default PN532 target framing");
    if (!tg_listening || g_field || n > sizeof tg_tx) return RF_PARAM;
    memcpy(tg_tx, data, n);
    tg_tx_len = n;
    tg_sends++;
    return RF_OK;
}
void pn532_tg_stop(void)
{
    CHECK(tg_listening && !g_field, "stop the target once, before starting a reader");
    tg_listening = false;
    tg_stops++;
}

/* Passive mode, ATQA 04 00, UID 08 11 22 33, SAK 00, no general or historical bytes. */
static const uint8_t tg_init[39] = { 0xD4, 0x8C, 1, 4, 0, 0x11, 0x22, 0x33, 0 };
static void tg_wait_for(bool cdc, const uint8_t *body, uint16_t len)
{
    if (cdc) {
        uint8_t f[PN532_FRAME_MAX];
        mtu_cdc_host_write(f, pn_build_frame(f, body, len));
    } else host_frame(body, len);
    const ev_t *e = cdc ? cnext(10u) : next_ev(10u);
    CHECK(e && e->kind == PN_RX_ACK && (cdc || e->t - g_last_rx_t <= 2000u), "TgInitAsTarget ACK");
    crun(10u);
    CHECK(cdc ? g_cev_rd == g_cev_n : g_ev_rd == g_ev_n, "no reply before activation");
    CHECK(tg_listening && !g_field && pn532_target_running() && rf_status_slot.c0_state == RF_C0_TAG &&
          rf_status_slot.pers == RF_PERS_PN532, "waiting for external PCD in target mode");
}

static void tg_wait(bool cdc) { tg_wait_for(cdc, tg_init, sizeof tg_init); }

static void tg_activate(void)
{
    iso14a_card_t card;
    CHECK(iso14a_pcd_activate(&tg_reader, false, &card) == RF_OK && card.uid_len == 4u &&
          memcmp(card.uid, (uint8_t[]){8, 0x11, 0x22, 0x33}, 4) == 0 && card.sak == 0u &&
          card.atqa[0] == 4u && card.atqa[1] == 0u, "PCD selects the configured UID");
    size_t len;
    CHECK(iso14a_pcd_transceive(&tg_reader, (uint8_t[]){0x30, 4}, 2, true, NULL, 0, &len, false, NULL, 0)
          == RF_OK, "external reader sends first frame");
}

static void sc_tg_abort(void)
{
    uboot(0u, false);
    wake_and_sam();
    tg_wait(false);
    uint8_t ack[PN532_ACK_LEN];
    host_send(ack, pn_build_ack(ack));
    crun(20u);
    CHECK(!pn532_sess_busy(host_link_uart_sess()) && g_ev_rd == g_ev_n && !tg_listening &&
          rf_status_slot.c0_state == RF_C0_IDLE, "ACK cancellation: no response or orphaned target");
    tg_wait(false);
    host_send(g_wake, sizeof g_wake);
    crun(20u);
    CHECK(!pn532_sess_busy(host_link_uart_sess()) && g_ev_rd == g_ev_n && !tg_listening,
          "HSU wake-up cancels target activation");
    tg_wait(true);
    reopen();
    CHECK(!tg_listening && g_cev_rd == g_cev_n && tg_starts == 3 && tg_stops == 3,
          "DTR loss cancels target activation once, no reply after reconnect");
    /* core0 has queued the result, but core1 receives the abort ACK before
     * routing it. No continuation remains on core0 to observe the abort. */
    tg_wait(false);
    tg_activate();
    (void)rf_dispatch_iter();
    CHECK(rf_mb_rsp_count() && tg_listening, "activation result queued with live target");
    host_send(ack, pn_build_ack(ack));
    crun(20u);
    CHECK(!tg_listening && tg_stops == 4 && g_ev_rd == g_ev_n && !pn532_sess_busy(host_link_uart_sess()),
          "abort racing completion releases the target and suppresses the queued reply");
    tg_wait(false);
    uint8_t a[PN532_BODY_MAX];
    const uint16_t n = CCMD(a, 200u, "reader after target", 0xD4, 0x4A, 1, 0);
    CHECK(n == 15u && a[2] == 1u && g_field, "reader still works after cancellations");
    const ev_t *e = next_ev(50u);
    CHECK(e && e->kind == PN_RX_ERRFRAME && !tg_listening && tg_stops == 5 && g_field,
          "CDC takeover during UART TgInitAsTarget returns an error frame without a bogus Mode");
}

static void sc_autopoll_owners(void)
{
    uboot(0u, false);
    wake_and_sam();
    uint8_t a[PN532_BODY_MAX];
    /* NTAG answers the first Type A probe, but does not match ISO-DEP.
     * The second probe reopens the field from a continuation. */
    uint16_t n = CMD(a, 200u, "UART auto poll", 0xD4, 0x60, 1, 1, 0x20, 0);
    CHECK(n == 17u && a[2] == 1u && a[3] == 0x10 && g_field, "UART found NTAG on second probe");
    n = CCMD(a, 50u, "foreign PowerDown", 0xD4, 0x16, 0x10);
    CHECK(n == 3u && !a[2] && g_field, "CDC cannot power down UART's reader");
    n = CCMD(a, 50u, "foreign field off", 0xD4, 0x32, 1, 0);
    CHECK(n == 2u && a[1] == 0x33 && g_field, "CDC field off leaves the UART selection active");
    n = CMD(a, 100u, "UART read", 0xD4, 0x40, 1, 0x30, 4);
    CHECK(n == 19u && !a[2], "UART owns the field opened by the continuation");
    n = CMD(a, 50u, "PowerDown", 0xD4, 0x16, 0x10);
    CHECK(n == 3u && !a[2] && !g_field, "owner PowerDown releases its field");
    host_frame((uint8_t[]){0xD4, 0x60, 0xFF, 1, 0x20}, 5);
    const ev_t *e = next_ev(10u);
    CHECK(e && e->kind == PN_RX_ACK, "UART continuous poll ACK");
    crun(50u);
    CHECK(!g_field, "UART is between attempts after an unmatched NTAG");
    n = CCMD(a, 50u, "field off between attempts", 0xD4, 0x32, 1, 0);
    CHECK(n == 2u && a[1] == 0x33 && g_ev_rd == g_ev_n && pn532_sess_busy(host_link_uart_sess()),
          "foreign field off preserves the paused UART poll");
    n = CCMD(a, 50u, "stale select", 0xD4, 0x54, 1);
    CHECK(n == 3u && a[2] == 0x29 && g_ev_rd == g_ev_n && pn532_sess_busy(host_link_uart_sess()),
          "foreign select leaves UART's next polling period pending");
    n = CCMD(a, 200u, "CDC takes over", 0xD4, 0x60, 1, 1, 0);
    CHECK(n == 17u && a[2] == 1u && g_field, "CDC owns the new selection");
    e = next_ev(50u);
    CHECK(e && e->kind == PN_RX_FRAME && e->n == 3u && e->body[1] == 0x61 && !e->body[2],
          "preempted UART poll reports zero targets");
    crun(160u);
    n = CCMD(a, 100u, "CDC read", 0xD4, 0x40, 1, 0x30, 4);
    CHECK(n == 19u && !a[2] && g_ev_rd == g_ev_n, "preempted poll stays stopped after its old deadline");
}

static void sc_raw_field_owner(void)
{
    uboot(0u, false);
    bw16(RM_A_MODE, RM_MODE_READER);
    bw16(RM_A_RFCONFIG, 0x0101u);
    bw8(RM_A_RFON, 1u);
    crun(10u);
    CHECK(g_field, "I2C register enabled the field");
    uint8_t a[PN532_BODY_MAX];
    uint16_t n = CCMD(a, 50u, "foreign field off", 0xD4, 0x32, 1, 0);
    CHECK(n == 2u && a[1] == 0x33 && g_field, "CDC cannot release a raw I2C field");
    bw16(RM_A_SHORTCUT, RM_SC_PN532KILLER);
    crun(3u);
    CHECK(TUN(a, &n, 0xD4, 0x32, 1, 0) == RM_ST_PN532_DONE && n == 2u && a[1] == 0x33 && !g_field,
          "I2C can release its own field through the PN532 tunnel");
}

static void sc_tg_owners(void)
{
    uboot(0u, false);
    wake_and_sam();
    uint8_t a[PN532_BODY_MAX];
    uint16_t n = CCMD(a, 200u, "CDC InList", 0xD4, 0x4A, 1, 0);
    CHECK(n == 15u && a[2] == 1u && g_field, "CDC selected NTAG");
    tg_wait(false);
    n = CCMD(a, 50u, "old reader status", 0xD4, 4);
    CHECK(n == 6 && !a[3] && !a[4], "local status does not retain the previous reader");
    n = CCMD(a, 50u, "stale raw", 0xD4, 0x42, 0x26);
    CHECK(n == 3 && a[2] == 0x29 && tg_listening, "raw does not seize a live target");
    n = CCMD(a, 50u, "stale READ", 0xD4, 0x40, 1, 0x30, 4);
    CHECK(n == 3u && a[2] == 0x29, "the old reader cannot use its selection");
    n = CCMD(a, 50u, "stale release", 0xD4, 0x52, 1);
    CHECK(n == 3u && a[2] == 0x29, "the old reader cannot release another session");
    n = CCMD(a, 50u, "stale PowerDown", 0xD4, 0x16, 0x10);
    CHECK(n == 3u && !a[2] && tg_listening, "PowerDown cannot stop another port's target");
    n = CCMD(a, 50u, "field off", 0xD4, 0x32, 1, 0);
    CHECK(n == 2u && a[1] == 0x33 && tg_listening, "field-off cannot close another port's passive target");
    n = CCMD(a, 50u, "MaxRetries", 0xD4, 0x32, 5, 0xFF, 1, 2);
    CHECK(n == 2u && a[1] == 0x33 && tg_listening, "reader configuration does not preempt target");
    uint8_t f[PN532_FRAME_MAX];
    mtu_cdc_host_write(f, pn_build_frame(f, tg_init, sizeof tg_init - 1u));
    const ev_t *e = cnext(10u);
    CHECK(e && e->kind == PN_RX_ACK, "malformed TgInit ACK");
    e = cnext(50u);
    CHECK(e && e->kind == PN_RX_ERRFRAME && tg_starts == 1 && tg_stops == 0,
          "malformed TgInit rejected without taking the radio");
    mtu_cdc_host_write(f, pn_build_frame(f, (uint8_t[]){0xD4, 0x4A, 0, 0}, 4));
    e = cnext(10u);
    CHECK(e && e->kind == PN_RX_ACK, "malformed InList ACK");
    e = cnext(50u);
    CHECK(e && e->kind == PN_RX_ERRFRAME && tg_listening, "invalid InList does not take the radio");
    mtu_cdc_host_write(f, pn_build_frame(f, (uint8_t[]){0xD4, 0x60, 1, 0, 0}, 5));
    e = cnext(10u);
    CHECK(e && e->kind == PN_RX_ACK, "malformed InAutoPoll ACK");
    e = cnext(50u);
    CHECK(e && e->kind == PN_RX_ERRFRAME && tg_listening, "invalid InAutoPoll does not take the radio");
    n = CCMD(a, 50u, "Jewel poll", 0xD4, 0x4A, 1, 4);
    CHECK(n == 3u && !a[2] && tg_listening, "unsupported poll needs no radio");
    tg_activate();
    e = next_ev(50u);
    CHECK(e && e->kind == PN_RX_FRAME && e->n == 5u &&
          memcmp(e->body, (uint8_t[]){0xD5, 0x8D, 0, 0x30, 4}, 5) == 0, "UART gets first frame without CRC");
    n = CCMD(a, 50u, "foreign status", 0xD4, 0x8A);
    CHECK(n == 4u && a[1] == 0x8B && !a[2] && !a[3], "target status scoped to UART");
    n = CCMD(a, 50u, "foreign reply", 0xD4, 0x90, 0xEE);
    CHECK(n == 3u && a[2] == 0x29 && tg_sends == 0, "CDC cannot answer on behalf of UART");
    reopen();
    n = CMD(a, 50u, "owner status", 0xD4, 0x8A);
    CHECK(n == 4u && a[1] == 0x8B && a[2] == 1u && !a[3], "UART still active after CDC disconnect");
    n = CMD(a, 50u, "reply", 0xD4, 0x90, 0x90, 0);
    CHECK(n == 3u && a[1] == 0x91 && !a[2] && tg_sends == 1 && tg_tx_len == 2 &&
          tg_tx[0] == 0x90 && !tg_tx[1], "UART response sent once to the external PCD");
    n = CMD(a, 50u, "set marker", 0xD4, 8, 0x63, 5, 0x51);
    CHECK(n == 2, "set a marker before preemption");
    host_frame((uint8_t[]){0xD4, 0x88}, 2);
    e = next_ev(10u);
    CHECK(e && e->kind == PN_RX_ACK, "TgGetInitiatorCommand ACK");
    crun(10u);
    CHECK(g_ev_rd == g_ev_n && tg_listening, "UART awaiting next command");
    n = CCMD(a, 200u, "CDC takes over", 0xD4, 0x4A, 1, 0);
    CHECK(n == 15u && a[2] == 1u && tg_stops == 1 && g_field, "CDC returns to reader mode");
    e = next_ev(50u);
    CHECK(e && e->kind == PN_RX_FRAME && e->n == 3u && e->body[1] == 0x89 && e->body[2] == 1u,
          "preempted UART wait timed out");
    host_send(g_wake, sizeof g_wake);
    crun(20u);
    n = CMD(a, 50u, "check marker", 0xD4, 6, 0x63, 5);
    CHECK(n == 3 && a[2] == 0x51, "HSU wake after takeover preserves CIU configuration");
    n = CMD(a, 50u, "stale TgGetInitiatorCommand", 0xD4, 0x88);
    CHECK(n == 3u && a[2] == 0x29 && g_field, "stale target cannot take the field back");
    n = CCMD(a, 100u, "CDC READ", 0xD4, 0x40, 1, 0x30, 4);
    CHECK(n == 19u && !a[2] && memcmp(a + 3, g_tag.pages[4], 16) == 0, "CDC selection survives HSU wake-up");
    tg_wait(false);
    tg_activate();
    e = next_ev(50u);
    CHECK(e && e->kind == PN_RX_FRAME && e->body[1] == 0x8D && tg_listening, "UART activates again");
    n = CMD(a, 50u, "target InRelease", 0xD4, 0x52, 0);
    CHECK(n == 3u && !a[2] && !tg_listening && tg_stops == 2, "owner InRelease closes target once");

    tg_wait(false);
    tg_activate();
    e = next_ev(50u);
    CHECK(e && e->kind == PN_RX_FRAME && tg_listening, "activate before idle loss");
    iso14a_picc_reset(&tg_air.tags[0].picc);
    crun(10u);
    CHECK(!tg_listening && tg_stops == 3, "target exits between host commands");
    host_send(g_wake, sizeof g_wake);
    crun(10u);
    n = CMD(a, 50u, "marker after idle loss", 0xD4, 6, 0x63, 5);
    CHECK(n == 3 && a[2] == 0x51, "HSU wake after idle loss preserves registers");
    n = CMD(a, 50u, "status after idle loss", 0xD4, 4);
    CHECK(n == 6 && a[2] == PN532_ST_RELEASED && !a[3] && !a[4], "release visible on original port");
}

static void sc_tg_tunnel(void)
{
    uboot(0u, false);
    bw16(RM_A_MODE, RM_MODE_READER);
    crun(3u);
    for (unsigned active = 0; active < 2; active++) {
        bw16(RM_A_SHORTCUT, RM_SC_PN532KILLER);
        crun(3u);
        status_clear();
        bw(RM_A_DATA, tg_init, sizeof tg_init);
        crun(10u);
        CHECK(tg_listening && (br16(RM_A_NFCSTATUS) & RM_ST_BUSY), "I2C tunnel awaiting activation");
        if (active) {
            tg_activate();
            CHECK(poll_done(50u) == RM_ST_PN532_DONE && br16(RM_A_RXLEN) == 5, "I2C activation complete");
            uint8_t rx[5];
            br(RM_A_DATA, rx, sizeof rx);
            CHECK(memcmp(rx, (uint8_t[]){0xD5, 0x8D, 0, 0x30, 4}, sizeof rx) == 0 && tg_listening,
                  "I2C host receives first frame");
        }
        bw16(RM_A_MODE, RM_MODE_READER);
        crun(10u);
        CHECK(!tg_listening && !(br16(RM_A_NFCSTATUS) & RM_ST_BUSY) && rf_status_slot.c0_state == RF_C0_IDLE,
              "leaving the tunnel releases the %s target", active ? "active" : "waiting");
    }
    /* A new target can belong to another port before the old tunnel closes. */
    bw16(RM_A_SHORTCUT, RM_SC_PN532KILLER);
    crun(3u);
    status_clear();
    bw(RM_A_DATA, tg_init, sizeof tg_init);
    crun(10u);
    CHECK(tg_listening && (br16(RM_A_NFCSTATUS) & RM_ST_BUSY), "I2C owns target before CDC takeover");
    tg_wait(true);
    CHECK(poll_done(50u) == RM_ST_PN532_DONE && !br16(RM_A_RXLEN),
          "I2C takeover ends TgInitAsTarget without a false activation");
    bw16(RM_A_MODE, RM_MODE_MF1RD);
    crun(10u);
    CHECK(tg_listening && tg_starts == 4 && tg_stops == 3, "stale I2C close leaves CDC target intact");
    reopen();
    CHECK(!tg_listening && tg_stops == 4, "only CDC can close the new target");
    for (unsigned code = RM_SC_TAGONSNIFF_Q; code <= RM_SC_TAGOFFSNIFF_Q; ++code) {
        bw16(RM_A_SHORTCUT, RM_SC_PN532KILLER);
        crun(3u);
        status_clear();
        bw(RM_A_DATA, tg_init, sizeof tg_init);
        crun(10u);
        CHECK(tg_listening && rf_core1_rm()->tun_target, "target pending before shortcut %u", code);
        if (code == RM_SC_TAGOFFSNIFF_Q) {
            tg_activate();
            CHECK(poll_done(50u) == RM_ST_PN532_DONE, "activation before shortcut %u", code);
            status_clear();
        }
        bw16(RM_A_SHORTCUT, code);
        crun(10u);
        CHECK(!tg_listening && !rf_core1_rm()->tun_target && !rf_core1_rm()->pn532_tunnel &&
              br16(RM_A_NFCSTATUS) == RM_ST_DONE && !br16(RM_A_RXLEN) && !br16(RM_A_MODE),
              "shortcut %u releases I2C target and exits tunnel", code);
    }
}

/* The NFC-F air boundary here is a decoded LEN..data packet without the CRC.
 * Build and parse it with the same command layer as an external reader. */
static const uint8_t tg_f_init[39] = {
    0xD4, 0x8C, 1, 4, 0, 0x11, 0x22, 0x33, 0,
    0x02, 0xFE, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66,   /* IDm */
    0x00, 0xF1, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06,   /* PMm */
    0x12, 0xFC
};

static void tg_f_poll(void)
{
    uint8_t q[6], r[FELICA_PKT_MAX], idm[8], pmm[8], sc[2];
    CHECK(tg_listening && pn532_target_felica_enabled(), "NFC-F discovery enabled");
    felica_cmd_build_poll(0xAB, 0xCD, 1, 0, q);
    CHECK(!pn532_target_felica_frame(q, r), "unrelated System Code stays silent");
    felica_cmd_build_poll(0xFF, 0xFF, 1, 0, q);
    int len = pn532_target_felica_frame(q, r);
    CHECK(len == 20 && !felica_cmd_parse_poll(r, len, idm, pmm) &&
          !memcmp(idm, tg_f_init + 9, 8) && !memcmp(pmm, tg_f_init + 17, 8) &&
          !felica_cmd_poll_sc(r, len, sc) && !memcmp(sc, tg_f_init + 25, 2),
          "wildcard poll returns IDm, PMm and System Code in air order");
    felica_cmd_build_poll(0x12, 0xFC, 0, 0, q);
    len = pn532_target_felica_frame(q, r);
    CHECK(len == 18 && r[0] == 18 && r[1] == 1 && !memcmp(r + 2, tg_f_init + 9, 16),
          "second Polling returns only IDm and PMm");
    crun(3u);
    CHECK(g_cev_rd == g_cev_n && g_ev_rd == g_ev_n && tg_listening,
          "Polling alone does not complete TgInitAsTarget");
}

static void tg_f_first(void)
{
    uint8_t q[10], r[FELICA_PKT_MAX];
    felica_cmd_build_rsc(tg_f_init + 9, q);
    q[9] ^= 1u;
    CHECK(!pn532_target_felica_frame(q, r), "Request System Code for a different IDm stays silent");
    crun(2u);
    CHECK(g_cev_rd == g_cev_n && g_ev_rd == g_ev_n && tg_listening, "foreign IDm cannot activate");
    q[9] ^= 1u;
    CHECK(!pn532_target_felica_frame(q, r), "Request System Code waits for host reply");
}

static void sc_tg_felica(void)
{
    uboot(0u, false);
    wake_and_sam();
    tg_wait_for(false, tg_f_init, sizeof tg_f_init);
    tg_f_poll();
    tg_f_first();
    const ev_t *e = next_ev(50u);
    CHECK(e && e->kind == PN_RX_FRAME && e->n == 13 &&
          !memcmp(e->body, (uint8_t[]){0xD5, 0x8D, 0x12, 10, 0x0C}, 5) &&
          !memcmp(e->body + 5, tg_f_init + 9, 8), "UART activated at 212 kbit/s, command LEN included");
    uint8_t a[PN532_BODY_MAX], sc[2];
    uint16_t n = CMD(a, 50u, "212F target status", 0xD4, 0x8A);
    CHECK(n == 4 && !memcmp(a, (uint8_t[]){0xD5, 0x8B, 1, 0x11}, 4), "212 kbit/s both directions");
    const uint8_t rsp[] = {0xD4, 0x90, 13, 0x0D, 0x02, 0xFE, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 1, 0x12, 0xFC};
    n = ccmd(rsp, sizeof rsp, a, 50u, "foreign FeliCa response");
    CHECK(n == 3 && a[2] == 0x29 && !tg_sends, "only UART can reply");
    reopen();
    n = cmd(rsp, sizeof rsp, a, 50u, "Request System Code response");
    CHECK(n == 3 && a[1] == 0x91 && !a[2] && tg_sends == 1 && tg_tx_len == 13 &&
          !memcmp(tg_tx, rsp + 2, 13) && felica_cmd_parse_rsc(tg_tx, tg_tx_len, sc, 1) == 1 &&
          !memcmp(sc, tg_f_init + 25, 2), "reader parses host response after unrelated DTR change");

    n = CMD(a, 50u, "set marker", 0xD4, 8, 0x63, 5, 0x51);
    CHECK(n == 2, "set a marker before preemption");
    host_frame((uint8_t[]){0xD4, 0x88}, 2);
    e = next_ev(10u);
    CHECK(e && e->kind == PN_RX_ACK, "TgGetInitiatorCommand ACK");
    uint8_t q[FELICA_CMD_FRAME_MAX], r[FELICA_PKT_MAX];
    const int len = felica_cmd_build_read(tg_f_init + 9, FELICA_SVC_RO, (uint8_t[]){0,1,2,3}, 4, q);
    CHECK(len == 22 && !pn532_target_felica_frame(q, r), "external reader requests four blocks");
    e = next_ev(50u);
    CHECK(e && e->kind == PN_RX_FRAME && e->n == 25 &&
          !memcmp(e->body, (uint8_t[]){0xD5, 0x89, 0}, 3) && !memcmp(e->body + 3, q, 22),
          "next NFC-F command reaches the same UART host");
    uint8_t blocks[2 + 13 + 64] = {0xD4, 0x90, 77, 7};
    memcpy(blocks + 4, tg_f_init + 9, 8);
    blocks[14] = 4;
    for (unsigned i = 0; i < 64; i++) blocks[15 + i] = (uint8_t)(i * 7u);
    n = cmd(blocks, sizeof blocks, a, 50u, "four-block response");
    uint8_t sf1, sf2;
    CHECK(n == 3 && !a[2] && tg_sends == 2 && tg_tx_len == 77 &&
          !felica_cmd_parse_read(tg_tx, tg_tx_len, 4, r, &sf1, &sf2) && !sf1 && !sf2 &&
          !memcmp(r, blocks + 15, 64), "212F response exceeds the NFC-A frame size");
    host_send(g_wake, sizeof g_wake);
    crun(20u);
    CHECK(!tg_listening && tg_stops == 1 && !pn532_target_running(), "HSU wake releases active 212F");
}

static void sc_tg_f_switch(void)
{
    uboot(0u, false);
    tg_wait_for(true, tg_f_init, sizeof tg_f_init);
    tg_f_poll();
    uint8_t ack[PN532_ACK_LEN];
    mtu_cdc_host_write(ack, pn_build_ack(ack));
    crun(10u);
    CHECK(g_cev_rd == g_cev_n && !tg_listening && tg_stops == 1 && !pn532_target_running(),
          "CDC ACK abort after Polling releases discovery without a late reply");

    bw16(RM_A_MODE, RM_MODE_READER);
    crun(3u);
    bw16(RM_A_SHORTCUT, RM_SC_PN532KILLER);
    crun(3u);
    status_clear();
    bw(RM_A_DATA, tg_f_init, sizeof tg_f_init);
    crun(10u);
    tg_f_poll();
    CHECK(br16(RM_A_NFCSTATUS) & RM_ST_BUSY, "I2C TgInitAsTarget still pending after Polling");
    tg_f_first();
    CHECK(poll_done(50u) == RM_ST_PN532_DONE && br16(RM_A_RXLEN) == 13,
          "I2C receives activation after the first proprietary command");
    uint8_t rx[13];
    br(RM_A_DATA, rx, sizeof rx);
    CHECK(!memcmp(rx, (uint8_t[]){0xD5, 0x8D, 0x12, 10, 0x0C}, 5) &&
          !memcmp(rx + 5, tg_f_init + 9, 8), "I2C receives complete 212F command");

    tg_wait(true);
    CHECK(tg_starts == 3 && tg_stops == 2 && !pn532_target_felica_enabled(),
          "CDC NFC-A discovery replaces I2C NFC-F");
    bw16(RM_A_MODE, RM_MODE_READER);
    crun(10u);
    CHECK(tg_listening && tg_stops == 2 && !tg_sends, "stale I2C close preserves new target");
    tg_activate();
    const ev_t *e = cnext(50u);
    CHECK(e && e->kind == PN_RX_FRAME && e->n == 5 &&
          !memcmp(e->body, (uint8_t[]){0xD5, 0x8D, 0, 0x30, 4}, 5), "CDC receives only the NFC-A request");
    uint8_t a[PN532_BODY_MAX];
    const uint16_t n = CCMD(a, 50u, "106A status", 0xD4, 0x8A);
    CHECK(n == 4 && a[2] == 1 && !a[3], "activation rate returns to 106 kbit/s");

    tg_wait_for(true, tg_f_init, sizeof tg_f_init);
    tg_f_poll();
    tg_f_first();
    e = cnext(50u);
    CHECK(e && e->kind == PN_RX_FRAME && e->n == 13 && e->body[2] == 0x12,
          "same link switches from NFC-A back to NFC-F");
    reopen();
    CHECK(tg_starts == 4 && tg_stops == 4 && !tg_listening && !tg_sends,
          "DTR releases the active NFC-F session exactly once");
}

/* every key BY NAME against its field; the struct gets distinct values first */
static uint32_t g_pv = 0x9E3779B9u;
static uint32_t pv(void)
{
    g_pv = g_pv * 1664525u + 1013904223u;
    return g_pv >> 1;                           /* < 2^31, never 0 in practice */
}
#define POKE(s, f) (s)->f = pv();
#define CMPF(grp, s, f) CHECK(sval(grp, #f) == (int64_t)(s)->f, "%s %s=%d, field %u", grp, #f, \
    (int)sval(grp, #f), (unsigned)(s)->f);
#define I2C_F(X) X(calls) X(passes) X(rx) X(tx) X(stops) X(stop_commits) X(stale_stops) X(late_commits) X(aborts) \
    X(overruns) X(host_notes)
#define UART_F(X) X(rx_bytes) X(tx_bytes) X(overruns) X(err_oe) X(err_be) X(err_pe) X(err_fe) X(tx_refused) \
    X(tx_frames) X(reloads) X(tx_log_cut)
#define HL_F(X) X(rx_bytes) X(rx_dropped) X(rx_errors) X(overruns) X(baud_switches) X(log_bytes) X(log_dropped) \
    X(log_cut) X(i2c_notes)
#define MSC_F(X) X(reads) X(writes) X(write_waits) X(flush_posts) X(flush_ok) X(flush_err) X(flush_drop) \
    X(idle_flushes) X(syncs) X(sync_fail) X(ejects) X(ua) X(not_ready) X(formats) X(post_full) X(fenced)
#define PARK_F(X) X(parks) X(releases) X(svc_calls) X(discarded) X(timeouts)
#define FLASH_F(X) X(ops) X(lockouts) X(verify_fail) X(refused)
#define STORE_F(X) X(ops) X(errors) X(slot_programs) X(settings_saves) X(flushes) X(flushes_jrnl) X(formats) \
    X(boots) X(torn_reads) X(replays) X(file_reads) X(file_programs) X(file_dirty)
#define SNIFF_F(X) X(starts) X(stops) X(overruns) X(idle_restarts) X(rearms) X(auths) X(auth_lost) X(default_card)
#define SDEC_F(X) X(r_frames) X(t_frames) X(r_err) X(t_err) X(t_coll) X(t_noframe) X(r_noframe) X(restarts) \
    X(env_words) X(pw_words)
#define CORE1_F(X) X(steps) X(ticks) X(feeds) X(starve) X(rsp) X(log_bytes) X(fat_holds) X(waits) X(deferred)
#define CDC_F(X) X(rx_bytes) X(tx_bytes) X(tx_dropped) X(lines) X(cmds) X(errs) X(disconnects) X(log_bytes) \
    X(log_dropped)
#define DISP_F(X) X(iters) X(reqs) X(aborted) X(rejected) X(deferred) X(cont_started) X(cont_steps) \
    X(cont_finished) X(cont_aborted) X(chunks) X(sess_started) X(sess_stopped) X(sess_paused) X(idles) X(alarm_armed)
#define COUNT1(f) + 1
static void sc_stats_map(void)
{
    g_wd_reason = 1u;                           /* the previous boot's armed watchdog bit (NFR-4 starvation) */
    g_wd_scratch4 = WD_NON_REBOOT_MAGIC;
    uboot(0u, false);
    run_ms(5u);
    /* the stable groups: nothing touches them while the dump prints (no I2C / UART / MSC traffic) */
    rf_i2c_stats_t *i2 = (rf_i2c_stats_t *)(uintptr_t)rf_i2c_slave_stats();
    rf_uart_host_stats_t *ua = (rf_uart_host_stats_t *)(uintptr_t)rf_uart_host_stats();
    host_link_stats_t *hl = (host_link_stats_t *)(uintptr_t)host_link_stats();
    usb_msc_stats_t *ms = (usb_msc_stats_t *)(uintptr_t)usb_msc_stats();
#define X(f) POKE(i2, f)
    I2C_F(X)
#undef X
#define X(f) POKE(ua, f)
    UART_F(X)                                   /* baud stays: the harness's TX shifter runs on it */
#undef X
#define X(f) POKE(hl, f)
    HL_F(X)
#undef X
    hl->uart_up = 1u;                           /* flags: 0 / 1 (the auto transport's start) */
    hl->usb_only = 0u;
    hl->i2c_off = 1u;
#define X(f) POKE(ms, f)
    MSC_F(X)
#undef X
#define X(f) POKE(&g_ps, f)
    PARK_F(X)
#undef X
#define X(f) POKE(&g_fs, f)
    FLASH_F(X)
#undef X
#define X(f) POKE(&g_ss, f)
    STORE_F(X)
#undef X
#define X(f) POKE(&g_sn, f)
    SNIFF_F(X)
#undef X
#define X(f) POKE(&g_sd, f)
    SDEC_F(X)
#undef X
    /* S7b's stack readout (D-S7.1): core0 painted up to 128 B below its "SP", core1 whole; used 700 / 1500 B */
    const uintptr_t t0a = (uintptr_t)&g_stk0[4096u / 4u], t1a = (uintptr_t)&g_stk1[8192u / 4u];
    CHECK(rf_stack_paint_core(0u, (uintptr_t)g_stk0, t0a, t0a - 128u) == 4096u - 32u - 128u &&
              rf_stack_paint_core(1u, (uintptr_t)g_stk1, t1a, t1a) == 8192u - 32u, "stacks painted");
    stk_touch(g_stk0, 4096u / 4u, 700u);
    stk_touch(g_stk1, 8192u / 4u, 1500u);
    rm_t *rm = (rm_t *)(uintptr_t)rf_core1_rm();
    rm->dropped = 0x43210u;
    rm->lost = 0x12345u;
    const uint32_t steps0 = rf_core1_stats()->steps, cdc_cmds0 = usb_cdc_stats()->cmds;
    const rf_dispatch_stats_t d0 = *rf_dispatch_stats();
    CHECK(stats_dump(), "/stats");
    const rf_dispatch_stats_t d1 = *rf_dispatch_stats();
#define X(f) CMPF("i2c", i2, f)
    I2C_F(X)
#undef X
#define X(f) CMPF("uart", ua, f)
    UART_F(X)
    X(baud)
#undef X
#define X(f) CMPF("hlink", hl, f)
    HL_F(X)
    X(uart_up) X(usb_only) X(i2c_off)
#undef X
#define X(f) CMPF("msc", ms, f)
    MSC_F(X)
#undef X
#define X(f) CMPF("park", &g_ps, f)
    PARK_F(X)
#undef X
#define X(f) CMPF("flash", &g_fs, f)
    FLASH_F(X)
#undef X
#define X(f) CMPF("store", &g_ss, f)
    STORE_F(X)
#undef X
#define X(f) CMPF("sniff", &g_sn, f)
    SNIFF_F(X)
#undef X
#define X(f) CMPF("sdec", &g_sd, f)
    SDEC_F(X)
#undef X
    CMPF("regmap", rm, dropped)
    CMPF("regmap", rm, lost)
    CHECK(sval("log", "dropped") == (int64_t)rf_log_dropped(), "log dropped");
    rf_stack_stats_t sk;
    rf_stack_stats(&sk);
    CHECK(sval("stack", "c0_used") == 700 && sval("stack", "c0_size") == 4064 && sval("stack", "c0_painted") == 3936 &&
              sval("stack", "c1_used") == 1500 && sval("stack", "c1_size") == 8160 && sval("stack", "c1_painted") == 8160,
          "stack: c0 700 / 4064 / 3936, c1 1500 / 8160 / 8160 (%s)", stats_line("stack") ? g_line : "no line");
    CHECK(sval("stack", "c0_used") == (int64_t)sk.core[0].used && sval("stack", "c0_size") == (int64_t)sk.core[0].size &&
              sval("stack", "c0_painted") == (int64_t)sk.core[0].painted &&
              sval("stack", "c1_used") == (int64_t)sk.core[1].used && sval("stack", "c1_size") == (int64_t)sk.core[1].size &&
              sval("stack", "c1_painted") == (int64_t)sk.core[1].painted, "stack = rf_stack_stats field by field");
    CHECK(sval("sys", "wd_reboot") == 1 && sval("sys", "wd_any") == 1, "sys wd_reboot=1 wd_any=1 (starvation)");
    /* the live groups: every key present, values between before and after */
#define X(f) CHECK(sval("disp", #f) >= (int64_t)d0.f && sval("disp", #f) <= (int64_t)d1.f, "disp %s=%d in [%u, %u]", \
    #f, (int)sval("disp", #f), (unsigned)d0.f, (unsigned)d1.f);
    DISP_F(X)
#undef X
    CHECK(sval("disp", "reqs") == (int64_t)d0.reqs + 1, "disp reqs: the STATS op counted before the copy");
#define X(f) CHECK(sval("core1", #f) >= 0, "core1 %s present", #f);
    CORE1_F(X)
#undef X
#define X(f) CHECK(sval("cdc", #f) >= 0, "cdc %s present", #f);
    CDC_F(X)
#undef X
    CHECK(sval("core1", "steps") >= (int64_t)steps0 && sval("cdc", "cmds") == (int64_t)cdc_cmds0 + 1,
          "core1 steps, cdc cmds (the /stats line)");
    /* exactly the keys: no extra / missing key in any group */
    CHECK(keys_in("disp") == 0 DISP_F(COUNT1) && keys_in("flash") == 0 FLASH_F(COUNT1) &&
              keys_in("store") == 0 STORE_F(COUNT1) && keys_in("sniff") == 0 SNIFF_F(COUNT1) &&
              keys_in("sdec") == 0 SDEC_F(COUNT1) && keys_in("reader") == 16u &&
              keys_in("tag") == 21u && keys_in("tagrssi") == 7u &&
              keys_in("sys") == 6u && keys_in("core1") == 0 CORE1_F(COUNT1) &&
              keys_in("i2c") == 0 I2C_F(COUNT1) && keys_in("regmap") == 2u && keys_in("uart") == 1 UART_F(COUNT1) &&
              keys_in("hlink") == 3 HL_F(COUNT1) && keys_in("cdc") == 0 CDC_F(COUNT1) &&
              keys_in("msc") == 0 MSC_F(COUNT1) && keys_in("park") == 0 PARK_F(COUNT1) && keys_in("log") == 1u &&
              keys_in("stack") == 6u,
          "every group has exactly its keys");
    /* Exactly one echo, then core0's groups, core1's, S7b's stack group and the end. */
    static const char *const order[] = { "/stats\r\n",
                                         "/stats disp ", "/stats flash ", "/stats store ", "/stats sniff ",
                                         "/stats sdec ", "/stats reader ", "/stats tag ", "/stats tagrssi ", "/stats sys ",
                                         "/stats core1 ", "/stats i2c ",
                                         "/stats regmap ", "/stats uart ", "/stats hlink ", "/stats cdc ",
                                         "/stats msc ", "/stats park ", "/stats log ", "/stats stack ",
                                         "/stats end\r\n" };
    const char *p = &g_ctext[g_dump_from];
    bool ok = true;
    for (unsigned i = 0; ok && i < sizeof order / sizeof order[0]; i++) {
        ok = strncmp(p, order[i], strlen(order[i])) == 0;
        const char *e = strstr(p, "\r\n");
        p = e != (const char *)0 ? e + 2 : p;
    }
    CHECK(ok && *p == 0, "echo and 20 response lines in order\n%s", &g_ctext[g_dump_from]);
    CHECK(usb_cdc_stats()->tx_dropped == 0u, "nothing dropped");
    /* read at print time: a deeper core1 use shows in the next dump, core0 unchanged */
    stk_touch(g_stk1, 8192u / 4u, 3000u);
    CHECK(stats_dump(), "/stats again");
    CHECK(sval("stack", "c1_used") == 3000 && sval("stack", "c0_used") == 700, "stack: c1 high-water 3000 now (%s)",
          stats_line("stack") ? g_line : "no line");

    /* Each advertised group can also be addressed individually. Check the
     * real descriptor tables, including the optional stack hook and core0. */
    for (unsigned i = 1u; i + 1u < sizeof order / sizeof order[0]; i++) {
        char query[40];
        const size_t len = strlen(order[i]);
        (void)snprintf(query, sizeof query, "%.*s\r\n", (int)len - 1, order[i]);
        const uint32_t start = g_ctext_n;
        cline(query);
        crun(30u);
        g_ctext[g_ctext_n] = 0;
        const char *reply = &g_ctext[start];
        const bool echoed = strncmp(reply, query, strlen(query)) == 0;
        const char *data = echoed ? reply + strlen(query) : reply;
        const char *end = strstr(data, "\r\n");
        CHECK(echoed && !strncmp(data, order[i], len) && end && end > data + len &&
              !strcmp(end, "\r\n/stats end\r\n"), "single group %s gave [%s]", order[i], reply);
    }
    CHECK(!usb_cdc_stats()->tx_dropped, "no bytes lost querying all groups individually");
}

/* the reset cause after a deliberate watchdog reset (review fix, D-S7c.7): /reboot's watchdog_reboot(0, 0, ..)
 * (and the bootrom's UF2 / picotool reboot) leave SCRATCH4 without the non-reboot magic; this boot's
 * watchdog_enable writes it back, so a read at /stats time (reason TIMER, magic set) would say starvation */
static void sc_wd_cause(void)
{
    g_wd_reason = 1u;
    g_wd_scratch4 = 0u;
    uboot(0u, false);
    CHECK(rf_stats_host_wd_enable_caused_reboot(), "model: at /stats time the live SDK read says 1");
    CHECK(stats_dump(), "/stats");
    CHECK(sval("sys", "wd_reboot") == 0 && sval("sys", "wd_any") == 1,
          "/reboot / UF2: wd_reboot=0 (no starvation), wd_any=1 (wd_reboot %d, wd_any %d)",
          (int)sval("sys", "wd_reboot"), (int)sval("sys", "wd_any"));
}

/* the real core0 hook's guard (review fix): a lent buffer one byte short of rf_stats_c0_t, and NULL, are
 * rejected through the real dispatcher with nothing written (the copy is 204 B: a weaker guard overruns) */
static bool stats_post(void *p, uint32_t size, rf_rsp_t *out)
{
    rf_req_t rq = { (uint8_t)RF_OP_STATS, (uint8_t)RF_SRC_CDC, rf_mb_next_seq(RF_SRC_CDC), { size, 0u, 0u }, p };
    if (!rf_mb_req_push(RF_LANE_REQ, &rq)) return false;
    for (unsigned i = 0; i < 16u; i++) {        /* core0 alone: core1 does not step, so it cannot take the answer */
        (void)rf_dispatch_iter();
        while (rf_mb_rsp_pop(out))
            if (out->op == (uint8_t)RF_OP_STATS && out->seq == rq.seq) return true;
    }
    return false;
}
static void sc_stats_guard(void)
{
    uboot(0u, false);
    run_ms(5u);
    static uint8_t buf[sizeof(rf_stats_c0_t) + 32u];
    memset(buf, 0xA5, sizeof buf);
    CHECK(rf_hook_stats_c0(buf, (uint32_t)sizeof(rf_stats_c0_t) - 1u) == 0u &&
              rf_hook_stats_c0((void *)0, (uint32_t)sizeof(rf_stats_c0_t)) == 0u, "hook: short / NULL -> 0");
    rf_rsp_t r;
    memset(&r, 0, sizeof r);
    const bool got = stats_post(buf, (uint32_t)sizeof(rf_stats_c0_t) - 1u, &r);
    CHECK(got && r.rc == (int32_t)RF_RC_REJECTED && r.rx_len == 0u, "STATS, buffer 1 B short: rejected (rc %d)",
          (int)r.rc);
    bool clean = true;
    for (unsigned i = 0; i < sizeof buf; i++) clean = clean && buf[i] == 0xA5u;
    CHECK(clean, "nothing written into or past the short buffer");
    memset(&r, 0, sizeof r);
    CHECK(stats_post((void *)0, (uint32_t)sizeof(rf_stats_c0_t), &r) && r.rc == (int32_t)RF_RC_REJECTED &&
              r.rx_len == 0u, "STATS, NULL buffer: rejected (rc %d)", (int)r.rc);
    memset(&r, 0, sizeof r);
    CHECK(stats_post(buf, (uint32_t)sizeof(rf_stats_c0_t), &r) && r.rc == (int32_t)sizeof(rf_stats_c0_t) &&
              ((const rf_stats_c0_t *)(const void *)buf)->magic == RF_STATS_C0_MAGIC &&
              buf[sizeof(rf_stats_c0_t)] == 0xA5u, "STATS, exact size: filled, the canary after it intact (rc %d)",
          (int)r.rc);
    crun(20u);
    CHECK(stats_dump(), "/stats still works afterwards");
}

#if RF2040_AIME_CMD
#include "aime_usb.h"
/* CDC through the dispatcher, the real MF1 executor and an in-memory test card. */
static void sc_aime_mf1(void)
{
    uboot(0u, true);
    const uint8_t key[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
    uint8_t card[] = { 1, 0x10, 4, 0, 0, 0, 0 };
    uint8_t block[] = { 0, 0, 0, 0, 4 };
    memcpy(card + 3, g_muid, 4);
    memcpy(block, g_muid, 4);
    acheck(AIME_CMD_SET_KEY_A, key, 6, 0, NULL, 0);
    acheck(AIME_CMD_RADIO_ON, NULL, 0, 0, NULL, 0);
    acheck(AIME_CMD_POLL, NULL, 0, 0, card, sizeof card);
    acheck(AIME_CMD_MIFARE_SELECT, g_muid, 4, 0, NULL, 0);
    acheck(AIME_CMD_AUTH_A, block, 5, 0, NULL, 0);
    acheck(AIME_CMD_MIFARE_READ, block, 5, 0, g_mcard.blocks[4], 16);
    CHECK(g_mf1_act >= 2u && g_field, "Aime activated the test card through rf_mf1_exec");

    reopen();
    CHECK(!g_field, "closing Aime turns off its field");
    acheck(AIME_CMD_RADIO_ON, NULL, 0, 0, NULL, 0);
    acheck(AIME_CMD_MIFARE_SELECT, g_muid, 4, 0, NULL, 0);
    const unsigned calls = g_mf1_calls;
    acheck(AIME_CMD_AUTH_A, block, 5, AIME_STATUS_CARD_ERR, NULL, 0);
    CHECK(g_mf1_calls == calls, "DTR cleared the supplied key before any RF attempt");
    acheck(AIME_CMD_SET_KEY_A, key, 6, 0, NULL, 0);
    acheck(AIME_CMD_AUTH_A, block, 5, 0, NULL, 0);
    mf1_inlist(false, "interleaved UART");
    acheck(AIME_CMD_MIFARE_READ, block, 5, AIME_STATUS_CARD_ERR, NULL, 0);
    CHECK(g_field, "a stale Aime read leaves the UART field alone");
    acheck(AIME_CMD_RADIO_OFF, NULL, 0, 0, NULL, 0);
    CHECK(g_field, "a stale Aime radio-off cannot release a newer UART field");
    reopen();
    CHECK(g_field, "Aime close leaves the UART field alone");
}
#endif

/* ================================================================ main */
typedef struct { const char *name; void (*fn)(void); } asc_t;
static const asc_t g_asc[] = {
#if RF2040_AIME_CMD
    { "aime_mf1", sc_aime_mf1 },
#endif
    { "three_hosts", sc_three_hosts }, { "uart_cdc", sc_uart_cdc }, { "ntag_cdc", sc_ntag_cdc },
    { "autopoll_owners", sc_autopoll_owners }, { "raw_field_owner", sc_raw_field_owner },
    { "tg_abort", sc_tg_abort }, { "tg_owners", sc_tg_owners }, { "tg_tunnel", sc_tg_tunnel },
    { "tg_felica", sc_tg_felica }, { "tg_f_switch", sc_tg_f_switch },
    { "stats_map", sc_stats_map }, { "wd_cause", sc_wd_cause }, { "stats_guard", sc_stats_guard },
};

/* host_both's scenarios with the USB stack linked and the port closed (mtu_reset: no host) */
static const sc_t *g_hb;
static void run_hb(void)
{
    mtu_reset();
    g_hb->fn();
}
int main(int argc, char **argv)
{
    int fails = 0;
    const unsigned na = sizeof g_asc / sizeof g_asc[0], nb = sizeof g_sc / sizeof g_sc[0];
    for (unsigned i = 0; i < na + nb; i++) {
        const char *name = i < na ? g_asc[i].name : g_sc[i - na].name;
        if (argc > 1 && strcmp(argv[1], name) != 0) continue;
        fflush(stdout);
        const pid_t p = fork();
        if (p == 0) {
            if (i < na) g_asc[i].fn();
            else { g_hb = &g_sc[i - na]; run_hb(); }
            printf("  %-11s %d checks, %d failures\n", name, g_checks, g_fail);
            fflush(stdout);
            _exit(g_fail > 100 ? 100 : g_fail);
        }
        int st = 0;
        (void)waitpid(p, &st, 0);
        if (!WIFEXITED(st)) {
            printf("  %s: crashed (status %d)\n", name, st);
            fails++;
        } else {
            fails += WEXITSTATUS(st);
        }
    }
    printf("fwtest_app_e2e: %d failures\n", fails);
    return fails != 0;
}

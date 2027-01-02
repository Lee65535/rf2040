// SPDX-License-Identifier: MIT
/* fwtest_usb_cdc (docs/m3-design.md §6.4, §6.5, §6.6, §11 S5; D-S4.10, D-S4.12, D-M2; M3-S5).
 *
 * The CDC PN532 session and console through the REAL path, on fwtest_pn532_uart's whole-system harness
 * (this file includes it with FWTEST_USB: same virtual clock, UART / DMA model, 14A air with an NTAG215,
 * real host_link / uart_host / pn532 session / rf_core1 / rf_dispatch / rf_pn532_be / rf_reader), plus
 * the real src/host/usb_app.c, usb_cdc.c, usb_msc.c, usb_desc.c over the mock TinyUSB (mock_tusb.c):
 *   CDC host bytes -> mock TinyUSB FIFO -> usb_cdc (console / pn532_sess src CDC, hsu false) ->
 *   rf_mailbox -> core0 -> rf_pn532_be -> air -> rsp -> rf_core1 (rf_hook_host_rsp -> rf_hook_cdc_rsp)
 *   -> usb_cdc -> TX ring -> mock FIFO -> the host's parser.
 * Scenarios (each fork()ed):
 *   cdc_pn532    libnfc-style over CDC: GetFirmwareVersion, SAMConfiguration, RFConfiguration,
 *                InListPassiveTarget (NTAG215 from the air), InDataExchange READ; ACK first; a CDC frame
 *                never locks the host link (§6.4: CDC is not an rf_transport_t), the I2C slave stays on
 *   pn_handoff   a CDC ISO-DEP target survives UART MaxRetries, resets on UART InList and survives CDC close
 *   console      before the first frame: /ver, /set, /err for unknown / too long, /sniff (no sniff
 *                session: "sniff off"; the record lines: fwtest_sniff.c), /format refused while mounted, /log on: the rf_log drain mirrored with
 *                "# " (and still on the UART while the §6.6 drain is on); after the first frame console
 *                lines go to the frame parser; a DTR edge re-enables the console and turns the mirror off
 *   words        FeLeeCa-style command and status lines, editing, optional slash, DTR and old prefixes
 *   echo         interactive echo, visual erasure, CRLF, PN532 wake ambiguity and reconnects
 *   words_tx     pipelined replies under backpressure, info reflecting core0's published mode
 *   msc          console /msc: shows the state; /msc toggle hides the MSC interface (CDC-only
 *                descriptor, pull-up drop and re-attach); CDC still answers after the host
 *                re-enumerates; idempotent /msc off; malformed /err; /msc on restores the full
 *                descriptor; /msc toggle flips back
 *   pending      partial log output and an old /sniff reply cannot interfere with a status line
 *   binary       fragmented first PN532 frame containing text commands, including after unfinished text
 *   binary_aime  same hazard inside Aime frames, with the optional protocol enabled and disabled
 *   lock_uart    a UART host locks the link (UART drain off): the CDC session still works, interleaved
 *                with the UART session (both answered, own sequences); /log mirrors (the only sink)
 *   rgb          /rgb colour, off, self-test and malformed argument cases, with the LED HAL counted
 *                through the harness stubs
 *   lock_i2c     an I2C trigger locks I2C: a mirror turned on before stops; CDC frames still answered;
 *                /log refused ("log off i2c"), the
 *                text stays for the LogPort (D-S4.12 ruling: the LogPort owns rf_log under an I2C lock)
 *   disconnect   InListPassiveTarget with MaxRetries 0xFF and no card over CDC; DTR drop: the in-flight
 *                command aborted and orphaned (no reply after re-open), the field switched off, the next
 *                command answered; bytes for a closed port are dropped, never block
 *   reboot       reset, boot and the native equivalents: MSC sync, answer, then the reboot hook
 *   sniff_tx     /sniff with a host that stops reading (pipelined /sniff lines, also with the /log mirror
 *                writing): every record delivered exactly once in order or still in the ring, no line
 *                dropped; a fetch outstanding while core0 is busy and the mirror writes: its answer still
 *                fits (M3-S6 review round 2, D-S6.19)
 *   stats        /stats (M3-S7c): the dump's text with fake core1 groups and S7b's hook, the backpressure of
 *                a host that stops reading, DTR drops while waiting / printing, "stats busy"
 *   uart_libnfc  fwtest_pn532_uart's libnfc scenario with the USB code linked and a CDC host attached
 *   reader*      (fwtest_usb_reader: RF2040_READER_CMD with tests/host/fake_reader_cmd.c, docs/reader-console.md
 *                §5) `reader` lines end to end: reply bytes, local replies, the job wiped, info / help; a paced
 *                reply across TX backpressure and the typed-ahead lines after it; the mirror and an
 *                outstanding answer; DTR mid-step / between steps; a PN532 lock with a session; the host-link
 *                owner refusal and force; the emulation restart rule. Every scenario above runs in it too.
 *   rd_*         (fwtest_usb_reader_real / fwtest_usb_aime_reader: the REAL src/host/reader_cmd.c instead of the
 *                double, FWTEST_READER_REAL; docs/reader-console.md §5 integration) `reader` lines end to end to
 *                the air models, every reply byte compared with text built from the models' memory and the dump
 *                CRCs with an independent bitwise CRC-16/CCITT-FALSE: rd_ntag (closed, open, poll, upage,
 *                udump 16 / 135 paced over 34 steps and across backpressure, not-mifare / no-card / not-felica,
 *                close), rd_binary (first PN532 command after a live console poll: MaxRetries or InList),
 *                rd_uart (a UART PN532 host's InList takes the front end: reader-closed, busy owner=uart,
 *                the close leaves the UART host's field, force), rd_dtr (DTR between steps and with a step
 *                outstanding mid udump 135: no stray text, field off, the next commands work), rd_felica
 *                (airfelica Lite-S: poll, fpoll, fblk both forms, fread with SC, fsys), rd_iso14b (air14b: the
 *                iso14b poll line), rd_iso15693 (air15693: vinv one / two tags, vinfo, vblk with a refused block,
 *                vdump 28 blocks paced, collision, no-card), rd_aime (Aime lock with a session open: the close
 *                ahead of the Aime request, no restart; the Aime variant only). Every scenario above runs too. */
#define FWTEST_USB 1
#include "fwtest_pn532_uart.c"

#include "mock_tusb.h"
#include "usb_app.h"
#include "usb_desc.h"
#include "rf_flash.h"
#include "pn532_target.h"
#include "sniff_rec.h"
#include "rf_stats.h"
#include "rf2040_version.h"
#include "rf2040_carrier.h"   /* RF_CARRIER_NAME: the info line names the carrier */

#if RF2040_CARRIER_V1_0_0
/* Observe the real reader policy on the Zero USB harness. The separate
 * front-end test checks the GPIO operations and normalized input. */
static bool g_bias_high, g_held_leds, g_rx_stuck;
#include "mock_v1_0_0_budget.h"
void rf_capture_polarity(bool high) { g_bias_high = high; }
bool rf_capture_idle(void) { return !g_rx_stuck; }
bool rf_leds_reader_hold(bool on) { g_held_leds = on; return true; }
#endif

/* usb_msc.c reads the volume through rf_flash_ptr */
static uint8_t g_fl[RF_FLASH_SIZE_MIN];
uint8_t *rf_flash_host_mem = g_fl;

/* M3-S7c /stats: the core1 groups are fakes here (rf_stats_c1.c reads modules this image does not link;
 * fwtest_app_e2e runs the real one): g_fake_n groups "f00".. of 16 keys "counter_k_00".. (a 396 B line at
 * the worst case) with values 1000 * group + key; and S7b's hook with a "stack" group and an oversized one (skipped). core0's snapshot:
 * fwtest_pn532_uart's rf_hook_stats_c0 refuses (0) -> "stats c0 none". */
static unsigned g_fake_n;
static char g_fake_key[16][24];
static const char *g_fake_kp[16];
static char g_fake_name[40][16];
static rf_stats_grp_t g_fake_g[40];
bool rf_stats_c1_group(uint32_t i, rf_stats_vals_t *out)
{
    if (i >= g_fake_n || i >= 40u) return false;
    for (unsigned k = 0; k < 16u; k++) {
        (void)snprintf(g_fake_key[k], sizeof g_fake_key[k], "counter_k_%02u", k);
        g_fake_kp[k] = g_fake_key[k];
    }
    (void)snprintf(g_fake_name[i], sizeof g_fake_name[i], "f%02u", (unsigned)i);
    g_fake_g[i] = (rf_stats_grp_t){ g_fake_name[i], g_fake_kp, 16u };
    out->g = &g_fake_g[i];
    for (unsigned k = 0; k < 16u; k++) out->v[k] = 1000u * i + k;
    return true;
}
static const char *const g_stack_k[] = { "c0_used", "c0_size", "c1_used", "c1_size" };
static const rf_stats_grp_t g_stack_g = { "stack", g_stack_k, 4u };
/* group 1: longer than RF_STATS_LINE_MAX at the worst case (16 keys of 20 chars: 543 B) -> skipped, never
 * waited for (it would not fit a 400 B reservation) */
static const char *const g_long_k[16] = { "a_rather_long_key_00", "a_rather_long_key_01", "a_rather_long_key_02",
    "a_rather_long_key_03", "a_rather_long_key_04", "a_rather_long_key_05", "a_rather_long_key_06",
    "a_rather_long_key_07", "a_rather_long_key_08", "a_rather_long_key_09", "a_rather_long_key_10",
    "a_rather_long_key_11", "a_rather_long_key_12", "a_rather_long_key_13", "a_rather_long_key_14",
    "a_rather_long_key_15" };
static const rf_stats_grp_t g_long_g = { "toolong", g_long_k, 16u };
bool rf_hook_stats_more(uint32_t i, struct rf_stats_vals *out)
{
    if (i == 1u) {
        out->g = &g_long_g;
        memset(out->v, 0, sizeof out->v);
        return true;
    }
    if (i != 0u) return false;
    out->g = &g_stack_g;
    out->v[0] = 1200u;
    out->v[1] = 4096u;
    out->v[2] = 900u;
    out->v[3] = 2048u;
    return true;
}

/* core1 sleeping inside rf_core1_wait (TinyUSB callback / console command): time passes, core0 runs,
 * the UART DMA keeps going, core1 gets its tick but no step */
static bool g_hold_c0;
void rf_core1_host_wfe(void)
{
    g_c1_nested++;
    const uint32_t t0 = g_now;
    if (!g_hold_c0) (void)rf_dispatch_iter();
    if (g_now == t0) g_now += 100u;
    core1_catchup();
    g_c1_nested--;
}
static unsigned g_reboots, g_bootsels;
static uint32_t g_read_at_reboot;
void usb_cdc_host_reboot(bool bootsel)
{
    g_read_at_reboot = mtu.host_in_n;
    if (bootsel) g_bootsels++;
    else g_reboots++;
}

/* ---------------------------------------------------------------- the CDC host side */
static pn_rx_t g_ch;
static uint32_t g_cin_rd;
static ev_t g_cev[EV_MAX];
static unsigned g_cev_n, g_cev_rd;
static char g_ctext[32768];   /* M3-S7c: the /stats cases print ~20 KB in one scenario */
static uint32_t g_ctext_n;
static void cdc_poll(void)
{
    while (g_cin_rd < mtu.host_in_n) {
        const uint8_t b = mtu.host_in[g_cin_rd++];
        if (g_ctext_n < sizeof g_ctext - 1u) g_ctext[g_ctext_n++] = b != 0u ? (char)b : '.';   /* frames hold NULs */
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
static void cflush(void)
{
    cdc_poll();
    g_cev_rd = g_cev_n;
}
static void cframe(const uint8_t *body, uint16_t n)
{
    uint8_t f[PN532_FRAME_MAX];
    const uint32_t k = pn_build_frame(f, body, n);
    mtu_cdc_host_write(f, k);
}
static uint16_t ccmd(const uint8_t *body, uint16_t n, uint8_t *ans, uint32_t ms, const char *what)
{
    cflush();
    cframe(body, n);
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
static bool ctext_has(const char *s)
{
    g_ctext[g_ctext_n] = 0;
    return strstr(g_ctext, s) != (char *)0;
}
static void cline(const char *s) { mtu_cdc_host_write(s, (uint32_t)strlen(s)); }

/* Check every byte on the wire, including status separators, CRLF and absence of unsolicited output. */
static void exchange(const char *request, const char *reply)
{
    const uint32_t from = mtu.host_in_n;
    cline(request);
    crun(30u);
    const uint32_t got = mtu.host_in_n - from;
    CHECK(got == strlen(reply) && !memcmp(&mtu.host_in[from], reply, got),
          "request [%s] expected [%s] got [%.*s] (%u B)", request, reply, (int)got, &mtu.host_in[from], (unsigned)got);
}

/* the system with a configured USB host and the CDC port open */
static void uboot(uint8_t transport, uint8_t diag)
{
    mtu_reset();
    pn_rx_init(&g_ch);
    g_cin_rd = 0u;
    g_cev_n = g_cev_rd = 0u;
    g_ctext_n = 0u;
    boot(transport, 0u, diag, RF_TRANSPORT_NONE);
    mtu_plug_mount();
    mtu_dtr(true);
    crun(5u);
    CHECK(tud_cdc_connected(), "CDC port open");
}

/* ================================================================ scenarios */
static void sc_cdc_pn532(void)
{
    uboot(0u, 0u);
    uint8_t a[PN532_BODY_MAX];
    uint16_t n = CCMD(a, 50u, "GetFirmwareVersion", 0xD4, 0x02);
    CHECK(n == 6u && memcmp(a, (const uint8_t[]){ 0xD5, 0x03, 0x32, 0x01, 0x06, 0x07 }, 6) == 0, "CDC GFV 32 01 06 07");
    CHECK(host_link_lock()->st == HL_LISTEN && g_lock_calls == 0u && g_i2c_disable == 0u,
          "a CDC frame does not lock the host link (§6.4)");
    n = CCMD(a, 50u, "SAMConfiguration", 0xD4, 0x14, 0x01, 0x14, 0x01);
    CHECK(n == 2u && a[1] == 0x15, "CDC SAMConfiguration");
    n = CCMD(a, 50u, "RFConfiguration MaxRetries", 0xD4, 0x32, 0x05, 0xFF, 0x01, 0x02);
    CHECK(n == 2u && a[1] == 0x33, "CDC RFConfiguration item 5");
    n = CCMD(a, 50u, "RFConfiguration field on", 0xD4, 0x32, 0x01, 0x01);
    CHECK(n == 2u && a[1] == 0x33 && g_field, "CDC field on");
    n = CCMD(a, 200u, "InListPassiveTarget", 0xD4, 0x4A, 0x01, 0x00);
    CHECK(n == 15u && a[1] == 0x4B && a[2] == 1u && a[5] == 0x44 && a[7] == 7u &&
              memcmp(&a[8], g_tag.pages[0], 3) == 0 && memcmp(&a[11], g_tag.pages[1], 4) == 0,
          "CDC InList: the NTAG215 (n %u)", n);
    n = CCMD(a, 200u, "InDataExchange READ 4", 0xD4, 0x40, 0x01, 0x30, 0x04);
    CHECK(n == 19u && a[1] == 0x41 && a[2] == 0x00 && a[3] == g_tag.pages[4][0] && a[18] == g_tag.pages[7][3],
          "CDC READ page 4..7 (n %u st %02x)", n, n > 2u ? a[2] : 0xFFu);
    n = CCMD(a, 50u, "InRelease", 0xD4, 0x52, 0x00);
    CHECK(n == 3u && a[1] == 0x53, "CDC InRelease");
    CHECK(host_link_lock()->st == HL_LISTEN && rf_host_transport() == RF_TRANSPORT_NONE, "still listening");
    CHECK(usb_cdc_stats()->tx_dropped == 0u, "nothing dropped");
}

static void sc_console(void)
{
    uboot(0u, 0u);
    cline("/ver\r\n");
    crun(5u);
    CHECK(ctext_has("ver rf2040 m3 2E8A:000A default\r\n"), "/ver");
    cline("/set\r\n");
    crun(5u);
    CHECK(ctext_has("set transport=0x00 uart_baud=0 diag=0 led_level="), "/set prints the settings snapshot");
    cline("/nonsense\r\n/\r\n/ver ver\r\n");
    crun(5u);
    unsigned errs = 0;
    for (const char *p = g_ctext; (p = strstr(p, "err\r\n")) != (const char *)0; p++) errs++;
    CHECK(errs == 3u && usb_cdc_stats()->errs == 3u, "unknown / empty / extra argument -> /err (%u)", errs);
    cline("/sniff\r\n");
    crun(10u);
    CHECK(ctext_has("sniff off\r\n"), "/sniff without a sniff session (SNIFF_FETCH rejected): off");
    {   /* M3-S6: record lines. A session's record ring (as sniff14a.c arms it), two records put on core0's
         * side: a 7-bit REQA (no parity byte content) and a tag-off AUTH record (proto 2, 15 bytes) */
        static uint8_t rbuf[1024];
        rf_sniff_ring_t *r = rf_dispatch_sniff_ring();
        CHECK(rf_sniff_ring_init(r, rbuf, sizeof rbuf), "sniff ring");
        rf_dispatch_sniff_ring_set(true);
        rf_sniff_rec_t h = { 0x12345678u, 0x00u, 1u, 7u };
        const uint8_t reqa = 0x26u, par0 = 0u;
        CHECK(rf_sniff_rec_put(r, &h, &reqa, &par0) != 0u, "put REQA");
        const uint8_t au[15] = { 0x60, 0x04, 0x01, 0x01, 0x02, 0x03, 0x04, 0xA0, 0xA1, 0xA2, 0xA3,
                                 0xB0, 0xB1, 0xB2, 0xB3 };
        rf_sniff_rec_t h2 = { 0x00000ABCu, 0x08u, 2u, 120u };
        CHECK(rf_sniff_rec_put(r, &h2, au, (const uint8_t *)0) != 0u, "put AUTH");
        cline("/sniff\r\n");
        crun(10u);
        CHECK(ctext_has("sniff 12345678 00 01 7 26 00\r\n"), "/sniff: the REQA record line");
        CHECK(ctext_has("sniff 00000ABC 08 02 120 60040101020304A0A1A2A3B0B1B2B3 0000\r\n"),
              "/sniff: the AUTH record line (data then parity bytes)");
        cline("/sniff\r\n");
        crun(10u);
        CHECK(ctext_has("sniff none\r\n"), "/sniff with an empty ring: none");
        rf_dispatch_sniff_ring_set(false);
    }
    cline("/format\r\n");
    crun(10u);
    CHECK(ctext_has("format refused\r\n"), "/format refused while mounted");
    /* /log: the mirror; the §6.6 UART drain is on too (listening, no UART RX): both get the line */
    cline("/log\r\n");
    crun(5u);
    CHECK(ctext_has("log on\r\n") && usb_cdc_log_on(), "/log on");
    (void)rf_log_write("mirror me\r\n", 11);
    crun(20u);
    CHECK(ctext_has("# mirror me\r\n") && !ctext_has("\r\r"), "the log line on CDC with '# '");
    CHECK(text_has("# mirror me\r\n"), "and on the UART (drain on)");
    /* a PN532 frame ends the console: a later "/ver" line goes to the parser */
    uint8_t a[PN532_BODY_MAX];
    const uint16_t n = CCMD(a, 50u, "GetFirmwareVersion", 0xD4, 0x02);
    CHECK(n == 6u && a[1] == 0x03, "frame after console lines");
    (void)rf_log_write("PN532 only\n", 11);
    crun(10u);
    CHECK(!usb_cdc_log_on() && !ctext_has("PN532 only"), "PN532 lock stops the mirror");
    const uint32_t lines0 = usb_cdc_stats()->lines;
    cline("/ver\r\n");
    crun(5u);
    cline("\r\n/ver\r\n");                  /* also at a line start */
    crun(5u);
    CHECK(usb_cdc_stats()->lines == lines0, "no console after the first frame");
    /* DTR drop / re-open: console back, mirror off */
    mtu_dtr(false);
    crun(3u);
    mtu_dtr(true);
    crun(3u);
    CHECK(!usb_cdc_log_on() && usb_cdc_stats()->disconnects >= 1u, "DTR edge: mirror off");
    const uint32_t t0 = g_ctext_n;
    cline("/ver\r\n");
    crun(5u);
    CHECK(usb_cdc_stats()->lines == lines0 + 1u && strstr(g_ctext + t0, "ver rf2040") != (char *)0,
          "console again after the line-state change");
    (void)rf_log_write("not mirrored\n", 13);
    crun(10u);
    CHECK(!ctext_has("not mirrored"), "mirror off after the DTR edge");
}

static void sc_lock_uart(void)
{
    uboot(0u, 0u);
    wake_and_sam();                               /* UART host: locks UART, the UART drain off */
    CHECK(host_link_lock()->t == RF_TRANSPORT_UART, "locked to UART");
    cline("/log\r\n");
    crun(5u);
    CHECK(ctext_has("log on\r\n"), "/log under a UART lock: on");
    (void)rf_log_write("uart locked line\n", 17);
    crun(20u);
    CHECK(ctext_has("# uart locked line\r\n") && !text_has("uart locked line"),
          "mirror only: on CDC, not on the UART (drain off under a lock)");
    /* both sessions at once: a UART InList and a CDC GFV in flight together */
    uint8_t a[PN532_BODY_MAX];
    ev_flush();
    cflush();
    host_frame((const uint8_t[]){ 0xD4, 0x4A, 0x01, 0x00 }, 4u);
    cframe((const uint8_t[]){ 0xD4, 0x02 }, 2u);
    const ev_t *ua = next_ev(20u);
    const ev_t *ca = cnext(20u);
    CHECK(ua != (const ev_t *)0 && ua->kind == PN_RX_ACK && ca != (const ev_t *)0 && ca->kind == PN_RX_ACK, "both ACKed");
    const ev_t *ur = next_ev(300u);
    const ev_t *cr = cnext(300u);
    CHECK(ur != (const ev_t *)0 && ur->kind == PN_RX_FRAME && ur->body[1] == 0x4B && ur->body[2] == 1u,
          "UART InList answered");
    CHECK(cr != (const ev_t *)0 && cr->kind == PN_RX_FRAME && cr->n == 6u && cr->body[1] == 0x03, "CDC GFV answered");
    uint16_t n = CCMD(a, 200u, "CDC InList", 0xD4, 0x4A, 0x01, 0x00);
    CHECK(n == 15u && a[2] == 1u, "CDC InList (its own pn532_t: its own target list)");
    n = CCMD(a, 200u, "CDC InDataExchange READ", 0xD4, 0x40, 0x01, 0x30, 0x04);
    CHECK(n == 19u && a[2] == 0x00, "CDC READ");
    n = CMD(a, 200u, "UART GFV", 0xD4, 0x02);
    CHECK(n == 6u && a[1] == 0x03, "UART still answered");
    CHECK(host_link_lock()->t == RF_TRANSPORT_UART, "lock unchanged");
}

/* An ISO-DEP card in PROTOCOL ignores REQA and WUPA until it loses power. One
 * attempt per host makes a missing field reset a deterministic failure. */
static void sc_pn_handoff(void)
{
    g_tagkind = 1;
    uboot(0u, 0u);
    wake_and_sam();
    uint8_t a[PN532_BODY_MAX];
    uint16_t n = CCMD(a, 50u, "MaxRetries", 0xD4, 0x32, 0x05, 0xFF, 0x01, 0x00);
    CHECK(n == 2u && a[1] == 0x33, "CDC single-shot polling");
    n = CCMD(a, 200u, "InList ISO-DEP", 0xD4, 0x4A, 0x01, 0x00);
    CHECK(n == 20u && a[2] == 1u && g_field && g_idep_l4 && g_idep.rats == 1u, "CDC activated ISO-DEP");
    const unsigned before = g_field_offs, resets = g_field_resets;
    n = CMD(a, 50u, "UART MaxRetries", 0xD4, 0x32, 0x05, 0xFF, 0x01, 0x00);
    CHECK(n == 2u && a[1] == 0x33 && g_field && g_idep_l4 && g_field_offs == before,
          "UART retry configuration leaves the CDC field intact");
    n = CMD(a, 200u, "UART InList ISO-DEP", 0xD4, 0x4A, 0x01, 0x00);
    CHECK(n == 20u && a[2] == 1u && g_idep_l4 && g_idep.rats == 2u,
          "UART activates ISO-DEP on its first attempt");
    CHECK(g_field_resets == resets + 1u && g_off_min_us >= AIR_T_RESET_US,
          "the new RF owner resets the card once (shortest gap %u us)", (unsigned)g_off_min_us);
    const unsigned taken = g_field_offs;
    mtu_dtr(false);
    crun(10u);
    CHECK(g_field && g_idep_l4 && g_field_offs == taken, "late CDC disconnect leaves the UART target active");
    n = CMD(a, 100u, "UART InRelease", 0xD4, 0x52, 0x01);
    CHECK(n == 3u && a[2] == 0u && g_idep.deselects == 1u && !g_idep_l4, "UART still controls the target");
    n = CMD(a, 50u, "UART field off", 0xD4, 0x32, 0x01, 0x00);
    CHECK(n == 2u && !g_field, "UART can shut the field down");
}

static void sc_lock_i2c_cdc(void)
{
    uboot(0u, 0u);
    cline("/log\r\n");                       /* the mirror on before any lock ... */
    crun(5u);
    g_ctext[g_ctext_n] = 0;
    CHECK(ctext_has("log on\r\n") && usb_cdc_log_on(), "/log on before any lock");
    host_link_i2c_note();
    crun(3u);
    CHECK(host_link_lock()->t == RF_TRANSPORT_I2C, "locked to I2C");
    CHECK(!usb_cdc_log_on(), "... is off once I2C locks (D-S4.12: the LogPort owns rf_log)");
    (void)rf_log_write("after the i2c lock\n", 19);
    crun(20u);
    g_ctext[g_ctext_n] = 0;
    CHECK(!ctext_has("after the i2c lock"), "nothing mirrored after the I2C lock");
    uint8_t a[PN532_BODY_MAX];
    const uint16_t n = CCMD(a, 50u, "GFV under an I2C lock", 0xD4, 0x02);
    CHECK(n == 6u && a[1] == 0x03, "CDC frames answered under an I2C lock");
    mtu_dtr(false);
    crun(2u);
    mtu_dtr(true);
    crun(2u);
    cline("/log\r\n");
    crun(5u);
    g_ctext[g_ctext_n] = 0;
    CHECK(ctext_has("log off i2c\r\n") && !usb_cdc_log_on(), "/log refused under an I2C lock (D-S4.12) [%s]",
          g_ctext_n > 40u ? g_ctext + g_ctext_n - 40u : g_ctext);
    exchange("/log status\n/log on\n", "/log status\r\nlog off i2c\r\n/log on\r\nlog off i2c\r\n");
    char lp[128];
    unsigned k = 0;
    for (uint8_t c; k < sizeof lp - 1u && (c = rf_log_port_byte()) != 0u;) k++;
    (void)rf_log_write("for the logport\n", 16);
    crun(20u);
    k = 0;
    for (uint8_t c; k < sizeof lp - 1u && (c = rf_log_port_byte()) != 0u;) lp[k++] = (char)c;
    lp[k] = 0;
    CHECK(strcmp(lp, "for the logport\n") == 0 && !ctext_has("for the logport"), "the LogPort keeps the text (%s)", lp);
}

/* With the first real frame the port stops parsing text. That transition
 * must not disable flow control on local replies or on NACK replays. */
static void sc_binary_tx(void)
{
    uboot(0u, 0u);
    uint8_t want[PN532_ACK_LEN + 2u * PN532_FRAME_MAX], nack[PN532_ACK_LEN];
    const uint32_t ack = pn_build_ack(want);
    const uint32_t n = pn_build_frame(&want[ack], (const uint8_t[]){0xD5, 3, 0x32, 1, 6, 7}, 6u);
    memcpy(&want[ack + n], &want[ack], n);
    const uint32_t nak = pn_build_nack(nack), len = ack + 2u * n;
    const uint32_t from = mtu.host_in_n;
    mtu.host_reads = false;
    for (unsigned i = 0; i < 144u; i++) {
        cframe((const uint8_t[]){0xD4, 2}, 2u);
        mtu_cdc_host_write(nack, nak);
    }
    crun(50u);
    CHECK(mtu.host_in_n == from && !usb_cdc_stats()->tx_dropped,
          "backpressure even after PN532 lock, dropped %u", usb_cdc_stats()->tx_dropped);
    mtu.host_reads = true;
    crun(250u);
    CHECK(mtu.host_in_n == from + 144u * len && !usb_cdc_stats()->tx_dropped,
          "all pipelined replies and NACK replays delivered (%u bytes)", mtu.host_in_n - from);
    for (unsigned i = 0; i < 144u && from + (i + 1) * len <= mtu.host_in_n; i++)
        CHECK(!memcmp(&mtu.host_in[from + i * len], want, len), "binary transaction %u is byte-exact", i);
}

static void sc_disconnect(void)
{
    uboot(0u, 1u);
    g_card = false;
    cflush();
    cframe((const uint8_t[]){ 0xD4, 0x4A, 0x01, 0x00 }, 4u);
    const ev_t *e = cnext(10u);
    CHECK(e != (const ev_t *)0 && e->kind == PN_RX_ACK, "CDC InList ACKed");
    const uint32_t x0 = g_xfers;
    crun(300u);
    CHECK(g_xfers - x0 > 10u && g_field, "retrying on the air");
    mtu_dtr(false);                               /* the host closes the port */
    crun(50u);
    CHECK(!g_field, "disconnect: the field is switched off");
    const uint32_t x1 = g_xfers;
    crun(100u);
    CHECK(g_xfers == x1, "no more retries after the disconnect");
    mtu_dtr(true);
    crun(5u);
    cflush();
    uint8_t a[PN532_BODY_MAX];
    const uint16_t n = CCMD(a, 50u, "GFV after re-open", 0xD4, 0x02);
    CHECK(n == 6u && a[1] == 0x03, "answered after the re-open");
    crun(50u);
    CHECK(g_cev_rd == g_cev_n, "the orphaned InList never answers");
    /* A host can still send OUT packets after closing the port. They must
     * not restart an unlimited RF operation with no way to see its ACK. */
    const uint32_t drops = usb_cdc_stats()->tx_dropped;
    mtu_dtr(false);
    crun(3u);
    cframe((const uint8_t[]){ 0xD4, 0x02 }, 2u);
    crun(20u);
    cframe((const uint8_t[]){ 0xD4, 0x4A, 0x01, 0x00 }, 4u);
    crun(30u);
    CHECK(!g_field && usb_cdc_stats()->tx_dropped == drops, "closed port cannot restart RF or send replies");
}

static void crun_c0_busy(uint32_t ms);
static void sc_disconnect_full(void)
{
    uboot(0u, 0u);
    uint8_t out[PN532_BODY_MAX];
    CHECK(CCMD(out, 50u, "field on", 0xD4, 0x32, 0x01, 0x01) == 2u && g_field, "field on before disconnect");
    unsigned count = 0;
    for (;;) {
        rf_req_t fill = { RF_OP_NOP, RF_SRC_BOOT, rf_mb_next_seq(RF_SRC_BOOT), { 0u, 0u, 0u }, NULL };
        if (!rf_mb_req_push(RF_LANE_REQ, &fill)) break;
        count++;
    }
    mtu_dtr(false);
    crun_c0_busy(2u);
    mtu_dtr(true);
    crun_c0_busy(2u);
    CHECK(count && g_field, "disconnect raced a full lane");
    crun(50u);
    CHECK(!g_field, "field-off retried even when the host did not send another command");
    exchange("ping\n", "ping\r\nok pong\r\n");
}

static void sc_suspend_cdc(void)
{
    uboot(0u, 0u);
    const uint32_t disconnects = usb_cdc_stats()->disconnects;
    const uint32_t drops = usb_cdc_stats()->tx_dropped;
    const uint32_t from = mtu.host_in_n;
    mtu.host_reads = false;
    cline("pi");
    crun(3u);
    cline("ng\n");                              /* accepted OUT waiting for the app */
    const uint32_t tail = mtu.rx_tail;
    mtu_suspend(true);
    crun(20u);
    CHECK(tud_suspended() && !tud_cdc_connected() && mtu.dtr && mtu.rx_tail == tail &&
          usb_cdc_stats()->disconnects == disconnects, "suspend preserves DTR, pending OUT and partial line");
    mtu.host_reads = true;
    mtu_suspend(false);
    crun(30u);
    static const char echo[] = "ping\r\nok pong\r\n";
    CHECK(mtu.host_in_n == from + sizeof echo - 1u && !memcmp(mtu.host_in + from, echo, sizeof echo - 1u),
          "resume delivers the entire pending exchange exactly once");
    exchange("ping\n", echo);

    /* An RF command can return through the mailbox during suspension.
     * Keep that reply and binary mode until an actual close or bus reset. */
    cflush();
    cframe((const uint8_t[]){ 0xD4, 0x32, 0x01, 0x01 }, 4u);
    crun_c0_busy(2u);
    mtu_suspend(true);
    crun_c0_busy(2u);
    crun(20u);
    CHECK(g_field && usb_cdc_stats()->tx_dropped == drops, "retain the asynchronous field-on reply");
    mtu_suspend(false);
    const ev_t *e = cnext(30u);
    CHECK(e && e->kind == PN_RX_ACK, "in-flight ACK");
    e = cnext(30u);
    CHECK(e && e->kind == PN_RX_FRAME && e->n == 2u && e->body[0] == 0xD5u && e->body[1] == 0x33u,
          "asynchronous reply delivered after resume");
    exchange("ping\n", "");                     /* still binary */
    mtu_suspend(true);
    crun(4u);
    mtu_bus_reset();
    crun(20u);
    CHECK(!g_field && usb_cdc_stats()->disconnects == disconnects + 1u, "reset during suspend releases RF");
    mtu_plug_mount();
    mtu_dtr(true);
    crun(5u);
    exchange("ping\n", echo);
}

static void sc_touch(void)
{
    const cdc_line_coding_t slow = { .bit_rate = 1200u, .data_bits = 8 };
    const cdc_line_coding_t normal = { .bit_rate = 115200u, .data_bits = 8 };
    static const uint8_t sector[512] = { 1u };
    uboot(0u, 0u);
    const uint32_t syncs = usb_msc_stats()->syncs;
    tud_cdc_line_coding_cb(0, &slow);
    tud_cdc_line_state_cb(0, true, true);
    crun(3u);
    CHECK(!g_bootsels, "setting 1200 or changing RTS alone does not boot");
    tud_cdc_line_coding_cb(0, &normal);
    mtu_dtr(false);
    crun(3u);
    CHECK(!g_bootsels, "changing away from 1200 cancels touch");

    tud_cdc_line_coding_cb(0, &slow);
    mtu_dtr(false);
    crun(3u);
    mtu_dtr(true);
    crun(3u);
    CHECK(!g_bootsels, "requires a falling DTR edge");
    mtu_bus_reset();
    crun(3u);
    mtu_plug_mount();
    mtu_dtr(true);
    crun(3u);
    mtu_dtr(false);
    crun(3u);
    CHECK(!g_bootsels && usb_msc_stats()->syncs == syncs, "bus reset forgets 1200 without a touch");

    tud_cdc_line_coding_cb(0, &slow);
    mtu_dtr(true);
    crun(3u);
    mtu_scsi_write(1u, 1u, sector);
    crun(3u);
    CHECK(usb_msc_dirty(), "dirty before touch");
    g_hold_c0 = true;
    mtu_dtr(false);
    crun(5u);
    g_hold_c0 = false;
    crun(30u);
    CHECK(!g_bootsels && usb_msc_stats()->sync_fail == 1u && !usb_msc_dirty(),
          "failed sync cancels touch even after storage recovers");

    mtu_dtr(true);
    crun(3u);
    tud_cdc_line_coding_cb(0, &slow);
    mtu_scsi_write(1u, 1u, sector);
    crun(3u);
    CHECK(usb_msc_dirty(), "dirty before retry");
    mtu_dtr(false);
    tud_task();
    CHECK(!g_bootsels && usb_msc_dirty(), "defer touch until outside TinyUSB callbacks");
    crun(30u);
    CHECK(g_bootsels == 1u && !g_reboots && !mtu.host_in_n, "silent one-shot BOOTSEL on close");
    CHECK(usb_msc_stats()->syncs == syncs + 2u && !usb_msc_dirty(), "touch flushes MSC");
}

static void sc_reboot(void)
{
    uboot(0u, 0u);
    const uint32_t syncs = usb_msc_stats()->syncs;
    exchange("boot now\nreset now\n/bootsel now\n/reboot now\n",
             "boot now\r\nerr unsupported\r\nreset now\r\nerr unsupported\r\n"
             "/bootsel now\r\nerr\r\n/reboot now\r\nerr\r\n");
    CHECK(!g_bootsels && !g_reboots && usb_msc_stats()->syncs == syncs, "extra operands never reboot");
    mtu.delay_in = 3u;                        /* empty FIFO, final IN still on the endpoint */
    exchange("/reboot\r\n", "/reboot\r\nreboot\r\n");
    CHECK(g_reboots == 1u && !g_bootsels && g_read_at_reboot == mtu.host_in_n,
          "/reboot waits for the host to read the reply");
    exchange("/bootsel\r\n", "/bootsel\r\nbootsel\r\n");
    CHECK(g_bootsels == 1u, "/bootsel");
    exchange("  reset  \r", "  reset  \r\nok reset\r\n");
    CHECK(g_reboots == 2u && g_bootsels == 1u, "reset restarts firmware");
    /* First packet before the flush, second in the nested tud_task draining the reboot reply. */
    static const uint8_t sectors[1024] = { 1u };
    const uint32_t saved = usb_msc_stats()->flush_ok;
    mtu.pkts_per_task = 1u;
    mtu_scsi_write(1u, 2u, sectors);
    exchange("boot\n", "boot\r\nok boot\r\n");
    CHECK(g_bootsels == 2u && g_reboots == 2u && usb_msc_stats()->syncs == syncs + 4u,
          "boot enters BOOTSEL and all four commands sync storage");
    CHECK(mtu.status == MTU_FAIL && mtu.xfer == 512u && usb_msc_stats()->flush_ok == saved + 1u &&
          !usb_msc_dirty(), "a new MSC write cannot slip in after the final flush");

    /* A dirty MSC sector and a busy core0 force sync to time out. The reboot must be refused. */
    const char *const req[] = { "reset\n", "boot\n", "/reboot\n", "/bootsel\n" };
    for (unsigned i = 0; i < 4u; i++) {
        mtu_scsi_write(1u, 1u, sectors);
        crun(3u);
        CHECK(mtu.status == MTU_PASS && usb_msc_dirty(), "MSC write needs a flush");
        g_hold_c0 = true;
        cline(req[i]);
        crun(5u);
        g_hold_c0 = false;
        crun(30u);
        CHECK(usb_msc_stats()->sync_fail == i + 1u && !usb_msc_dirty(), "timed out then recovered");
        CHECK(g_bootsels == 2u && g_reboots == 2u, "no reboot on sync failure");
    }
    CHECK(ctext_has("reset\r\nerr save\r\nboot\r\nerr save\r\n/reboot\r\nerr\r\n/bootsel\r\nerr\r\n"),
          "each failed sync gives the right error");
    exchange("reboot\n", "reboot\r\nreboot\r\n");
    exchange("bootsel\n", "bootsel\r\nbootsel\r\n");
    exchange("/reset\n", "/reset\r\nok reset\r\n");
    exchange("/boot\n", "/boot\r\nok boot\r\n");
    CHECK(g_reboots == 4u && g_bootsels == 4u, "both spellings run the same reboot handlers");
}

/* M3-S6 review round 2: /sniff never takes records out of the ring unless their text fits the TX ring.
 * The host stops reading (pipelined /sniff lines, the device FIFO and the TX ring fill), then reads
 * again; the records' t_nfc are 0x1000 + k. Every record put is delivered exactly once, in order, or
 * still in the ring; no record line is dropped (tx_dropped 0); repeating /sniff drains the rest. */
static unsigned sniff_tx_lines(uint32_t from, uint32_t *t, unsigned max)
{
    unsigned n = 0;
    g_ctext[g_ctext_n] = 0;
    for (const char *p = &g_ctext[from]; (p = strstr(p, "sniff ")) != (const char *)0; p++) {
        unsigned v = 0, k = 0;
        for (; k < 8u; k++) {
            const char c = p[6u + k];
            if (c >= '0' && c <= '9') v = v * 16u + (unsigned)(c - '0');
            else if (c >= 'A' && c <= 'F') v = v * 16u + (unsigned)(c - 'A' + 10);
            else break;
        }
        if (k == 8u && p[14] == ' ' && n < max) t[n++] = v;
    }
    return n;
}
static void sniff_tx_case(const char *what, uint32_t nbits, unsigned nrec, unsigned npipe, bool logging)
{
    static uint8_t rbuf[8192];
    rf_sniff_ring_t *r = rf_dispatch_sniff_ring();
    CHECK(rf_sniff_ring_init(r, rbuf, sizeof rbuf), "%s: sniff ring", what);
    rf_dispatch_sniff_ring_set(true);
    uint8_t d[32], par[4];
    for (unsigned i = 0; i < sizeof d; i++) d[i] = (uint8_t)(0xA0u + i);
    memset(par, 0xFF, sizeof par);
    unsigned put = 0;
    for (unsigned k = 0; k < nrec; k++) {
        rf_sniff_rec_t h = { 0x1000u + k, 0x03u, 1u, (uint16_t)nbits };
        if (rf_sniff_rec_put(r, &h, nbits != 0u ? d : (const uint8_t *)0, par) != 0u) put++;
    }
    CHECK(put == nrec, "%s: %u records put", what, nrec);
    const uint32_t rec = rf_sniff_rec_bytes(nbits);
    const uint32_t from = g_ctext_n, drop0 = usb_cdc_stats()->tx_dropped;
    mtu.host_reads = false;                     /* the host is busy: pipelined commands */
    for (unsigned i = 0; i < npipe; i++) {
        cline(i % 2 ? "/sniff\r\n" : "sniff\r\n");
        if (logging) (void)rf_log_write("log text while the host is busy\r\n", 33);
        crun(5u);
    }
    crun(30u);
    mtu.host_reads = true;
    crun(50u);
    static uint32_t t[1024];
    unsigned n = sniff_tx_lines(from, t, 1024u);
    CHECK(n + rf_sniff_ring_used(r) / rec == put, "%s: every record delivered or still in the ring (%u lines, "
          "%u left)", what, n, (unsigned)(rf_sniff_ring_used(r) / rec));
    for (unsigned i = 0; i < 64u && rf_sniff_ring_used(r) != 0u; i++) {   /* repeat /sniff: the rest */
        cline("/sniff\r\n");
        crun(10u);
    }
    n = sniff_tx_lines(from, t, 1024u);
    bool order = n == put;
    for (unsigned i = 0; order && i < n; i++) order = t[i] == 0x1000u + i;
    CHECK(order, "%s: all %u records delivered once, in order (%u lines)", what, put, n);
    CHECK(usb_cdc_stats()->tx_dropped == drop0, "%s: no line dropped (tx_dropped +%u)", what,
          (unsigned)(usb_cdc_stats()->tx_dropped - drop0));
    rf_dispatch_sniff_ring_set(false);
}
/* core0 busy (a sniff session's long poll, D-S6.16): the mailbox is not served, so a /sniff fetch stays
 * outstanding while core1 runs (the /log mirror keeps writing) */
static void crun_c0_busy(uint32_t ms)
{
    const uint32_t end = g_now + ms * 1000u;
    while ((int32_t)(g_now - end) < 0) {
        g_now += 100u;
        core1_catchup();
        cdc_poll();
    }
}

static void sc_echo(void)
{
    uboot(0u, 0u);
    exchange("\b\177", "");
    exchange("p", "p");
    exchange("i", "i");
    exchange("m", "m");
    exchange("\b", "\b \b");
    exchange("nx", "nx");
    exchange("\177", "\b \b");
    exchange("g", "g");
    CHECK(!usb_cdc_stats()->lines, "no execution before Enter");
    exchange("\r", "\r\nok pong\r\n");
    exchange("\n", "");
    exchange("\n\r\r\n", "\r\n\r\n\r\n");
    CHECK(usb_cdc_stats()->lines == 1u, "CRLF dispatches exactly once, empty lines only echo");
    exchange("U", "");
    exchange("x", "Ux");
    exchange("\b\177\b", "\b \b\b \b");
    exchange("U", "");
    const uint32_t from = mtu.host_in_n;
    crun(100u);
    CHECK(mtu.host_in_n == from + 1u && mtu.host_in[from] == 'U', "delayed U appears without another key");
    exchange("\b", "\b \b");
    exchange("U", "");
    mtu_dtr(false);
    crun(3u);
    mtu_dtr(true);
    crun(150u);
    CHECK(mtu.host_in_n == from + 4u, "DTR clears a possible wake byte");
    exchange("ping\n", "ping\r\nok pong\r\n");
}

static void sc_rgb(void)
{
    uboot(0u, 0u);
    const unsigned p0 = g_led_panel_calls, s0 = g_led_selftest_starts;
#if RF2040_CARRIER_V1_0_0
    exchange("/rgb hold\n", "/rgb hold\r\nrgb hold=on\r\n");
    exchange("/rgb stress data\n", "/rgb stress data\r\nrgb stress=data frames=17\r\n");
    exchange("/rgb stress load\n", "/rgb stress load\r\nrgb stress=load frames=17\r\n");
    exchange("/rgb stress load x\n", "/rgb stress load x\r\nerr\r\n");
    exchange("/rgb stress off\n", "/rgb stress off\r\nrgb stress=off frames=17\r\n");
    exchange("/rgb hold off\n", "/rgb hold off\r\nrgb hold=off\r\n");
    exchange("/rgb hold on x\n", "/rgb hold on x\r\nerr\r\n");
    exchange("/rgb hold\n", "/rgb hold\r\nrgb hold=off\r\n");
    exchange("/rgb hold on\n", "/rgb hold on\r\nrgb hold=on\r\n");
    exchange("/rgb budget\n", "/rgb budget\r\nrgb budget_ma=100\r\n");
    exchange("/rgb budget 0\n", "/rgb budget 0\r\nrgb budget_ma=0\r\n");
    exchange("/rgb budget 100\n", "/rgb budget 100\r\nrgb budget_ma=100\r\n");
    exchange("/rgb budget 101\n", "/rgb budget 101\r\nerr\r\n");
    exchange("/rgb budget override 100\n", "/rgb budget override 100\r\nerr\r\n");
    exchange("/rgb budget override 101\n", "/rgb budget override 101\r\nrgb budget_ma=101 override tricolour-unlocked\r\n");
    exchange("/rgb budget override 145\n", "/rgb budget override 145\r\nerr\r\n");
    exchange("/rgb budget override 101 x\n", "/rgb budget override 101 x\r\nerr\r\n");
    CHECK(g_budget_ma == 101u, "bad budget leaves live override intact");
    exchange("/rgb budget override 144\n", "/rgb budget override 144\r\nrgb budget_ma=144 override tricolour-unlocked\r\n");
    exchange("/rgb budget default\n", "/rgb budget default\r\nrgb budget_ma=100\r\n");
#else
    exchange("/rgb hold off\n", "/rgb hold off\r\nerr\r\n");
    exchange("/rgb budget\n", "/rgb budget\r\nerr\r\n");
#endif
    exchange("rgb speed\n", "rgb speed\r\nrgb speed=100\r\n");
    exchange("rgb speed 0\n", "rgb speed 0\r\nrgb speed=0\r\n");
    exchange("/rgb speed 255\n", "/rgb speed 255\r\nrgb speed=255\r\n");
    exchange("/rgb speed 256\n", "/rgb speed 256\r\nerr\r\n");
    exchange("/rgb speed 2 0\n", "/rgb speed 2 0\r\nerr\r\n");
    exchange("rgb speed\n", "rgb speed\r\nrgb speed=255\r\n");
    exchange("rgb speed 100\n", "rgb speed 100\r\nrgb speed=100\r\n");
    exchange("/rgb level\n", "/rgb level\r\nrgb level=255\r\n");
    exchange("/rgb level 0\n", "/rgb level 0\r\nrgb level=0\r\n");
    exchange("/rgb level 256\n", "/rgb level 256\r\nerr\r\n");
    exchange("/rgb level 4 0\n", "/rgb level 4 0\r\nerr\r\n");
    CHECK(g_led_level == 0u && g_set.led_level == 255u, "bad level ignored, RAM adjustment leaves settings alone");
    exchange("/rgb  level  0x1F \n", "/rgb  level  0x1F \r\nrgb level=31\r\n");
    CHECK(g_led_level == 31u, "runtime LED brightness");
    exchange("/rgb 255 0 0\n", "/rgb 255 0 0\r\nrgb r=255 g=0 b=0\r\n");
    CHECK(g_led_panel_calls == p0 + 1u && g_led_panel_r == 255u && g_led_panel_g == 0u && g_led_panel_b == 0u,
          "decimal panel colour");
    exchange("/rgb 0x10 0xFF 0XAB\n", "/rgb 0x10 0xFF 0XAB\r\nrgb r=16 g=255 b=171\r\n");
    CHECK(g_led_panel_calls == p0 + 2u && g_led_panel_r == 16u && g_led_panel_g == 255u &&
              g_led_panel_b == 171u, "hex panel colour");
    exchange("/rgb   red\n", "/rgb   red\r\nrgb r=255 g=0 b=0\r\n");
    exchange("/rgb green\n", "/rgb green\r\nrgb r=0 g=255 b=0\r\n");
    exchange("/rgb blue\n", "/rgb blue\r\nrgb r=0 g=0 b=255\r\n");
    exchange("/rgb white\n", "/rgb white\r\nrgb r=255 g=255 b=255\r\n");
    CHECK(g_led_panel_calls == p0 + 6u && g_led_panel_r == 255u && g_led_panel_g == 255u &&
              g_led_panel_b == 255u, "named panel colours");
    exchange("/rgb off\n", "/rgb off\r\nrgb off\r\n");
    CHECK(g_led_panel_calls == p0 + 7u && g_led_panel_r == 0u && g_led_panel_g == 0u && g_led_panel_b == 0u,
          "panel off");
    exchange("/rgb test\n", "/rgb test\r\nrgb test\r\n");
    CHECK(g_led_selftest_starts == s0 + 1u, "self-test start");
    exchange("/rgb\n", "/rgb\r\nerr\r\n");
    exchange("/rgb 256 0 0\n", "/rgb 256 0 0\r\nerr\r\n");
    exchange("/rgb 1 2\n", "/rgb 1 2\r\nerr\r\n");
    exchange("/rgb 1 2 3 4\n", "/rgb 1 2 3 4\r\nerr\r\n");
    CHECK(g_led_panel_calls == p0 + 7u, "malformed /rgb commands change no LED");
    exchange("/rgb 01 0x0 0X7f\n", "/rgb 01 0x0 0X7f\r\nrgb r=1 g=0 b=127\r\n");
    CHECK(g_led_panel_calls == p0 + 8u, "leading zero and 0x forms");
    exchange("/rgb 1 2 3   \n", "/rgb 1 2 3   \r\nrgb r=1 g=2 b=3\r\n");
    CHECK(g_led_panel_calls == p0 + 9u && g_led_selftest_starts == s0 + 1u, "trailing spaces accepted");
    cline("help\n");
    crun(20u);
    CHECK(ctext_has("\r\n  rgb"), "help lists rgb");
    exchange("rgb off\n", "rgb off\r\nrgb off\r\n");
    exchange("rgb breathe blue\n", "rgb breathe blue\r\nrgb breathe blue\r\n");
    CHECK(g_effect == RF_LED_BREATHE && !g_led_panel_r && !g_led_panel_g && g_led_panel_b == 255, "blue pulse");
    exchange("/rgb cycle\n", "/rgb cycle\r\nrgb cycle\r\n");
    CHECK(g_effect == RF_LED_CYCLE, "uniform cycle");
    exchange("rgb rainbow\n", "rgb rainbow\r\nrgb rainbow\r\n");
    CHECK(g_effect == RF_LED_RAINBOW, "rainbow");
    exchange("rgb chase 1 0x80 3\n", "rgb chase 1 0x80 3\r\nrgb chase 1 0x80 3\r\n");
    CHECK(g_effect == RF_LED_CHASE && g_led_panel_r == 1 && g_led_panel_g == 128 && g_led_panel_b == 3, "chase");
    exchange("rgb wave\n", "rgb wave\r\nrgb wave\r\n");
    CHECK(g_effect == RF_LED_WAVE && g_led_panel_r == 255 && g_led_panel_g == 255 && g_led_panel_b == 255, "wave");
    exchange("/rgb cycle blue\n", "/rgb cycle blue\r\nerr\r\n");
    exchange("/rgb breathe 1 2\n", "/rgb breathe 1 2\r\nerr\r\n");
    CHECK(g_effect == RF_LED_WAVE, "malformed effect leaves previous one running");
    exchange("rgb #12AbF0\n", "rgb #12AbF0\r\nrgb r=18 g=171 b=240\r\n");
    exchange("/rgb 0Xff8800\n", "/rgb 0Xff8800\r\nrgb r=255 g=136 b=0\r\n");
    exchange("rgb 001122\n", "rgb 001122\r\nrgb r=0 g=17 b=34\r\n");
    exchange("rgb wave #aB01cd\n", "rgb wave #aB01cd\r\nrgb wave #aB01cd\r\n");
    exchange("rgb #12345\n", "rgb #12345\r\nerr unsupported\r\n");
    exchange("rgb #12345Z\n", "rgb #12345Z\r\nerr unsupported\r\n");
    CHECK(g_effect == RF_LED_WAVE && g_led_panel_r == 171 && g_led_panel_g == 1 && g_led_panel_b == 205,
          "mixed-case hex, invalid input leaves the wave intact");
}

static void sc_words(void)
{
    uboot(0u, 0u);
    CHECK(mtu.host_in_n == 0u, "no unsolicited banner on shared CDC");
    exchange("\r\n\n   \r  pi", "\r\n\r\n   \r\n  pi");
    exchange("ng  extra  \r", "ng  extra  \r\nok pong\r\n");
    exchange("\nping\npink\bg\r\npinx\x7fg\r", "ping\r\nok pong\r\npink\b \bg\r\nok pong\r\npinx\b \bg\r\nok pong\r\n");
    exchange("   /ver   \r", "   /ver   \r\nver rf2040 m3 2E8A:000A default\r\n");
    exchange("ver\n/ping\n", "ver\r\nver rf2040 m3 2E8A:000A default\r\n/ping\r\nok pong\r\n");
    exchange(" //boot\n/ reset\n//format\n/ log\n/\n",
             " //boot\r\nerr\r\n/ reset\r\nerr\r\n//format\r\nerr\r\n/ log\r\nerr\r\n/\r\nerr\r\n");
    exchange("rgb invalid\n/rgb invalid\n", "rgb invalid\r\nerr unsupported\r\n/rgb invalid\r\nerr\r\n");
    exchange("PING\npingx\nreader open\ndiag usb\n", "PING\r\nerr unsupported\r\npingx\r\nerr unsupported\r\n"
#if RF2040_READER_CMD
             "reader open\r\nok mode=reader\r\n"
#else
             "reader open\r\nerr unsupported\r\n"   /* without RF2040_READER_CMD (docs/reader-console.md §1) */
#endif
             "diag usb\r\nerr unsupported\r\n");
    exchange("#ver\n#log\n#reboot\n#bootsel\n", "#ver\r\nerr unsupported\r\n#log\r\nerr unsupported\r\n"
             "#reboot\r\nerr unsupported\r\n#bootsel\r\nerr unsupported\r\n");
    exchange("bo\002ot\nre\001set\n", "boot\r\nerr unsupported\r\nreset\r\nerr unsupported\r\n");
    mtu_cdc_host_write("\0boot\n", 6u);
    exchange("", "boot\r\nerr unsupported\r\n");
    CHECK(!usb_cdc_log_on() && !g_bootsels && !g_reboots, "no legacy or malformed command executed");

    /* At the 159-byte limit, one extra byte overflows. Backspace takes that byte back. */
    char line[161];
    memset(line, ' ', 159u);
    memcpy(line, "ping", 4u);
    line[159] = '\0';
    exchange(line, line);
    exchange("\n", "\r\nok pong\r\n");
    line[159] = ' ';
    line[160] = '\0';
    exchange(line, line);
    exchange("\n", "\r\nerr len\r\n");
    exchange(line, line);
    exchange("\b\r\n", "\b \b\r\nok pong\r\n");
    memcpy(line, "/ver", 4u);
    exchange(line, line);
    exchange("\n", "\r\nerr\r\n");

    const uint32_t from = g_ctext_n;
    cline("help extra\n");
    crun(30u);
    g_ctext[g_ctext_n] = 0;
    const char *help = g_ctext + from, *end = strstr(help, "\r\nok\r\n");
    CHECK(end && !end[6] && !strstr(help, "err "), "help terminates with one status line");
    CHECK(!strstr(help, "\r\n  /"), "help shows plain commands");
    const char *const verbs[] = { "ping", "help", "info", "reset", "boot", "ver", "set", "log", "board", "status",
                                  "clock", "sniff", "stats", "rgb", "format", "msc", "tag", "reboot", "bootsel",
#if RF2040_ARCADE
                                  "arcade",
#endif
#if RF2040_READER_CMD
                                  "reader",
#endif
    };
    for (unsigned i = 0; i < sizeof verbs / sizeof verbs[0]; i++) {
        char name[32];
        (void)snprintf(name, sizeof name, "\r\n  %s", verbs[i]);
        const char *p = strstr(help, name);
        CHECK(p && (p[strlen(name)] == ' ' || p[strlen(name)] == '\r'), "help lists %s", verbs[i]);
    }
    exchange("boo", "boo");
    mtu_dtr(false);
    crun(3u);
    exchange("reset\n/bootsel\n", "");
    mtu_dtr(true);
    crun(3u);
    exchange("t\nping\n", "t\r\nerr unsupported\r\nping\r\nok pong\r\n");
    CHECK(!g_bootsels && !g_reboots && !usb_cdc_log_on(), "partial lines and help have no side effects");
}

static void sc_diagnostics(void)
{
    uboot(0u, 1u);
    char expected[240];
    rf_board_id_low_samples = 7u;
    rf_board_id2_low_samples = 8u;
    snprintf(expected, sizeof expected, "/board\r\nboard carrier=" RF_CARRIER_NAME
             " module=%s source=forced gp2_low=7 gp7_low=8 samples=8 sys_khz=%u reader=%s"
             " rx_gp=%u tag_gp=%u leds=%u led_ma=%u\r\n",
             rf_board.name, (unsigned)RF_SYSCLK_KHZ_NOMINAL, RF2040_CARRIER_V1_0_0 ? "polarity" : "dac",
             rf_board.reader_rx, rf_board.tag_rx, RF_RGB_COUNT, RF_RGB_BUDGET_MA);
    exchange("/board\n", expected);
    exchange("board\n", expected + 1);
    exchange("/board set\n/status clear\n", "/board set\r\nerr\r\n/status clear\r\nerr\r\n");
    /* Deliberately offset the boot measurement from the nominal value. */
    rf_core1_boot_args.sys_hz = RF_SYSCLK_KHZ_NOMINAL * 1000u;
    rf_core1_boot_args.peri_hz = 48000000u;
    rf_core1_boot_args.met_elapsed_us = 23601u;
    snprintf(expected, sizeof expected, "/clock\r\nclock ratio=%u sys_hz=%u peri_hz=48000000"
             " tick_fc=32 ticks=10000 elapsed_us=23601 expected_us=23599 tol_us=3\r\n",
             (unsigned)RF_SYS_PER_FC, (unsigned)RF_SYSCLK_KHZ_NOMINAL * 1000u);
    exchange("/clock\n", expected);
    exchange("clock\n", expected + 1);
    exchange("/clock reset\n", "/clock reset\r\nerr\r\n");
    const uint32_t from = g_ctext_n;
    rf_status_c0(RF_C0_TAG, 2u);
    rf_status_publish(0x2000u, 15u);
    cline("/clock\n/status\n");
    crun_c0_busy(5u);
    CHECK(!strncmp(g_ctext + from, expected, strlen(expected)) &&
          ctext_has("/status\r\nstatus mode=emulate lock=none pers=2 nfc=0x2000 rx_len=15 sniff_bytes=0 up_ms=")
          && g_ctext_n - from <= strlen(expected) + 192u, "clock and status during RF work: %s", g_ctext + from);
    rf_status_c0(RF_C0_HOST_READER, 0u);
    cline("/status\n/tag start ntag 0\n");
    crun_c0_busy(10u);
    CHECK(ctext_has("/status\r\nstatus mode=reader lock=none pers=0 ") &&
          ctext_has("/tag start ntag 0\r\ntag busy\r\n"), "a held field excludes console tag start");
    rf_status_c0(RF_C0_TAG, RF_PERS_PN532);
    cline("tag status\ntag start ntag 0\n/tag stop\n");
    crun_c0_busy(10u);
    CHECK(ctext_has("tag status\r\ntag mode=0x0000 record=0 active=0 busy=1\r\n"
                    "tag start ntag 0\r\ntag busy\r\n/tag stop\r\ntag busy\r\n") &&
          !rf_mb_req_count(RF_LANE_REQ), "PN532 target is not a file emulation session");
    rf_status_c0(RF_C0_IDLE, 0u);
    exchange("/log status\n", "/log status\r\nlog off\r\n");
    exchange("/log on\n/log on\n", "/log on\r\nlog on\r\n/log on\r\nlog on\r\n");
    exchange("/log  status \n", "/log  status \r\nlog on\r\n");
    exchange("/log invalid\n", "/log invalid\r\nerr\r\n");
    CHECK(usb_cdc_log_on(), "invalid log argument has no effect");
    exchange("/log off\n/log off\n", "/log off\r\nlog off\r\n/log off\r\nlog off\r\n");
    cline("/help stats\nhelp usb\n/help tag\n");
    crun(40u);
    CHECK(ctext_has("  stats <group>") && ctext_has("  msc sync") && ctext_has("  rgb level") && ctext_has("  rgb speed") &&
          ctext_has("  tag start <type> <record>") &&
          ctext_has("ntag 0x0403 1024 ISO14A/NTAG21X.BIN") &&
          ctext_has("felica 0x0430 402 FeliCa Lite-S/FELICA.BIN") &&
          ctext_has("iso15693 0x040F 512 ISO15/ISO15.BIN") &&
          ctext_has("iso14b 0x0420 8 ISO14B/CHINA_ID.BIN") &&
          ctext_has("mf1-7b4k 0x0407 4096 ISO14A/MF1_7B4K.BIN\r\nok\r\n") &&
          !usb_cdc_stats()->tx_dropped, "help topics and file formats arrive without drops");
}

static void sc_msc(void)
{
    uboot(0u, 0u);
    crun(1100u);                                 /* flash start gate open (settings save) */
    uint16_t len = 0;
    CHECK(usb_desc_msc_enabled() && usb_desc_config(&len) != (const uint8_t *)0 && len == 98u,
          "MSC on at boot");
    exchange("/msc\r\n", "/msc\r\nmsc on\r\n");
    exchange("/msc status\n", "/msc status\r\nmsc enabled=1 storage_ready=1 ejected=0 dirty=0 pending=0\r\n");
    const uint32_t syncs = usb_msc_stats()->syncs;
    exchange("/msc sync\n", "/msc sync\r\nmsc synced\r\n");
    exchange("/msc sync extra\n", "/msc sync extra\r\nerr\r\n");
    CHECK(usb_msc_stats()->syncs == syncs + 1u, "exactly one explicit sync");
    exchange("/msc toggle\r\n", "/msc toggle\r\nmsc off\r\n");
    CHECK(!usb_desc_msc_enabled() && usb_desc_config(&len) != (const uint8_t *)0 && len == 75u,
          "MSC off: CDC-only descriptor");
    crun(10u);
    CHECK(mtu.disconnects == 0u, "reply delivered before the pull-up drops");
    crun(150u);
    CHECK(mtu.disconnects == 1u && mtu.connects == 1u && mtu.pullup, "host re-enumerated (off)");
    /* the host re-enumerates: bus reset, mount, line state */
    mtu_bus_reset();
    crun(5u);
    mtu_plug_mount();
    mtu_dtr(true);
    crun(1100u);                                 /* flash start gate re-opens after the new mount */
    CHECK(tud_cdc_connected(), "CDC port open after the re-enumeration");
    exchange("/ver\r\n", "/ver\r\nver rf2040 m3 2E8A:000A default\r\n");
    exchange("/msc\r\n", "/msc\r\nmsc off\r\n");
    exchange("/msc off\r\n", "/msc off\r\nmsc off\r\n");
    crun(150u);
    CHECK(mtu.disconnects == 1u, "already off: no second re-enumeration");
    exchange("/msc bogus\r\n", "/msc bogus\r\nerr\r\n");
    exchange("/msc toggle\r\n", "/msc toggle\r\nmsc on\r\n");
    CHECK(usb_desc_msc_enabled() && usb_desc_config(&len) != (const uint8_t *)0 && len == 98u,
          "MSC on: full descriptor");
    crun(150u);
    CHECK(mtu.disconnects == 2u && mtu.connects == 2u, "host re-enumerated (on)");
    mtu_bus_reset();
    crun(5u);
    mtu_plug_mount();
    mtu_dtr(true);
    crun(1100u);
    exchange("/msc on\r\n", "/msc on\r\nmsc on\r\n");
    crun(150u);
    CHECK(mtu.disconnects == 2u && mtu.connects == 2u, "already on: no second re-enumeration");
    exchange("/msc toggle\r\n", "/msc toggle\r\nmsc off\r\n");
    CHECK(!usb_desc_msc_enabled(), "/msc toggle flips off");
}

static void sc_words_tx(void)
{
    uboot(0u, 0u);
#if RF2040_AIME_CMD
    const char *aime = "on";
#else
    const char *aime = "off";
#endif
    const char *const modes[] = {
        [RF_C0_READER] = "reader", [RF_C0_CONT] = "reader", [RF_C0_HOST_READER] = "reader",
        [RF_C0_TAG] = "emulate",
        [RF_C0_FLASH] = "flash", [RF_C0_SNIFF] = "sniff", [RF_C0_IDLE] = "idle",
    };
    char info[192];
    for (unsigned i = sizeof modes / sizeof modes[0]; i-- > 0u;) {
        const uint32_t from = mtu.host_in_n;
        rf_status_c0((uint8_t)i, 0u);
        cline("info\r\n");
        crun_c0_busy(5u);   /* publish a mode for core1 without core0 stepping back to idle */
#if RF2040_READER_CMD
        /* docs/reader-console.md §3: reader=usb while core0 reports the console's session (RF_C0_READER) */
        (void)snprintf(info, sizeof info, "info\r\nok fw=rf2040-m3-r%u version=" RF2040_FW_VERSION " mode=%s keys=none hw=rf2040 carrier=" RF_CARRIER_NAME " aime=%s reader=%s "
                       "console=partial\r\n", (unsigned)RF_SYS_PER_FC, modes[i], aime,
                       i == RF_C0_READER ? "usb" : "none");
#else
        (void)snprintf(info, sizeof info, "info\r\nok fw=rf2040-m3-r%u version=" RF2040_FW_VERSION " mode=%s keys=none hw=rf2040 carrier=" RF_CARRIER_NAME " aime=%s console=partial\r\n",
                       (unsigned)RF_SYS_PER_FC, modes[i], aime);
#endif
        CHECK(mtu.host_in_n == from + strlen(info) && !memcmp(mtu.host_in + from, info, strlen(info)),
              "info reports %s, build ratio and Aime flag", modes[i]);
    }
    /* The last mode is idle. Pipe more text than the device FIFO + TX ring can hold. */
    uint32_t off = mtu.host_in_n;
    mtu.host_reads = false;
    for (unsigned i = 0; i < 64u; i++) cline("info\npinx\bg\r\n");
    crun(100u);
    CHECK(mtu.host_in_n == off && mtu.rx_head != mtu.rx_tail, "a stalled host backpressures text");
    mtu.host_reads = true;
    crun(250u);
    for (unsigned i = 0; i < 64u; i++) {
        const uint32_t n = (uint32_t)strlen(info);
        static const char pong[] = "pinx\b \bg\r\nok pong\r\n";
        CHECK(off + n + sizeof pong - 1u <= mtu.host_in_n && !memcmp(mtu.host_in + off, info, n) &&
              !memcmp(mtu.host_in + off + n, pong, sizeof pong - 1u), "ordered complete echoes and replies for pair %u", i);
        off += n + sizeof pong - 1u;
    }
    CHECK(off == mtu.host_in_n && !usb_cdc_stats()->tx_dropped, "no duplicate or dropped status lines");

    /* Fill both TX buffers with edits before Enter. The erase sequence is atomic. */
    mtu.host_reads = false;
    cline("p");
    for (unsigned i = 0; i < 512u; i++) cline("x\177");
    cline("ing\r\n");
    crun(30u);
    CHECK(mtu.host_in_n == off && mtu.rx_head != mtu.rx_tail, "a stalled host backpressures echo");
    mtu.host_reads = true;
    crun(100u);
    bool whole = mtu.host_in[off++] == 'p';
    for (unsigned i = 0; i < 512u; i++, off += 4u)
        if (memcmp(mtu.host_in + off, "x\b \b", 4u)) whole = false;
    CHECK(whole && off + 14u == mtu.host_in_n && !memcmp(mtu.host_in + off, "ing\r\nok pong\r\n", 14u) &&
          !usb_cdc_stats()->tx_dropped, "edits echoed once, resulting command executed once");
}

static void sc_pending(void)
{
    uboot(0u, 0u);
    exchange("/log\n", "/log\r\nlog on\r\n");
    (void)rf_log_write("partial", 7);
    crun(20u);
    CHECK(ctext_has("# partial"), "an unfinished diagnostic reached the host");
    exchange("pi", "\r\npi");
    const uint8_t log[] = "during\n";
    const uint32_t drops = usb_cdc_stats()->log_dropped;
    CHECK(usb_cdc_log_sink(log, 7u, false) == 0u, "defer CDC-only log until the command is done");
    CHECK(usb_cdc_log_sink(log, 7u, true) == 7u && usb_cdc_stats()->log_dropped == drops + 7u,
          "count and discard the UART mirror copy while echoing");
    exchange("ng\n", "ng\r\nok pong\r\n");
    CHECK(usb_cdc_log_sink(log, 7u, false) == 7u, "CDC-only log may drain after the command");
    (void)rf_log_write("next\n", 5);
    crun(20u);
    CHECK(ctext_has("ok pong\r\n# during\r\n# next\r\n"), "the mirror resumes on a fresh line");

    cline("/sniff\n");
    crun_c0_busy(3u);
    CHECK(rf_mb_req_count(RF_LANE_REQ) == 1u, "a fetch still owns the buffer on core0");
    mtu_dtr(false);
    crun_c0_busy(3u);
    mtu_dtr(true);
    crun_c0_busy(3u);
    const uint32_t from = mtu.host_in_n;
    cline("ping\n");
    crun_c0_busy(3u);
    crun(30u);
    CHECK(mtu.host_in_n == from + 15u && !memcmp(mtu.host_in + from, "ping\r\nok pong\r\n", 15u),
          "a late /sniff reply never reaches the new client");
    exchange("/sniff\n", "/sniff\r\nsniff off\r\n");
}

/* Use Diagnose's communication-line echo to prove that every byte, including NUL and E0, reaches
 * the PN532 parser. Split before each byte so no accidental dependence on USB packet boundaries survives. */
static void sc_binary(void)
{
    uboot(0u, 0u);
    uint8_t body[] = "\xd4\0\0\xe0\nboot\nreset\r/bootsel\n/reboot\n/log\n/format\nping\npi\t\n\t";
    uint8_t wire[PN532_FRAME_MAX], want[6u + PN532_FRAME_MAX];
    const uint32_t n = pn_build_frame(wire, body, sizeof body - 1u);
    body[0] = 0xd5u;
    body[1] = 0x01u;
    const uint32_t ack = pn_build_ack(want);
    const uint32_t len = ack + pn_build_frame(want + ack, body, sizeof body - 1u);
    wire[n - 2u] ^= 1u;    /* bad DCS: same binary isolation, no lock */
    mtu_cdc_host_write(wire, n);
    crun(10u);
    CHECK(!mtu.host_in_n && !g_reboots && !g_bootsels, "bad DCS cannot expose payload to the console");
    wire[n - 2u] ^= 1u;
    exchange("ping\n", "ping\r\nok pong\r\n");
    const uint32_t from = mtu.host_in_n, lines = usb_cdc_stats()->lines;
    wire[4] ^= 1u;   /* bad LCS: even the apparent commands after the failed header are untrusted */
    mtu_cdc_host_write(wire, n);
    crun(10u);
    CHECK(mtu.host_in_n == from && !g_reboots && !g_bootsels, "bad LCS cannot expose PN532 payload");
    wire[4] ^= 1u;
    crun(210u);
    exchange("boo", "boo");
    const uint32_t binary = mtu.host_in_n;
    /* A split libnfc wake, even after an abandoned command. */
    exchange("U", "");
    exchange("U", "");
    static const uint8_t zeros[14] = { 0 };
    mtu_cdc_host_write(zeros, sizeof zeros);
    crun(5u);
    for (unsigned i = 0; i < n; i++) {
        mtu_cdc_host_write(&wire[i], 1u);
        crun(1u);
    }
    crun(10u);
    CHECK(mtu.host_in_n == binary + len && !memcmp(mtu.host_in + binary, want, len), "only ACK and exact PN532 echo");
    exchange("\nboot\nreset\n/ver\nping\npi\t\n\t", "");
    CHECK(usb_cdc_stats()->lines == lines && !g_reboots && !g_bootsels && !usb_cdc_log_on(),
          "no command inside the first frame or after PN532 lock");
}

/* the reservation: while a fetch is outstanding the /log mirror leaves room for its answer */
static void sniff_tx_outstanding(void)
{
    static uint8_t rbuf[1024];
    rf_sniff_ring_t *r = rf_dispatch_sniff_ring();
    CHECK(rf_sniff_ring_init(r, rbuf, sizeof rbuf), "outstanding: sniff ring");
    rf_dispatch_sniff_ring_set(true);
    for (unsigned k = 0; k < 32u; k++) {        /* one fetch, 768 B of text */
        rf_sniff_rec_t h = { 0x1000u + k, 0x03u, 1u, 0u };
        (void)rf_sniff_rec_put(r, &h, (const uint8_t *)0, (const uint8_t *)0);
    }
    const uint32_t from = g_ctext_n, drop0 = usb_cdc_stats()->tx_dropped, log0 = usb_cdc_stats()->log_bytes;
    mtu.host_reads = false;
    cline("/sniff\r\n");
    crun_c0_busy(1u);                           /* core1 reads the line: the fetch is posted */
    for (unsigned i = 0; i < 30u; i++) {        /* the mirror writes meanwhile (UART drain at 921600) */
        (void)rf_log_write("log text while the host is busy\r\n", 33);
        crun_c0_busy(1u);
    }
    const uint32_t logged = usb_cdc_stats()->log_bytes - log0;
    CHECK(logged > 512u, "outstanding: the mirror wrote meanwhile (%u B)", (unsigned)logged);
    crun(20u);                                  /* core0 answers */
    mtu.host_reads = true;
    crun(50u);
    static uint32_t t[64];
    const unsigned n = sniff_tx_lines(from, t, 64u);
    bool order = n == 32u;
    for (unsigned i = 0; order && i < n; i++) order = t[i] == 0x1000u + i;
    CHECK(order && rf_sniff_ring_used(r) == 0u, "outstanding: the answer's 32 lines delivered (%u)", n);
    CHECK(usb_cdc_stats()->tx_dropped == drop0, "outstanding: no line dropped (tx_dropped +%u)",
          (unsigned)(usb_cdc_stats()->tx_dropped - drop0));
    rf_dispatch_sniff_ring_set(false);
}
static void sc_sniff_tx(void)
{
    uboot(0u, 0u);
    /* the reviewer's probe: 144-bit records (29 B, 70 B of text), five pipelined fetches */
    sniff_tx_case("144-bit", 144u, 32u, 5u, false);
    /* the densest text: header-only records (8 B -> 24 B of text, 768 B per 256 B fetch) */
    sniff_tx_case("header-only", 0u, 128u, 6u, false);
    /* with the /log mirror writing into the same TX ring meanwhile */
    cline("/log\r\n");
    crun(5u);
    CHECK(ctext_has("log on\r\n"), "/log on");
    sniff_tx_case("header-only + /log", 0u, 128u, 6u, true);
    sniff_tx_case("8-bit + /log", 8u, 96u, 6u, true);
    sniff_tx_outstanding();
}

/* M3-S7c /stats (usb_cdc.c header, rf_stats.h): the dump's exact text; a host that stops reading (every
 * line delivered whole, in order, none dropped, the next console line held until the end); a DTR drop
 * while core0 still owns the lent buffer (its late answer consumed silently, the next line waits for it);
 * a DTR drop mid-dump (abandoned, the next /stats complete); "stats busy" with the request lane full. */
static char g_sexp[16384];
static const char *stats_expect(unsigned nf)
{
    int k = snprintf(g_sexp, sizeof g_sexp, "/stats\r\nstats c0 none\r\n");
    for (unsigned i = 0; i < nf; i++) {
        k += snprintf(g_sexp + k, sizeof g_sexp - (size_t)k, "stats f%02u", i);
        for (unsigned j = 0; j < 16u; j++)
            k += snprintf(g_sexp + k, sizeof g_sexp - (size_t)k, " counter_k_%02u=%u", j, 1000u * i + j);
        k += snprintf(g_sexp + k, sizeof g_sexp - (size_t)k, "\r\n");
    }
    (void)snprintf(g_sexp + k, sizeof g_sexp - (size_t)k,
                   "stats stack c0_used=1200 c0_size=4096 c1_used=900 c1_size=2048\r\nstats end\r\n");
    return g_sexp;
}
static unsigned count_from(uint32_t from, const char *s)
{
    unsigned n = 0;
    g_ctext[g_ctext_n] = 0;
    for (const char *p = &g_ctext[from]; (p = strstr(p, s)) != (const char *)0; p++) n++;
    return n;
}
static void sc_stats(void)
{
    uboot(0u, 0u);
    /* 1. the dump */
    g_fake_n = 3u;
    uint32_t from = g_ctext_n;
    const uint32_t cmds0 = usb_cdc_stats()->cmds;
    cline("/stats\r\n");
    crun(10u);
    g_ctext[g_ctext_n] = 0;
    CHECK(strcmp(&g_ctext[from], stats_expect(3u)) == 0, "/stats: the dump\n%s", &g_ctext[from]);
    CHECK(usb_cdc_stats()->cmds == cmds0 + 1u, "one console command");
    exchange("/stats unknown\n/stats tag extra\n/stats toolong\n",
             "/stats unknown\r\nerr\r\n/stats tag extra\r\nerr\r\n/stats toolong\r\nerr\r\n");
    exchange("/stats reader\n", "/stats reader\r\nstats c0 none\r\nstats end\r\n");
    exchange("/stats  stack \n", "/stats  stack \r\nstats stack c0_used=1200 c0_size=4096 c1_used=900 c1_size=2048\r\nstats end\r\n");
    from = g_ctext_n;
    cline("stats f02\nping\n");
    crun_c0_busy(20u);
    CHECK(count_from(from, "stats f02 counter_k_00=2000") == 1u &&
          count_from(from, "stats end\r\nping\r\nok pong\r\n") == 1u &&
          count_from(from, "stats c0") == 0u && !rf_mb_req_count(RF_LANE_REQ),
          "local group never waits for a busy RF core and typed-ahead input stays ordered");

    /* 2. the host stops reading: 20 groups (~6.9 KB) through the 1 KB ring; "/ver" typed behind it */
    g_fake_n = 20u;
    from = g_ctext_n;
    const uint32_t drop0 = usb_cdc_stats()->tx_dropped;
    mtu.host_reads = false;
    cline("/stats\r\n/ver\r\n");
    crun(50u);
    CHECK(count_from(from, "stats end") == 0u && count_from(from, "/ver") == 0u, "host not reading: dump waits");
    mtu.host_reads = true;
    crun(200u);
    g_ctext[g_ctext_n] = 0;
    const char *e = stats_expect(20u);
    CHECK(strncmp(&g_ctext[from], e, strlen(e)) == 0, "backpressure: every line whole, in order (%u B)",
          (unsigned)(g_ctext_n - from));
    CHECK(strncmp(&g_ctext[from + strlen(e)], "/ver\r\nver rf2040", 16) == 0, "/ver answered after /stats end");
    CHECK(usb_cdc_stats()->tx_dropped == drop0, "nothing dropped (+%u)", (unsigned)(usb_cdc_stats()->tx_dropped - drop0));

    /* 3. DTR drop while the op is outstanding (core0 busy) */
    g_fake_n = 1u;
    cline("/stats\r\n");
    crun_c0_busy(3u);
    mtu_dtr(false);
    crun_c0_busy(3u);
    mtu_dtr(true);
    crun_c0_busy(3u);
    from = g_ctext_n;
    cline("/ver\r\n");
    crun_c0_busy(5u);
    CHECK(count_from(from, "/ver") == 0u, "the next line waits for core0's answer (lent buffer)");
    crun(20u);
    CHECK(count_from(from, "/stats") == 0u && count_from(from, "ver rf2040") == 1u,
          "the late answer consumed silently, then /ver");

    /* 4. DTR drop mid-dump: abandoned (the rest is never formatted, so nothing is counted as dropped) */
    g_fake_n = 20u;
    from = g_ctext_n;
    const uint32_t drop4 = usb_cdc_stats()->tx_dropped;
    mtu.host_reads = false;
    cline("/stats\r\n");
    crun(30u);
    mtu_dtr(false);
    crun(5u);
    mtu.host_reads = true;
    mtu_dtr(true);
    crun(50u);
    CHECK(count_from(from, "stats end") == 0u && usb_cdc_stats()->tx_dropped == drop4,
          "the dump abandoned at the DTR drop (tx_dropped +%u)", (unsigned)(usb_cdc_stats()->tx_dropped - drop4));
    from = g_ctext_n;
    g_fake_n = 2u;
    cline("/stats\r\n");
    crun(20u);
    g_ctext[g_ctext_n] = 0;
    CHECK(strcmp(&g_ctext[from], stats_expect(2u)) == 0, "the next /stats complete\n%s", &g_ctext[from]);

    /* 5. the request lane full: "stats busy" */
    unsigned filled = 0;
    for (;;) {
        rf_req_t rq = { (uint8_t)RF_OP_STATS, (uint8_t)RF_SRC_CDC, rf_mb_next_seq(RF_SRC_CDC), { 0u, 0u, 0u },
                        (void *)0 };
        if (!rf_mb_req_push(RF_LANE_REQ, &rq)) break;
        filled++;
    }
    from = g_ctext_n;
    cline("/stats\r\n");
    crun_c0_busy(5u);
    CHECK(filled > 0u && count_from(from, "stats busy\r\n") == 1u && count_from(from, "stats c0") == 0u,
          "lane full (%u): /stats busy", filled);
    crun(50u);                                  /* core0 rejects the fillers (CDC responses of no session) */
    from = g_ctext_n;
    cline("/stats\r\n");
    crun(20u);
    g_ctext[g_ctext_n] = 0;
    CHECK(strcmp(&g_ctext[from], stats_expect(2u)) == 0, "then /stats again\n%s", &g_ctext[from]);

    /* 6. the reservation (tx_room, D-S7c.6): core0 answers late while the /log mirror writes and the host
     *    is not reading. The mirror leaves RF_STATS_LINE_MAX free, so the first group line (396 B) is
     *    queued as soon as the answer comes, inside the 1536 B the device holds (1024 B ring + 512 B
     *    FIFO) before the host reads again; without the reservation the mirror fills all of it first. */
    cline("/log\r\n");
    crun(5u);
    CHECK(count_from(from, "log on\r\n") == 1u, "/log on");
    g_fake_n = 2u;
    from = g_ctext_n;
    const uint32_t drop6 = usb_cdc_stats()->tx_dropped, log6 = usb_cdc_stats()->log_bytes;
    mtu.host_reads = false;
    cline("/stats\r\n");
    crun_c0_busy(1u);                           /* core1 reads the line: RF_OP_STATS posted */
    for (unsigned i = 0; i < 60u; i++) {        /* the mirror writes meanwhile */
        (void)rf_log_write("log text while the host is busy\r\n", 33);
        crun_c0_busy(1u);
    }
    CHECK(usb_cdc_stats()->log_bytes - log6 > 1000u, "the mirror wrote meanwhile (%u B)",
          (unsigned)(usb_cdc_stats()->log_bytes - log6));
    crun(20u);                                  /* core0 answers, the host still not reading */
    mtu.host_reads = true;
    crun(100u);
    g_ctext[g_ctext_n] = 0;
    const char *f0 = strstr(&g_ctext[from], "stats f00 ");
    const char *f0e = f0 != (const char *)0 ? strstr(f0, "\r\n") : (const char *)0;
    CHECK(f0e != (const char *)0 && (uint32_t)(f0e + 2 - &g_ctext[from]) <= 1024u + 512u,
          "the first group line was queued before the host read again (ends at %d)",
          f0e != (const char *)0 ? (int)(f0e + 2 - &g_ctext[from]) : -1);
    CHECK(count_from(from, "stats f01 ") == 1u && count_from(from, "stats stack ") == 1u &&
              count_from(from, "stats end\r\n") == 1u && usb_cdc_stats()->tx_dropped == drop6,
          "with the mirror: the whole dump, nothing dropped (+%u)", (unsigned)(usb_cdc_stats()->tx_dropped - drop6));

    /* 7. the oversized hook group is skipped, not waited for (D-S7c.6), with the host not reading: 4 fake
     *    groups plus echo put 1241 B through the "stack" line into the 1536 B the device holds (each fake
     *    line was written with >= 395 B free), leaving 295 B: the end line (11 B) fits, the oversized group's worst
     *    case (543 B) never would. The dump must finish (the console then reads "/ver") before the host
     *    reads; a printer that waits for 543 B free stalls until the host reads. */
    mtu_dtr(false);                             /* /log off (a DTR edge, §6.2) */
    crun(2u);
    mtu_dtr(true);
    crun(5u);
    g_fake_n = 4u;
    from = g_ctext_n;
    const uint32_t lines7 = usb_cdc_stats()->lines, drop7 = usb_cdc_stats()->tx_dropped;
    mtu.host_reads = false;
    cline("/stats\r\n/ver\r\n");
    crun(50u);
    CHECK(count_from(from, "/stats") == 0u, "host not reading: nothing reached it yet");
    CHECK(usb_cdc_stats()->lines == lines7 + 2u,
          "the dump ended with the host stalled (oversized group skipped): /ver read (lines +%u)",
          (unsigned)(usb_cdc_stats()->lines - lines7));
    mtu.host_reads = true;
    crun(100u);
    g_ctext[g_ctext_n] = 0;
    const char *e7 = stats_expect(4u);
    CHECK(strlen(e7) == 1252u && strncmp(&g_ctext[from], e7, strlen(e7)) == 0 &&
              strncmp(&g_ctext[from + strlen(e7)], "/ver\r\nver rf2040", 16) == 0 && usb_cdc_stats()->tx_dropped == drop7,
          "then the whole dump (%u B), /ver after it, nothing dropped", (unsigned)strlen(e7));
}

static void sc_uart_libnfc(void)
{
    mtu_reset();
    pn_rx_init(&g_ch);
    for (unsigned i = 0; i < sizeof g_sc / sizeof g_sc[0]; i++) {
        if (strcmp(g_sc[i].name, "libnfc") == 0) g_sc[i].fn();
    }
}

#include "aime_usb.h"

static void sc_binary_aime(void)
{
    uboot(0u, 0u);
    mtu_cdc_host_write("\xe0\x01reset\n/bootsel\n", 17u);
    crun(10u);
    CHECK(!mtu.host_in_n && !g_reboots && !g_bootsels, "bad E0 length never executes text");
    crun(210u);
    static const char bad_plen[] = "\xe0\x05\0\1\x30\3\0ping\r\n";
    mtu_cdc_host_write(bad_plen, sizeof bad_plen - 1u);
    crun(10u);
    mtu_cdc_host_write("ping\n", 5u);
    crun(10u);
    CHECK(!mtu.host_in_n && !usb_cdc_stats()->lines, "inconsistent E0 lengths guard trailing text");
    crun(210u);
    static const char p[] = "\nboot\nreset\r/bootsel\n/reboot\n/log\nping\n";
    uint8_t wire[513];
    const unsigned n = awire(wire, 1u, AIME_CMD_FW_VERSION, -1, p, sizeof p - 1u);
    wire[n - 1u] ^= 1u;
    mtu_cdc_host_write(wire, n);
    crun(10u);
    CHECK(!mtu.host_in_n && !g_reboots && !g_bootsels, "bad checksum cannot expose Aime payload to the console");
    wire[n - 1u] ^= 1u;
    exchange("/reboo", "/reboo");
    const unsigned binary = mtu.host_in_n;
    for (unsigned i = 0; i < n; i++) {
        mtu_cdc_host_write(&wire[i], 1u);
        crun(1u);
    }
    crun(10u);
#if RF2040_AIME_CMD
    const uint8_t fw = 0x94;
    const unsigned k = awire(wire, 1u, AIME_CMD_FW_VERSION, 0, &fw, 1u);
    CHECK(mtu.host_in_n == binary + k && !memcmp(mtu.host_in + binary, wire, k), "only the Aime version reply");
    exchange("\nboot\nreset\n/ver\nping\n", "");
#else
    CHECK(mtu.host_in_n == binary, "Aime disabled: no response to binary noise");
    uint8_t a[PN532_BODY_MAX];
    CHECK(CCMD(a, 50u, "GetFirmwareVersion", 0xd4, 0x02) == 6u, "PN532 still available");
#endif
    CHECK(!usb_cdc_stats()->lines && !g_reboots && !g_bootsels && !usb_cdc_log_on(),
          "binary input never acts as console commands");
}

#if RF2040_AIME_CMD
static void sc_aime_cdc(void)
{
    uboot(0u, 0u);
    uint8_t w[513], ans[PN532_BODY_MAX];
    const uint8_t fw = 0x94;
    const unsigned n = awire(w, 0xd0, AIME_CMD_FW_VERSION, -1, NULL, 0);
    /* Bad checksum and a truncated frame (including an unfinished escape) never lock CDC. */
    w[n - 1] ^= 1;
    mtu_cdc_host_write(w, n);
    mtu_cdc_host_write(w, 3);
    crun(AIME_RX_GAP_MS + 5u);
    CHECK(mtu.host_in_n == 0u, "no response to invalid frames");
    cline("/ver\r\n/log\r\n");
    crun(5u);
    CHECK(ctext_has("ver rf2040") && usb_cdc_log_on(), "console still available after timeout");
    acheck(AIME_CMD_FW_VERSION, NULL, 0, 0, &fw, 1);
    CHECK(!usb_cdc_log_on(), "no log mirror mixed into Aime replies");
    const unsigned from = mtu.host_in_n;
    (void)rf_log_write("Aime only\n", 10);
    cline("\n/bootsel\n");
    cframe((const uint8_t[]){ 0xd4, 0x02 }, 2u);
    crun(5u);
    CHECK(!g_bootsels && mtu.host_in_n == from, "Aime owns the stream until DTR changes");
    /* Abandon a poll while core0 still owns the request and reopen immediately. */
    acheck(AIME_CMD_RADIO_ON, NULL, 0, 0, NULL, 0);
    const unsigned old = mtu.host_in_n;
    mtu_cdc_host_write(w, awire(w, 0x21, AIME_CMD_POLL, -1, NULL, 0));
    for (unsigned i = 0; i < 28; i++)
        mtu_cdc_host_write(w, awire(w, i, AIME_CMD_RADIO_ON, -1, NULL, 0));
    crun_c0_busy(3u);
    CHECK(rf_mb_req_count(RF_LANE_REQ) != 0u, "poll waiting for core0");
    mtu_dtr(false);
    crun_c0_busy(2u);
    mtu_dtr(true);
    crun_c0_busy(2u);
    cline("/ver\n");
    crun(30u);
    CHECK(!g_field && count_from(old, "ver rf2040") == 1u && mtu.host_in[old] == '/',
          "no stale response after DTR, field off and console ready");
    /* Both an E0 and a console line can occur inside the very first PN532 frame. */
    CHECK(CCMD(ans, 50u, "PN532 containing E0", 0xd4, 0x00, 0x00, 0xe0, 0x18, '\n', '/', 'v', 'e', 'r', '\n') == 11u &&
          ans[1] == 1u && ans[3] == 0xe0 && !memcmp(ans + 6, "/ver\n", 5), "Diagnose echoes binary and text verbatim");
    const unsigned before = mtu.host_in_n;
    mtu_cdc_host_write(w, awire(w, 1, AIME_CMD_FW_VERSION, -1, NULL, 0));
    crun(5u);
    CHECK(mtu.host_in_n == before, "PN532 owns CDC until the next DTR edge");

    /* The old PN532 reply queues field-off. It must precede Aime's new radio-on. */
    CHECK(CCMD(ans, 50u, "PN532 field on", 0xd4, 0x32, 1, 1) == 2u && g_field, "PN532 field on");
    cframe((const uint8_t[]){ 0xd4, 0x4a, 1, 0 }, 4);
    crun_c0_busy(5u);
    CHECK(rf_mb_req_count(RF_LANE_REQ) == 1u, "PN532 operation pending");
    mtu_dtr(false);
    crun_c0_busy(2u);
    mtu_dtr(true);
    crun_c0_busy(2u);
    mtu_cdc_host_write(w, awire(w, 8, AIME_CMD_RADIO_ON, -1, NULL, 0));
    crun_c0_busy(2u);
    CHECK(rf_mb_req_count(RF_LANE_REQ) == 1u, "Aime waits for the previous session's cleanup");
    crun(30u);
    CHECK(g_field, "no orphaned PN532 field-off after Aime's new field-on");
}

static void sc_aime_felica(void)
{
    uboot(0u, 0u);
    g_card = false;
    static const uint8_t idm[8] = { 0x01, 0x2e, 0xd0, 0xe0, 0x0a, 0x23, 0x80, 0x91 };
    CHECK(airfelica_add_card(&g_air_f, idm, 0u) == 0, "add FeliCa test card");
    g_card_f = true;
    const felica_card_t *card = &g_air_f.cards[0].card;
    uint8_t expected[19] = { 1, 0x20, 16 };
    memcpy(expected + 3, card->idm, 8);
    memcpy(expected + 11, card->pmm, 8);
    acheck(AIME_CMD_RADIO_ON, NULL, 0, 0, NULL, 0);
    acheck(AIME_CMD_POLL, NULL, 0, 0, expected, sizeof expected);
    CHECK(g_f_xfers && g_air_f.last_cmd_len == 6u, "poll reached FeliCa air");
    uint8_t thru[14] = { 0, 0, 0, 0, 0, 0, 0, 0, 6, 0, 0xff, 0xff, 0, 0 };
    memcpy(thru, card->idm, 8);
    expected[1] = 18;
    expected[2] = 1;
    acheck(AIME_CMD_FELICA_THRU, thru, sizeof thru, 0, expected + 1, 18);
    acheck(AIME_CMD_RADIO_OFF, NULL, 0, 0, NULL, 0);
    CHECK(!g_field, "Aime field off");
}

static void sc_aime_flow(void)
{
    uboot(0u, 0u);
    uint8_t w[513];
    mtu.host_reads = false;
    for (unsigned i = 0; i < 240; i++)
        mtu_cdc_host_write(w, awire(w, i, AIME_CMD_HW_VERSION, -1, NULL, 0));
    crun(200u);
    CHECK(mtu.host_in_n == 0u && mtu.rx_head != mtu.rx_tail, "slow host backpressures RX");
    mtu.host_reads = true;
    crun(500u);
    unsigned off = 0;
    for (unsigned i = 0; i < 240; i++) {
        unsigned n = awire(w, i, AIME_CMD_HW_VERSION, 0, "837-15396", 9);
        CHECK(off + n <= mtu.host_in_n && !memcmp(mtu.host_in + off, w, n), "ordered response %u", i);
        off += n;
    }
    CHECK(off == mtu.host_in_n && usb_cdc_stats()->tx_dropped == 0, "no partial or dropped replies");
    /* Full lane, including a close which must retry when credit returns. */
    for (;;) {
        const rf_req_t rq = { .op = RF_OP_NOP, .src = RF_SRC_CDC, .seq = rf_mb_next_seq(RF_SRC_CDC) };
        if (!rf_mb_req_push(RF_LANE_REQ, &rq)) break;
    }
    mtu_cdc_host_write(w, awire(w, 1, AIME_CMD_RADIO_ON, -1, NULL, 0));
    crun_c0_busy(5u);
    unsigned n = awire(w, 1, AIME_CMD_RADIO_ON, AIME_STATUS_CARD_ERR, NULL, 0);
    CHECK(mtu.host_in_n == off + n && !memcmp(mtu.host_in + off, w, n), "mailbox full gives framed error");
    mtu_dtr(false);
    crun_c0_busy(2u);
    mtu_dtr(true);
    crun_c0_busy(2u);
    cline("/ver\n");
    crun(30u);
    CHECK(ctext_has("ver rf2040") && !g_field, "close retried after credit returned");
}
#else
static void sc_aime_off(void)
{
    uboot(0u, 0u);
    static const uint8_t version[] = { 0xe0, 5, 0, 1, 0x30, 0, 0x36 };
    mtu_cdc_host_write(version, sizeof version);
    crun(10u);
    CHECK(mtu.host_in_n == 0u, "default CDC ignores Aime");
    uint8_t a[PN532_BODY_MAX];
    CHECK(CCMD(a, 50u, "GetFirmwareVersion", 0xd4, 0x02) == 6, "PN532 still active");
}
#endif

#if RF2040_READER_CMD
/* ================================================================ reader console (RF2040_READER_CMD) */
static const char *since(uint32_t from)
{
    g_ctext[g_ctext_n] = 0;
    return &g_ctext[from];
}
static void info_expect(char *b, size_t n, const char *mode, const char *reader)
{
    (void)snprintf(b, n, "info\r\nok fw=rf2040-m3-r%u version=" RF2040_FW_VERSION " mode=%s keys=none hw=rf2040 carrier=" RF_CARRIER_NAME " aime=%s reader=%s console=partial\r\n",
                   (unsigned)RF_SYS_PER_FC, mode,
#if RF2040_AIME_CMD
                   "on",
#else
                   "off",
#endif
                   reader);
}
#endif

#if RF2040_READER_CMD && !FWTEST_READER_REAL
/* docs/reader-console.md §1.1, §3, §5: the console flow of `reader ...` over the real dispatcher and
 * rf_pn532_be (field switches reach the air model: g_field) with tests/host/fake_reader_cmd.c as reader_cmd.c
 * (scripted steps: udump <n> = n paced steps of 576 B, vinv = ABORTED; fake_reader_cmd.h). */
#include "fake_reader_cmd.h"

static bool job_wiped(void)
{
    if (frd.job == (const reader_job_t *)0) return false;
    const uint8_t *p = (const uint8_t *)frd.job;
    for (size_t i = 0; i < sizeof *frd.job; i++)
        if (p[i] != 0u) return false;
    return true;
}
/* the fake's text of `reader udump <n>` steps [s0, s1) and, at the end, its status line */
static char g_udump[64 * 1024];
static const char *udump_text(unsigned s0, unsigned s1, bool status)
{
    size_t k = 0;
    for (unsigned st = s0; st < s1; st++) {
        for (unsigned l = 0; l < FRD_LINES; l++) {
            k += (size_t)snprintf(g_udump + k, sizeof g_udump - k, "%02u %02u ", st, l);
            for (unsigned c = 6u; c < 62u; c++) g_udump[k++] = (char)('A' + (st + l + c) % 26u);
            g_udump[k++] = '\r';
            g_udump[k++] = '\n';
        }
    }
    if (status) k += (size_t)snprintf(g_udump + k, sizeof g_udump - k, "ok steps=%u\r\n", s1);
    g_udump[k] = '\0';
    return g_udump;
}
/* the commands: local replies, a session's steps, the reply bytes, the job wiped, info / help */
static void sc_reader(void)
{
    uboot(0u, 0u);
    frd_reset();
    char info[192];
    exchange("reader open\r\n", "reader open\r\nok mode=reader\r\n");
    CHECK(frd.steps == 1u && frd.last_owner_ok == 1u && frd.last_cmd == RDC_OPEN, "open: one step, owner_ok");
    info_expect(info, sizeof info, "reader", "usb");
    exchange("info\r\n", info);
    exchange("reader poll\r\n", "reader poll\r\nok cards=0\r\n");
    CHECK(g_field && frd.field_on == 1u, "poll: the field on through rf_pn532_be");
    exchange("reader stop\r\n", "reader stop\r\nok\r\n");
    exchange("reader\r\n", "reader\r\nerr parse\r\n");
    exchange("reader fwblk 1 00\r\n", "reader fwblk 1 00\r\nerr unsupported\r\n");
    exchange("reader open now\r\n", "reader open now\r\nerr parse\r\n");
    CHECK(frd.steps == 2u && frd.parses == 6u, "local replies never reach core0 (steps %u parses %u)", frd.steps,
          frd.parses);
    /* words squeezed for the parser (single spaces, none trailing); the job (its key) wiped after it */
    exchange("  reader   mblk  4 b   A0A1A2A3A4A5   \r\n",
             "  reader   mblk  4 b   A0A1A2A3A4A5   \r\nblk 04 A0A1A2A3A4A5\r\nok\r\n");
    CHECK(!memcmp(frd.key_seen, "\xA0\xA1\xA2\xA3\xA4\xA5", 6) && job_wiped(), "mblk: key lent, the job wiped after");
    exchange("reader vinv\r\n", "reader vinv\r\nerr rf\r\n");
    CHECK(frd.aborted == 1u && job_wiped(), "an ABORTED step: err rf, the command ends, the job wiped");
    exchange("reader poll\r\n", "reader poll\r\nok cards=0\r\n");
    exchange("reader close\r\n", "reader close\r\nok mode=idle\r\n");
    CHECK(!g_field && frd.field_off == 1u, "close: the session's field off");
    exchange("reader poll\r\n", "reader poll\r\nerr reader-closed\r\n");
    info_expect(info, sizeof info, "idle", "none");
    exchange("info\r\n", info);
    /* help: one line; help reader: the list, within its reservation */
    uint32_t from = g_ctext_n;
    cline("help\r\n");
    crun(30u);
    const char *h = since(from);
    const char *end = strstr(h, "\r\nok\r\n");
    CHECK(end && !end[6] && strstr(h, "\r\n  reader     help reader\r\n"), "help: the reader line");
    /* FeLeeCa's capability probes search the plain help for these (web core/board.js PROBES; review conf-2) */
    static const char *const probes[] = { "reader stop", "reader vinv", "reader fsys" };
    for (unsigned i = 0; i < sizeof probes / sizeof probes[0]; i++)
        CHECK(strstr(h, probes[i]) != (const char *)0, "help lists %s", probes[i]);
    static const char *const names[] = { "open", "close", "stop", "poll", "fpoll", "fblk", "fread", "fsys", "uinfo", "upage",
                                         "udump", "mblk", "vinv", "vinfo", "vblk", "vdump", "dac" };
    for (unsigned i = 0; i < sizeof names / sizeof names[0]; i++) {
        char w[32];
        (void)snprintf(w, sizeof w, "reader %s%c", names[i], i + 1u < sizeof names / sizeof names[0] ? ',' : '\r');
        CHECK(strstr(h, w) != (const char *)0, "help names %s", w);
    }
    from = g_ctext_n;
    cline("help  reader \r\n");
    crun(30u);
    h = since(from);
    end = strstr(h, "\r\nok\r\n");
    CHECK(!strncmp(h, "help  reader \r\n  reader open|close [force] ", 43) && end && !end[6] && !strstr(h, "/ver"),
          "help reader: the reader list then ok\n%s", h);
    static const char *const words[] = { "open|close", "stop", "poll", "fpoll", "fblk", "fread", "fsys", "uinfo", "upage",
                                         "udump", "mblk", "vinv", "vinfo", "vblk", "vdump", "dac" };
    for (unsigned i = 0; i < sizeof words / sizeof words[0]; i++) {
        char w[32];
        (void)snprintf(w, sizeof w, "\r\n  reader %s ", words[i]);
        CHECK(strstr(h, w) != (const char *)0, "help reader lists %s", words[i]);
    }
    CHECK(usb_cdc_stats()->tx_dropped == 0u, "nothing dropped");
}

/* a paced reply across TX-ring backpressure; typed-ahead lines after it, in order; the mirror cannot take
 * an outstanding answer's room */
static void sc_reader_paced(void)
{
    uboot(0u, 0u);
    frd_reset();
    exchange("reader open\r\n", "reader open\r\nok mode=reader\r\n");
    uint32_t from = mtu.host_in_n;
    const uint32_t drop0 = usb_cdc_stats()->tx_dropped, lines0 = usb_cdc_stats()->lines;
    mtu.host_reads = false;
    cline("reader udump 6\r\n\tping\r\nreader poll\r\n");
    crun(50u);
    CHECK(frd.steps == 3u, "host not reading: two 576 B steps fit the ring + FIFO, the third waits for room (%u)",
          frd.steps - 1u);
    CHECK(usb_cdc_stats()->lines == lines0 + 1u, "typed-ahead lines not read during the paced reply");
    mtu.host_reads = true;
    crun(300u);
    static char want[16384];
    (void)snprintf(want, sizeof want, "reader udump 6\r\n%sping\r\nok pong\r\nreader poll\r\nok cards=0\r\n",
                   udump_text(0u, 6u, true));
    const uint32_t got = mtu.host_in_n - from;
    CHECK(got == strlen(want) && !memcmp(&mtu.host_in[from], want, got), "paced reply then the typed-ahead lines, "
          "exact (%u of %u B)", (unsigned)got, (unsigned)strlen(want));
    CHECK(frd.steps == 1u + 6u + 1u && usb_cdc_stats()->tx_dropped == drop0 && job_wiped(), "6 steps, nothing dropped");

    /* the mirror writes while steps are outstanding (core0 busy) and the host is not reading */
    exchange("/log\r\n", "/log\r\nlog on\r\n");
    from = g_ctext_n;
    const uint32_t log0 = usb_cdc_stats()->log_bytes, drop1 = usb_cdc_stats()->tx_dropped;
    mtu.host_reads = false;
    cline("reader udump 3\r\n");
    for (unsigned s = 0; s < 3u; s++) {
        crun_c0_busy(1u);                        /* the step posted, not run */
        /* step 0: more text than the ring + FIFO hold (~1.7 KB): without the reservation the mirror would
         * leave less than the answer */
        for (unsigned i = 0; i < (s == 0u ? 50u : 10u); i++) {
            (void)rf_log_write("log text while the host is busy\r\n", 33);
            crun_c0_busy(1u);
        }
        crun(5u);                                /* core0 answers it */
    }
    mtu.host_reads = true;
    crun(300u);
    CHECK(usb_cdc_stats()->log_bytes - log0 > 300u, "the mirror wrote meanwhile (%u B)",
          (unsigned)(usb_cdc_stats()->log_bytes - log0));
    const char *t = since(from);
    for (unsigned s = 0; s < 3u; s++) {
        char one[1024];
        (void)snprintf(one, sizeof one, "%s", udump_text(s, s + 1u, false));
        CHECK(strstr(t, one) != (const char *)0, "with the mirror: step %u whole", s);
    }
    CHECK(strstr(t, "\r\nok steps=3\r\n") && usb_cdc_stats()->tx_dropped == drop1,
          "with the mirror: the status line, nothing dropped (+%u)", (unsigned)(usb_cdc_stats()->tx_dropped - drop1));
}

/* Cancellation must survive packet fragmentation, backpressure and a
 * command that has already been handed to core0. */
static void sc_reader_stop(void)
{
    uboot(0u, 0u);
    frd_reset();
    exchange("reader open\r\n", "reader open\r\nok mode=reader\r\n");
    exchange("reader poll\r\n", "reader poll\r\nok cards=0\r\n");
    const unsigned steps = frd.steps;
    uint32_t from = g_ctext_n;
    cline("reader udump 20\r");
    crun_c0_busy(2u);
    cline("\nrea");
    crun_c0_busy(2u);
    cline("der sto");
    crun_c0_busy(2u);
    cline("p\r\nping\r\n");
    crun_c0_busy(3u);
    CHECK(frd.steps == steps && rf_mb_req_count(RF_LANE_REQ) == 1u &&
          !strcmp(since(from), "reader udump 20\r\n"), "wait for the outstanding loan before reuse");
    crun(50u);
    CHECK(frd.steps == steps && job_wiped() && g_field &&
          !strcmp(since(from), "reader udump 20\r\nerr cancelled\r\nreader stop\r\nok\r\nping\r\nok pong\r\n"),
          "split stop, next command in order, no stale step [%s]", since(from));
    exchange("reader poll\n", "reader poll\r\nok cards=0\r\n");

    from = g_ctext_n;
    mtu.host_reads = false;
    cline("reader udump 20\r\n");
    crun(50u);
    const unsigned waiting = frd.steps;
    cline("\x03ping\n");
    crun(20u);
    mtu.host_reads = true;
    crun(100u);
    static char want[4096];
    (void)snprintf(want, sizeof want, "reader udump 20\r\n%serr cancelled\r\nping\r\nok pong\r\n",
                   udump_text(0u, 2u, false));
    CHECK(frd.steps == waiting && g_field && job_wiped() && !strcmp(since(from), want),
          "Ctrl-C between steps stops without extra data, field stays on");

    /* A stop prefix is not a cancellation. Even if the host pauses the
     * echo resumes once the original reply ends. */
    (void)snprintf(want, sizeof want, "reader udump 2\r\n%sreader st", udump_text(0u, 2u, true));
    exchange("reader udump 2\nreader st", want);
    exchange("opx\n", "opx\r\nerr unsupported\r\n");
    exchange("reader poll\n", "reader poll\r\nok cards=0\r\n");

    /* DTR wins over a pending cancellation and any buffered prefix. */
    cline("reader udump 10\nreader stop\n");
    crun_c0_busy(3u);
    mtu_dtr(false);
    crun_c0_busy(2u);
    mtu_dtr(true);
    from = g_ctext_n;
    crun(50u);
    CHECK(!*since(from) && !g_field && job_wiped() && !usb_cdc_stats()->tx_dropped,
          "no old cancellation, data or prefixes leak into a new session");
    exchange("ping\n", "ping\r\nok pong\r\n");
}

/* DTR edges: mid-step (the close after the outstanding answer, no stray text, the job not reused before it)
 * and between paced steps (abandoned, closed at once) */
static void sc_reader_dtr(void)
{
    uboot(0u, 0u);
    frd_reset();
    exchange("reader open\r\n", "reader open\r\nok mode=reader\r\n");
    exchange("reader poll\r\n", "reader poll\r\nok cards=0\r\n");
    CHECK(g_field, "field on");
    const unsigned st0 = frd.steps;
    cline("reader udump 10\r\n");
    crun_c0_busy(3u);
    CHECK(rf_mb_req_count(RF_LANE_REQ) == 1u, "step 1 posted, core0 busy");
    mtu_dtr(false);
    crun_c0_busy(2u);
    mtu_dtr(true);
    crun_c0_busy(2u);
    CHECK(rf_mb_req_count(RF_LANE_REQ) == 1u && frd.closes == 0u, "no close posted before the step's answer");
    const uint32_t from = mtu.host_in_n;
    cline("reader poll\r\n");
    crun_c0_busy(3u);
    CHECK(mtu.host_in_n == from && rf_mb_req_count(RF_LANE_REQ) == 1u,
          "a line typed after the re-open is not read (no echo) before the old step's answer");
    crun(50u);
    CHECK(frd.steps == st0 + 1u && frd.aborted == 0u, "the aborted step never ran; then the new line's step (%u)",
          frd.steps - st0);
    CHECK(frd.closes == 1u && !g_field, "the console close after the answer: field off");
    CHECK(mtu.host_in_n - from == 32u && !memcmp(&mtu.host_in[from], "reader poll\r\nerr reader-closed\r\n", 32u),
          "no stray text: only the new line's reply (%u B)", (unsigned)(mtu.host_in_n - from));

    /* between paced steps: the host stalled, no step outstanding */
    exchange("reader open\r\n", "reader open\r\nok mode=reader\r\n");
    mtu.host_reads = false;
    cline("reader udump 10\r\n");
    crun(50u);
    const unsigned st1 = frd.steps;
    CHECK(st1 == st0 + 1u + 1u + 2u, "two steps, then waiting for room (%u)", st1 - st0);
    mtu_dtr(false);
    crun(5u);
    mtu.host_reads = true;
    mtu_dtr(true);
    crun(20u);
    CHECK(frd.steps == st1 && frd.closes == 2u, "abandoned (no further step), the session closed");
    exchange("ping\r\n", "ping\r\nok pong\r\n");
    exchange("reader poll\r\n", "reader poll\r\nerr reader-closed\r\n");
    /* a DTR edge without a session: nothing posted */
    mtu_dtr(false);
    crun(5u);
    mtu_dtr(true);
    crun(5u);
    CHECK(frd.closes == 2u, "no close without a session");
}

/* the console locking to PN532 with a session open posts the close (no emulation restart: the binary host
 * owns the RF front end). A first frame answered on core1 (GetFirmwareVersion): the close finds the session
 * open and switches its field off. A first frame that is an RF op (InListPassiveTarget): that request ended
 * the session first (reader_cmd_lost), so the close switches nothing and the PN532 host keeps the field. */
static void sc_reader_lock(void)
{
    uboot(0u, 0u);
    frd_reset();
    exchange("reader open\r\n", "reader open\r\nok mode=reader\r\n");
    exchange("reader poll\r\n", "reader poll\r\nok cards=0\r\n");
    g_set.boot_mode = 0x0202u;                  /* would restart an NTAG215 from slot 2 */
    uint32_t reqs0 = rf_dispatch_stats()->reqs;
    uint8_t a[PN532_BODY_MAX];
    uint16_t n = CCMD(a, 50u, "GetFirmwareVersion", 0xD4, 0x02);
    crun(10u);
    CHECK(n == 6u && a[1] == 0x03, "PN532 answered");
    CHECK(rf_dispatch_stats()->reqs == reqs0 + 1u && frd.closes == 1u && frd.field_off == 1u && !g_field &&
              frd.lost == 0u, "GFV (core1 only): the console's close switched the session's field off, no restart "
          "(requests +%u)", (unsigned)(rf_dispatch_stats()->reqs - reqs0));
    mtu_dtr(false);
    crun(3u);
    mtu_dtr(true);
    crun(3u);
    CHECK(frd.closes == 1u, "the DTR edge after it: nothing open, nothing posted");
    exchange("reader open\r\n", "reader open\r\nok mode=reader\r\n");
    exchange("reader poll\r\n", "reader poll\r\nok cards=0\r\n");
    reqs0 = rf_dispatch_stats()->reqs;
    n = CCMD(a, 200u, "InListPassiveTarget", 0xD4, 0x4A, 0x01, 0x00);
    crun(10u);
    CHECK(n == 15u && a[2] == 1u, "InList answered (the NTAG215)");
    CHECK(rf_dispatch_stats()->reqs == reqs0 + 2u, "the PN532 request and the console's close (%u)",
          (unsigned)(rf_dispatch_stats()->reqs - reqs0));
    CHECK(frd.lost == 1u && frd.closes == 1u && frd.field_off == 1u && g_field,
          "InList ended the session first; the close found it lost: no field switch, no restart (lost %u closes %u "
          "off %u field %d)", frd.lost, frd.closes, frd.field_off, (int)g_field);
    g_set.boot_mode = 0u;

    /* review lifecycle-1: an InList with no card becomes a continuation that retries until the host's ACK-abort;
     * the lock's close (same source, after it) waits behind it in the dispatcher, so the binary host's bytes must
     * still be read while that close is outstanding (only a DTR edge's close holds the console) */
    mtu_dtr(false);
    crun(5u);
    mtu_dtr(true);
    crun(5u);
    exchange("reader open\r\n", "reader open\r\nok mode=reader\r\n");
    exchange("reader poll\r\n", "reader poll\r\nok cards=0\r\n");
    const unsigned closes0 = frd.closes;
    reqs0 = rf_dispatch_stats()->reqs;
    g_card = false;
    cflush();
    cframe((const uint8_t[]){ 0xD4, 0x4A, 0x01, 0x00 }, 4u);
    const ev_t *e = cnext(10u);
    CHECK(e != (const ev_t *)0 && e->kind == PN_RX_ACK, "InList (no card) ACKed");
    crun(50u);
    CHECK(frd.closes == closes0, "the close waits behind the retrying InList");
    static const uint8_t ack_abort[6] = { 0x00, 0x00, 0xFF, 0x00, 0xFF, 0x00 };
    mtu_cdc_host_write(ack_abort, sizeof ack_abort);
    crun(20u);
    const uint32_t x0 = g_xfers;
    crun(200u);
    CHECK(g_xfers == x0, "the ACK-abort was read: the InList stopped retrying (%u exchanges)", (unsigned)(g_xfers - x0));
    CHECK(frd.closes == closes0, "the close found the session lost by the InList: nothing to switch");
    n = CCMD(a, 50u, "GFV after the ACK-abort", 0xD4, 0x02);
    CHECK(n == 6u && a[1] == 0x03, "the next frame answered");
    CHECK(rf_dispatch_stats()->reqs == reqs0 + 2u, "the InList and then the console's close ran (requests +%u)",
          (unsigned)(rf_dispatch_stats()->reqs - reqs0));
    g_card = true;
}

/* §3: `reader open` refused under a locked host link (core0 never sees it), accepted with force */
static void sc_reader_owner(void)
{
    char info[192];
    uboot(0u, 0u);
    frd_reset();
    for (;;) {
        const rf_req_t rq = { .op = RF_OP_NOP, .src = RF_SRC_BOOT, .seq = rf_mb_next_seq(RF_SRC_BOOT) };
        if (!rf_mb_req_push(RF_LANE_REQ, &rq)) break;
    }
    cline("/reader open\n");
    crun_c0_busy(3u);
    host_link_i2c_note();
    crun_c0_busy(3u);
    crun(20u);
    CHECK(ctext_has("/reader open\r\nerr busy owner=i2c\r\n") && !frd.steps,
          "open blocked on mailbox credit sees the new host lock before posting");
    CHECK(host_link_lock()->t == RF_TRANSPORT_I2C, "locked to I2C");
    exchange("reader open\r\n", "reader open\r\nerr busy owner=i2c\r\n");
    exchange("/reader open\r\n", "/reader open\r\nerr busy owner=i2c\r\n");
    CHECK(frd.steps == 0u, "refused locally");
    exchange("reader open force\r\n", "reader open force\r\nok mode=reader\r\n");
    CHECK(frd.steps == 1u && frd.last_owner_ok == 1u, "force: posted with owner_ok");
    info_expect(info, sizeof info, "reader", "usb");
    exchange("info\r\n", info);
    g_set.boot_mode = 0x0202u;
    exchange("reader close force\r\n", "reader close force\r\nok mode=idle\r\n");
    crun(20u);
    CHECK(frd.lost == 0u, "a locked host link: no emulation restart");
    g_set.boot_mode = 0u;
}
static void sc_reader_owner_uart(void)
{
    uboot(0u, 0u);
    frd_reset();
    wake_and_sam();
    CHECK(host_link_lock()->t == RF_TRANSPORT_UART, "locked to UART");
    exchange("reader open\r\n", "reader open\r\nerr busy owner=uart\r\n");
    exchange("/reader open\r\n", "/reader open\r\nerr busy owner=uart\r\n");
    exchange("reader open force\r\n", "reader open force\r\nok mode=reader\r\n");
    CHECK(frd.steps == 1u, "force under UART");
}

/* Run host operations without a transport lock to isolate the dispatcher's
 * ownership check and the interval between a close and its completion. */
static void sc_reader_takeover(void)
{
    uboot(0u, 0u);
    frd_reset();
    g_set.boot_mode = 0x0202u;
    exchange("/reader open\n", "/reader open\r\nok mode=reader\r\n");
    const rf_req_t off = { RF_OP_FIELD, RF_SRC_UART, rf_mb_next_seq(RF_SRC_UART), { 0u, 0u, 0u }, NULL };
    rf_rsp_t rsp;
    CHECK(rf_mb_req_push(RF_LANE_REQ, &off) && rf_dispatch_iter() && rf_mb_rsp_pop(&rsp) &&
          rsp.seq == off.seq && frd.lost == 1u, "other host released RF before the stale close");
    exchange("/reader close\n", "/reader close\r\nok mode=idle\r\n");
    CHECK(frd.lost == 1u, "lost reader must not restart boot emulation, even on an idle board");

    exchange("reader open\n", "reader open\r\nok mode=reader\r\n");
    mtu_dtr(false);
    crun_c0_busy(5u);
    CHECK(rf_dispatch_iter() && frd.closes == 1u, "DTR close executed, response still queued");
    const rf_req_t on = { RF_OP_FIELD, RF_SRC_UART, rf_mb_next_seq(RF_SRC_UART), { 1u, RF_RD_14A, 0u }, NULL };
    CHECK(rf_mb_req_push(RF_LANE_REQ, &on) && rf_dispatch_iter() && g_field,
          "other host turned on RF after the close");
    crun(20u);
    CHECK(frd.lost == 2u && g_field, "late DTR completion must leave the new field alone");
}

/* §3 emulation restart: after `reader close` / a DTR close of an open session, with boot_mode != 0 and no
 * host link locked; seen as the TAG_START the regmap posts (an RF op: reader_cmd_lost) */
static void sc_reader_emu(void)
{
    uboot(0u, 0u);
    frd_reset();
    exchange("reader open\r\n", "reader open\r\nok mode=reader\r\n");
    exchange("reader close\r\n", "reader close\r\nok mode=idle\r\n");
    crun(20u);
    CHECK(frd.lost == 0u, "boot_mode 0: no restart");
    g_set.boot_mode = 0x0202u;
    exchange("reader open\r\n", "reader open\r\nok mode=reader\r\n");
    exchange("reader close\r\n", "reader close\r\nok mode=emulate\r\n");
    crun(20u);
    CHECK(frd.lost == 1u, "boot_mode set: the boot auto-start ran (%u)", frd.lost);
    /* a close without a session restarts nothing and reports the board's mode (core0's a0, review conf-1):
     * this harness's rf_pers_start refuses every image, so the restart's TAG_START started no emulation: idle
     * (the running-emulation case: fwtest_dispatch_reader) */
    exchange("reader close\r\n", "reader close\r\nok mode=idle\r\n");
    crun(20u);
    CHECK(frd.lost == 1u, "close without a session: no restart");
    exchange("reader open\r\n", "reader open\r\nok mode=reader\r\n");
    mtu_dtr(false);
    crun(20u);
    CHECK(frd.closes == 1u && frd.lost == 2u, "DTR close of the open session: restarted (%u)", frd.lost);
    mtu_dtr(true);
    crun(5u);
    mtu_dtr(false);
    crun(20u);
    mtu_dtr(true);
    crun(5u);
    CHECK(frd.closes == 1u && frd.lost == 2u, "a DTR edge without a session: nothing");
    exchange("ping\r\n", "ping\r\nok pong\r\n");
    g_set.boot_mode = 0u;
}
#endif

#if RF2040_READER_CMD && FWTEST_READER_REAL
/* ================================================================ reader console, the REAL module
 * (fwtest_usb_reader_real: src/host/reader_cmd.c linked instead of the test double; docs/reader-console.md §5)
 * CDC bytes -> usb_cdc (reader_cmd_parse) -> RF_OP_READER -> rf_dispatch op_reader -> reader_cmd_step ->
 * rf_pn532_be -> rf_reader -> the air models (14A NTAG215, airfelica, air14b, air15693) and back; every reply
 * byte is compared with text built here from the models' own memory, and the dump CRCs with an independent
 * bitwise CRC-16/CCITT-FALSE. */

/* bitwise CRC-16/CCITT-FALSE (poly 1021, init FFFF): deliberately not reader_crc16's code */
static uint16_t rd_crc(uint16_t crc, const uint8_t *b, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        crc ^= (uint16_t)(b[i] << 8);
        for (unsigned k = 0; k < 8u; k++) crc = (uint16_t)((crc & 0x8000u) ? ((unsigned)crc << 1) ^ 0x1021u : (unsigned)crc << 1);
    }
    return crc;
}
static size_t rd_hex(char *o, const uint8_t *b, size_t n)
{
    for (size_t i = 0; i < n; i++) (void)sprintf(o + 2u * i, "%02X", b[i]);
    return 2u * n;
}
/* exchange() with a longer run (paced replies, 15693 inventories) */
static void rd_exchange(const char *request, const char *reply, uint32_t ms)
{
    const uint32_t from = mtu.host_in_n;
    cline(request);
    crun(ms);
    const uint32_t got = mtu.host_in_n - from;
    CHECK(got == strlen(reply) && !memcmp(&mtu.host_in[from], reply, got),
          "request [%s] expected [%s] got [%.*s] (%u B)", request, reply, (int)got, &mtu.host_in[from], (unsigned)got);
}
static unsigned rd_reqs(void) { return (unsigned)rf_dispatch_stats()->reqs; }

/* NTAG215 page p as READ returns it (datasheet: CFG0 at 0x83, PWD 0x85 and PACK 0x86 read as zeros) */
static void ul_page(unsigned p, uint8_t out[4])
{
    if (p == 0x85u || p == 0x86u) memset(out, 0, 4u);
    else memcpy(out, g_tag.pages[p], 4u);
}
/* the reply of `reader udump <pages>` (pages <= 135: inside the NTAG215) */
static char g_rd_want[8192];
static const char *ul_dump_text(const char *req, unsigned pages)
{
    size_t k = (size_t)sprintf(g_rd_want, "%s", req);
    uint16_t crc = 0xFFFFu;
    for (unsigned p = 0; p < pages; p++) {
        uint8_t d[4];
        ul_page(p, d);
        k += (size_t)sprintf(g_rd_want + k, p < 100u ? "%02u " : "%03u ", p);
        k += rd_hex(g_rd_want + k, d, 4u);
        k += (size_t)sprintf(g_rd_want + k, "\r\n");
        crc = rd_crc(crc, d, 4u);
    }
    (void)sprintf(g_rd_want + k, "ok len=%u crc=%04X\r\n", 4u * pages, crc);
    return g_rd_want;
}
static void ntag_fill(void)
{
    for (unsigned p = 4; p < 0x83u; p++)
        for (unsigned k = 0; k < 4; k++) g_tag.pages[p][k] = (uint8_t)(p * 3u + k * 5u + 1u);
    static const uint8_t pwd[4] = { 0x11, 0x22, 0x33, 0x44 };   /* reads as zeros */
    memcpy(g_tag.pages[0x85], pwd, 4u);
}
#define RD_NTAG_CARD "card tech=ultralight uid=04512A6C1B7780 sak=00 atqa=4400\r\nok cards=1\r\n"   /* boot()'s uid7 */

/* The target radio waits for an external initiator until DTR drops.
 * Keep the real PN532 decoder, the reader, dispatcher and session cleanup. */
static unsigned g_tg_stops;
rf_status_t pn532_tg_start(const iso14a_picc_cfg_t *cfg)
{
    CHECK(!g_field && cfg->uid_len == 4u, "release reader carrier before listening");
    return RF_OK;
}
rf_status_t pn532_tg_listen(void) { return RF_OK; }
void pn532_tg_stop(void) { g_tg_stops++; }

static void sc_rd_target(void)
{
    uboot(0u, 0u);
    g_set.boot_mode = 0x0202u;
    exchange("/reader open\n", "/reader open\r\nok mode=reader\r\n");
    exchange("reader poll a\n", "reader poll a\r\n" RD_NTAG_CARD);
    CHECK(g_field, "console owns the field");
    const uint8_t init[39] = { 0xd4, PN532_CMD_TG_INIT, 1, 4, 0, 0x11, 0x22, 0x33 };
    cflush();
    cframe(init, sizeof init);
    const ev_t *e = cnext(10u);
    CHECK(e && e->kind == PN_RX_ACK, "TgInitAsTarget ACKed");
    crun(20u);
    rf_status_slot_t s;
    rf_status_get(&s);
    CHECK(pn532_target_running() && !g_field && s.c0_state == RF_C0_TAG && s.pers == RF_PERS_PN532,
          "binary lock does not close the new target");
    mtu_dtr(false);
    crun(20u);
    CHECK(!pn532_target_running() && g_tg_stops == 1u && !g_field && !rf_mb_inflight() &&
          !rm_reg16(rf_core1_rm(), RM_A_MODE), "DTR clears target and pending close without restarting a tag");
    mtu_dtr(true);
    crun(5u);
    exchange("reader poll a\n", "reader poll a\r\nerr reader-closed\r\n");
    exchange("reader open\n", "reader open\r\nok mode=reader\r\n");
    exchange("/reader poll a\n", "/reader poll a\r\n" RD_NTAG_CARD);
    CHECK(g_field, "next console reader owns the field");
}

static void sc_rd_watch(void)
{
    uboot(0u, 0u);
    exchange("reader watch q\n", "reader watch q\r\nerr parse\r\n");
    exchange("reader watch\n", "reader watch\r\nerr reader-closed\r\n");
    CHECK(g_reader_led == RF_LED_ERROR, "closed reader red");
    exchange("rgb reader off\n", "rgb reader off\r\nrgb reader=off\r\n");
    exchange("reader poll\n", "reader poll\r\nerr reader-closed\r\n");
    CHECK(g_reader_led == RF_LED_RESTORE, "bench override");
    exchange("rgb reader on\n", "rgb reader on\r\nrgb reader=on\r\n");
    exchange("reader open\n", "reader open\r\nok mode=reader\r\n");
    /* Type B silence, then stop split across packets. A repeat has no LF. */
    rd_exchange("reader watch b\r\n", "reader watch b\r\nok cards=0 x1\rok cards=0 x2", 300u);
    exchange("\t", "");  /* neither a stop nor a menu over the live display */
    exchange("reader st", "");
    exchange("op\r\n", "\r\nok stopped\r\nreader stop\r\nok\r\n");
    CHECK(g_reader_led == RF_LED_RESTORE, "reader colour RESTORE");
    const unsigned stopped = rd_reqs();
    crun(400u);
    CHECK(rd_reqs() == stopped, "no polling after stop");
    rd_exchange("/reader watch b\r\n", "/reader watch b\r\nok cards=0 x1\rok cards=0 x2", 300u);
    exchange("/", "");
    exchange("reader st", "");
    exchange("op\r\n", "\r\nok stopped\r\n/reader stop\r\nok\r\n");
    exchange("/reader close\n", "/reader close\r\nok mode=idle\r\n");

    exchange("reader open\n", "reader open\r\nok mode=reader\r\n");
    const uint32_t from = g_ctext_n;
    cline("reader watch a\n");
    crun(650u);
    CHECK(g_reader_led == RF_LED_CARD, "reader colour CARD");
    CHECK(count_from(from, "card tech=ultralight") == 1 && count_from(from, "\rok cards=1 x2") == 1,
          "repeated UID printed once with an updating status");
    g_card = false;
    crun(650u);
    CHECK(g_reader_led == RF_LED_SCANNING, "reader colour SCANNING");
    CHECK(count_from(from, "\r\nok cards=0 x1") == 1 && count_from(from, "\rok cards=0 x2") == 1,
          "removal keeps the previous UID and updates empty scans");
    g_card = true;
    crun(450u);
    CHECK(count_from(from, "card tech=ultralight") == 2, "same card after removal is a fresh arrival");
    exchange("\003", "\r\nok stopped\r\n");
    exchange("reader poll a\n", "reader poll a\r\n" RD_NTAG_CARD);
    CHECK(g_reader_led == RF_LED_CARD, "reader colour CARD");
    const unsigned before_tab = rd_reqs();
    exchange("rea\tcl\t", "reader close ");
    CHECK(g_field && rd_reqs() == before_tab, "completing close leaves the active reader alone");
    exchange("\b\b\b\b\b\bpo\ta\n", "\b \b\b \b\b \b\b \b\b \b\b \bpoll a\r\n" RD_NTAG_CARD);
    cline("reader watch\n");
    crun(350u);
    exchange("reader close\n", "\r\nok stopped\r\nreader close\r\nok mode=idle\r\n");
    CHECK(!g_field, "unmatched stop prefix is replayed, close releases field");

    exchange("reader open\n", "reader open\r\nok mode=reader\r\n");
    /* The USB host can stop reading indefinitely. Stop must still be
     * accepted between scans, and resume must flush a complete reply. */
    mtu.host_reads = false;
    cline("reader watch b\n");
    crun(15000u);
    const unsigned blocked = rd_reqs();
    crun(800u);
    CHECK(rd_reqs() == blocked, "watch pauses at TX backpressure");
    cline("\003");
    crun(30u);
    mtu.host_reads = true;
    crun(350u);
    CHECK(rd_reqs() == blocked && !usb_cdc_stats()->tx_dropped, "stop while TX full");
    exchange("ping\n", "ping\r\nok pong\r\n");
    const uint32_t pending_from = g_ctext_n;
    cline("reader watch f\n");
    crun_c0_busy(5u);
    CHECK(g_reader_led == RF_LED_SCANNING, "reader colour SCANNING");
    CHECK(rf_mb_req_count(RF_LANE_REQ) == 1u, "watch outstanding");
    cline("\003");
    crun_c0_busy(5u);
    crun(250u);
    CHECK(count_from(pending_from, "ok stopped") == 1 && !count_from(pending_from, "cards="),
          "aborted scan returns its loan without printing results");
    exchange("ping\n", "ping\r\nok pong\r\n");
    cline("reader watch f\n");
    crun(300u);
    mtu_dtr(false);
    crun(50u);
    CHECK(g_reader_led == RF_LED_RESTORE, "reader colour RESTORE");
    CHECK(!g_field && !usb_cdc_stats()->tx_dropped, "watch disconnect releases the field without drops");
    mtu_dtr(true);
    crun(300u);
    CHECK(!g_field, "watch is not resumed on reconnect");
    exchange("ping\n", "ping\r\nok pong\r\n");
}

static void sc_rd_binary(void)
{
    uboot(0u, 0u);
    exchange("reader open\n", "reader open\r\nok mode=reader\r\n");
    exchange("reader poll a\n", "reader poll a\r\n" RD_NTAG_CARD);
    CHECK(g_field, "console owns a live field before MaxRetries");
    uint8_t a[PN532_BODY_MAX];
    uint16_t n = CCMD(a, 50u, "first frame MaxRetries", 0xD4, 0x32, 0x05, 0xFF, 0x01, 0x00);
    crun(10u);   /* deliver the lock's deferred console close */
    CHECK(n == 2u && a[1] == 0x33 && !g_field, "MaxRetries leaves no owner for the old console field");
#if RF2040_CARRIER_V1_0_0
    CHECK(!g_held_leds, "console to MaxRetries releases the 1.0.0 LED hold");
#endif
    mtu_dtr(false);
    crun(10u);
    CHECK(!g_field, "no orphaned field after disconnect");
    mtu_dtr(true);
    crun(10u);

    exchange("reader open\n", "reader open\r\nok mode=reader\r\n");
    exchange("reader poll a\n", "reader poll a\r\n" RD_NTAG_CARD);
    CHECK(g_field, "console owns a live field before InList");
    const unsigned resets = g_field_resets;
    n = CCMD(a, 200u, "first frame InList", 0xD4, 0x4A, 0x01, 0x00);
    crun(10u);
    CHECK(n == 15u && a[2] == 1u && g_field, "the deferred console close leaves the binary host's field on");
    CHECK(g_field_resets == resets + 1u && g_off_min_us >= AIR_T_RESET_US,
          "console to InList resets the card once (shortest gap %u us)", (unsigned)g_off_min_us);
    mtu_dtr(false);
    crun(10u);
    CHECK(!g_field, "the binary owner's disconnect releases RF");
#if RF2040_CARRIER_V1_0_0
    CHECK(!g_held_leds, "the binary owner's disconnect releases the 1.0.0 LED hold");

    /* Failure at the *end* of a field guard powers down internally.
     * The next protocol in the same command can request on immediately. */
    const pn532_be_t *be = rf_pn532_be();
    g_rx_stuck = true;
    CHECK(be->field(NULL, RF_RD_FELICA212, true) == RF_TIMEOUT && !g_field && !g_held_leds,
          "a failed idle check drops the field and releases LEDs");
    const unsigned before_retry = g_field_resets;
    g_rx_stuck = false;
    CHECK(be->field(NULL, RF_RD_14A, true) == RF_OK && g_field_resets == before_retry + 1u,
          "the next activation waits for t_RESET after an internal field-off");
    CHECK(be->field(NULL, RF_RD_14B, true) == RF_OK, "switch to B before direct PCD activation");
    const unsigned before_act = g_xfers;
    uint8_t uid[10], ul = 0, atqa[2], sak, al;
    g_rx_stuck = true;
    CHECK(be->a_activate(NULL, false, uid, &ul, atqa, &sak, NULL, &al) == RF_TIMEOUT &&
          !ul && !al && g_xfers == before_act && g_field && g_held_leds && !g_bias_high,
          "direct REQA cannot transmit after a failed 1.0.0 switch");
    /* A raw register request can fail its guard while taking over a
     * live field. The very next job may be PN532, with no host delay. */
    const rf_req_t raw = { RF_OP_FIELD, RF_SRC_I2C, rf_mb_next_seq(RF_SRC_I2C),
                           { 1u, RF_RD_FELICA212, 0u }, NULL };
    rf_rsp_t rsp;
    CHECK(rf_mb_req_push(RF_LANE_REQ, &raw) && rf_dispatch_iter() && rf_mb_rsp_pop(&rsp) &&
          rsp.seq == raw.seq && rsp.nfc_status == RM_ST_TIMEOUT && !g_field && !g_held_leds,
          "failed raw field start shuts down the carrier");
    const unsigned before_pn = g_field_resets;
    g_rx_stuck = false;
    CHECK(be->field(NULL, RF_RD_14A, true) == RF_OK && g_field_resets == before_pn + 1u,
          "PN532 observes t_RESET after a failed raw field start");
    (void)be->field(NULL, RF_RD_NONE, false);
#endif
}

static void sc_rd_threshold(void)
{
    uboot(0u, 0u);
#if RF2040_CARRIER_V1_0_0
    exchange("reader dac\n", "reader dac\r\nerr unsupported\r\n");
    exchange("reader bias\n", "reader bias\r\nok bias=auto\r\n");
    exchange("reader bias high\n", "reader bias high\r\nerr reader-closed\r\n");
    exchange("reader open\n", "reader open\r\nok mode=reader\r\n");
    exchange("reader bias high\n", "reader bias high\r\nok bias=high\r\n");
    CHECK(!g_field && !g_held_leds, "bias selection doesn't start RF");
    exchange("reader noise on\n", "reader noise on\r\nok field=on bias=high us=2000 rgb=2 edges=0 lost=0 first_cyc=0 min_cyc=0 near_fc16=0 active=0 samples=500 start_active=0 end_active=0\r\n");
    CHECK(!g_field && !g_held_leds, "noise capture releases the field");
    exchange("reader rx f\n", "reader rx f\r\nok last=f xfer=OK words=36 overflow=0 start_nfc=0 frames=1 first_nfc=0\r\n");
    exchange("reader poll a\n", "reader poll a\r\n" RD_NTAG_CARD);
    CHECK(g_field && g_held_leds && g_bias_high, "high at the first 1.0.0 poll");
    exchange("reader bias\n", "reader bias\r\nok bias=high\r\n");
    CHECK(g_field && g_held_leds && g_bias_high, "a query keeps the active field");
    exchange("reader bias low\n", "reader bias low\r\nok bias=low\r\n");
    CHECK(!g_field && !g_held_leds, "releasing a bias releases the LED hold");
    exchange("reader poll a\n", "reader poll a\r\n" RD_NTAG_CARD);
    CHECK(g_field && g_held_leds && !g_bias_high, "low at the next 1.0.0 poll");
    mtu_dtr(false);
    crun(10u);
    mtu_dtr(true);
    crun(10u);
    exchange("reader bias\n", "reader bias\r\nok bias=auto\r\n");
    CHECK(!g_field && !g_held_leds, "DTR releases field, bias and LED hold");
#else
    char want[128];
    exchange("reader bias high\n", "reader bias high\r\nerr unsupported\r\n");
    snprintf(want, sizeof want, "reader dac 237\r\nok dac=237 top=%u\r\n", (unsigned)RF_DAC_TOP);
    exchange("reader dac 237\n", want);
    snprintf(want, sizeof want, "reader dac\r\nok dac=237 top=%u\r\n", (unsigned)RF_DAC_TOP);
    exchange("reader dac\n", want);
    snprintf(want, sizeof want, "reader dac auto\r\nok dac=auto top=%u\r\n", (unsigned)RF_DAC_TOP);
    exchange("reader dac auto\n", want);
    CHECK(!g_field, "DAC query never starts RF");
#if RF2040_CARRIER_C2
    exchange("reader open\n", "reader open\r\nok mode=reader\r\n");
    exchange("reader tx mid\n", "reader tx mid\r\nok tx=mid\r\n");
    CHECK(!g_field, "TX set should not start RF");
    exchange("reader poll a\n", "reader poll a\r\n" RD_NTAG_CARD);
    exchange("reader tx\n", "reader tx\r\nok tx=mid\r\n");
    CHECK(g_field && g_tx_applied == RF_TX_MID, "query preserves active drive");
#if RF_SYS_PER_FC == 25
    exchange("reader ask mid\n", "reader ask mid\r\nok tx=mid ask=auto a=7 b=18 nom_a=8 nom_b=17\r\n");
    CHECK(g_field, "ASK query keeps field");
    exchange("reader ask mid 6 19\n", "reader ask mid 6 19\r\nok tx=mid ask=manual a=6 b=19 nom_a=8 nom_b=17\r\n");
#else
    exchange("reader ask mid 3 8\n", "reader ask mid 3 8\r\nok tx=mid ask=manual a=3 b=8 nom_a=3 nom_b=7\r\n");
#endif
    CHECK(!g_field && rf_ask_manual(RF_TX_MID), "ASK assignment releases the field");
    exchange("reader tx low\n", "reader tx low\r\nok tx=low\r\n");
    CHECK(!g_field, "TX change releases the field");
    exchange("reader poll a\n", "reader poll a\r\n" RD_NTAG_CARD);
    CHECK(g_field && g_tx_applied == RF_TX_LOW, "next poll applies low drive");
    CHECK(!rf_ask_manual(RF_TX_LOW) && rf_ask_manual(RF_TX_MID), "ASK override stays with its drive");
    exchange("reader close\n", "reader close\r\nok mode=idle\r\n");
    exchange("reader tx\n", "reader tx\r\nok tx=full\r\n");
    CHECK(!rf_ask_manual(RF_TX_MID), "close clears ASK overrides");
#endif
#endif
}

/* the NTAG215 end to end: closed, open, poll, upage, udump (16 and 135 pages, paced), the wrong-card and
 * no-card answers, info, stop, close */
static void sc_rd_ntag(void)
{
    uboot(0u, 0u);
    ntag_fill();
    char info[192];
    exchange("reader poll\r\n", "reader poll\r\nerr reader-closed\r\n");
    exchange("reader open\r\n", "reader open\r\nok mode=reader\r\n");
    CHECK(!g_field, "open does not switch the field on (§8)");
    info_expect(info, sizeof info, "reader", "usb");
    exchange("info\r\n", info);
    exchange("reader poll\r\n", "reader poll\r\n" RD_NTAG_CARD);
    CHECK(g_field, "poll: the field on");
    exchange("reader poll a\r\n", "reader poll a\r\n" RD_NTAG_CARD);
    exchange("reader uinfo\r\n", "reader uinfo\r\nok uid=04512A6C1B7780 version=0004040201001103 model=ntag215 pages=135\r\n");
    iso14a_picc_cfg_t pc;
    ntag21x_picc_cfg(&g_tag, &pc);
    CHECK(pc.uid_len == 7u && pc.sak == 0x00u && pc.atqa[0] == 0x44u && pc.atqa[1] == 0x00u &&
              !memcmp(pc.uid, "\x04\x51\x2A\x6C\x1B\x77\x80", 7),
          "the model is what the poll line says: 7-byte UID, SAK 00, ATQA 44 00");
    /* On this NTAG215, page 15 is not the last page. */
    char want[512];
    const unsigned starts[] = {14u, 16u, 100u, 132u, 134u, 4u};
    for (unsigned i = 0; i < sizeof starts / sizeof starts[0]; i++) {
        const unsigned start = starts[i];
        char query[32];
        size_t k = (size_t)sprintf(query, "reader upage %u\r\n", start);
        memcpy(want, query, k);
        for (unsigned p = start; p < start + 4u; p++) {
            uint8_t d[4];
            ul_page(p % 135u, d);
            k += (size_t)sprintf(want + k, "%02u ", p % 135u);
            k += rd_hex(want + k, d, 4u);
            k += (size_t)sprintf(want + k, "\r\n");
        }
        (void)sprintf(want + k, "ok\r\n");
        exchange(query, want);
    }
    exchange("reader udump 135\r\nreader stop\r\n", "reader udump 135\r\nerr cancelled\r\nreader stop\r\nok\r\n");
    exchange("reader upage 4\r\n", want);
    /* udump: 16 pages in 4 steps */
    unsigned r0 = rd_reqs();
    rd_exchange("reader udump\r\n", ul_dump_text("reader udump\r\n", 16u), 100u);
    CHECK(rd_reqs() - r0 == 4u, "udump: 4 steps (one READ each), %u requests", rd_reqs() - r0);
    /* udump 135: the whole NTAG215, 34 READs (the last one's page 135 = page 0 rollover is not printed) */
    r0 = rd_reqs();
    const uint32_t drop0 = usb_cdc_stats()->tx_dropped;
    rd_exchange("reader udump 135\r\n", ul_dump_text("reader udump 135\r\n", 135u), 600u);
    CHECK(rd_reqs() - r0 == 34u, "udump 135: 34 paced steps (%u)", rd_reqs() - r0);
    r0 = rd_reqs();
    rd_exchange("reader udump auto\r\n", ul_dump_text("reader udump auto\r\n", 135u), 600u);
    CHECK(rd_reqs() - r0 == 34u, "auto reads one version and uses the same 34 steps");
    /* a host that stops reading: the paced reply waits for room, then the same bytes */
    const uint32_t from = mtu.host_in_n;
    mtu.host_reads = false;
    cline("reader udump 135\r\nping\r\n");
    crun(300u);
    CHECK(mtu.host_in_n == from, "a stalled host: nothing delivered");
    mtu.host_reads = true;
    crun(600u);
    char *w = g_rd_want;
    (void)ul_dump_text("reader udump 135\r\n", 135u);
    strcat(w, "ping\r\nok pong\r\n");
    const uint32_t got = mtu.host_in_n - from;
    CHECK(got == strlen(w) && !memcmp(&mtu.host_in[from], w, got), "udump 135 across backpressure, then the "
          "typed-ahead ping (%u of %u B)", (unsigned)got, (unsigned)strlen(w));
    CHECK(usb_cdc_stats()->tx_dropped == drop0, "nothing dropped");
    exchange("reader mblk 4 a FFFFFFFFFFFF\r\n", "reader mblk 4 a FFFFFFFFFFFF\r\nerr not-mifare\r\n");
    exchange("reader fpoll FFFF\r\n", "reader fpoll FFFF\r\nerr no-card\r\n");     /* no FeliCa card in the field */
    CHECK(g_reader_led == RF_LED_ERROR, "failed fpoll red");
    exchange("reader fblk 0\r\n", "reader fblk 0\r\nerr not-felica\r\n");          /* ... but an NFC-A card */
    rd_exchange("reader vinv\r\n", "reader vinv\r\nok tags=0\r\n", 200u);           /* no ISO 15693 tag */
    CHECK(g_reader_led == RF_LED_SCANNING, "empty inventory white");
    exchange("reader stop\r\n", "reader stop\r\nok\r\n");
    exchange("reader upage 256\r\n", "reader upage 256\r\nerr parse\r\n");
    exchange("reader fwblk 1 00\r\n", "reader fwblk 1 00\r\nerr unsupported\r\n");
    exchange("reader poll\r\n", "reader poll\r\n" RD_NTAG_CARD);
    /* the card leaves */
    g_card = false;
    exchange("reader upage 4\r\n", "reader upage 4\r\nerr no-card\r\n");
    exchange("reader poll\r\n", "reader poll\r\nok cards=0\r\n");
    g_card = true;
    exchange("reader close\r\n", "reader close\r\nok mode=idle\r\n");
    CHECK(!g_field, "close: the session's field off");
    info_expect(info, sizeof info, "idle", "none");
    exchange("info\r\n", info);
    exchange("reader poll\r\n", "reader poll\r\nerr reader-closed\r\n");
    CHECK(usb_cdc_stats()->tx_dropped == drop0, "nothing dropped");
}

/* a PN532 host on the UART takes the RF front end: the session is lost, the next
 * reader command says so; the console's close then leaves the UART host's field alone */
static void sc_rd_uart(void)
{
    uboot(0u, 0u);
    char info[192];
    exchange("reader open\r\n", "reader open\r\nok mode=reader\r\n");
    exchange("reader poll\r\n", "reader poll\r\n" RD_NTAG_CARD);
    wake_and_sam();
    uint8_t a[PN532_BODY_MAX];
    const uint16_t n = CMD(a, 200u, "UART InListPassiveTarget", 0xD4, 0x4A, 0x01, 0x00);
    CHECK(n == 15u && a[2] == 1u, "the UART host found the NTAG215 (n %u)", n);
    CHECK(g_field, "the UART host's field");
    cflush();
    info_expect(info, sizeof info, "reader", "none");
    exchange("info\r\n", info);
    const uint32_t from = g_ctext_n;
    cline("/status\r\n");
    crun(30u);
    CHECK(strstr(since(from), "status mode=reader lock=uart pers=0 ") != NULL,
          "status after UART selection: %s", since(from));
    exchange("reader poll\r\n", "reader poll\r\nerr reader-closed\r\n");
    exchange("reader upage 0\r\n", "reader upage 0\r\nerr reader-closed\r\n");
    exchange("reader open\r\n", "reader open\r\nerr busy owner=uart\r\n");
    const unsigned offs = g_field_offs;
    exchange("reader close\r\n", "reader close\r\nok mode=idle\r\n");
    CHECK(g_field && g_field_offs == offs, "close of a lost session: the UART host keeps its field");
    exchange("info\r\n", info);
    const uint16_t n2 = CMD(a, 200u, "UART InDataExchange READ 4", 0xD4, 0x40, 0x01, 0x30, 0x04);
    CHECK(n2 == 19u && a[2] == 0x00 && a[3] == g_tag.pages[4][0], "the UART host's session goes on (n %u)", n2);
    /* force: the console takes it back */
    exchange("reader open force\r\n", "reader open force\r\nok mode=reader\r\n");
    info_expect(info, sizeof info, "reader", "usb");
    exchange("info\r\n", info);
    exchange("reader poll\r\n", "reader poll\r\n" RD_NTAG_CARD);
}

/* DTR edges during `reader udump 135`: between steps (the host stalled) and with a step outstanding (core0
 * busy); no stray text after the re-open, the session closed (field off), the next commands work */
static void sc_rd_dtr(void)
{
    uboot(0u, 0u);
    ntag_fill();
    exchange("reader open\r\n", "reader open\r\nok mode=reader\r\n");
    /* 1: between steps: the host stops reading, the reply waits for room, DTR drops */
    mtu.host_reads = false;
    unsigned r0 = rd_reqs();
    cline("reader udump 135\r\n");
    crun(100u);
    const unsigned posted = rd_reqs() - r0;
    CHECK(posted >= 2u && posted < 34u, "some steps ran, then waiting for room (%u)", posted);
    CHECK(g_field, "the field on mid-dump");
    mtu_dtr(false);
    crun(20u);
    CHECK(!g_field, "the console close switched the session's field off");
    CHECK(rd_reqs() - r0 == posted + 1u, "abandoned: no further step, one close (%u)", rd_reqs() - r0);
    mtu.host_reads = true;
    mtu_dtr(true);
    crun(20u);
    uint32_t from = mtu.host_in_n;
    exchange("reader poll\r\n", "reader poll\r\nerr reader-closed\r\n");
    CHECK(mtu.host_in_n - from == 32u, "no stray text after the re-open");
    exchange("reader open\r\n", "reader open\r\nok mode=reader\r\n");
    rd_exchange("reader udump\r\n", ul_dump_text("reader udump\r\n", 16u), 100u);
    /* 2: a step outstanding (core0 busy) when DTR drops: aborted, its answer consumed silently, the close
     * after it */
    r0 = rd_reqs();
    cline("reader udump 135\r\n");
    crun(20u);
    CHECK(rd_reqs() - r0 >= 1u && rd_reqs() - r0 < 34u, "mid-dump (%u steps)", rd_reqs() - r0);
    crun_c0_busy(1u);
    CHECK(rf_mb_req_count(RF_LANE_REQ) == 1u, "a step outstanding");
    mtu_dtr(false);
    crun_c0_busy(2u);
    mtu_dtr(true);
    crun_c0_busy(2u);
    from = mtu.host_in_n;
    cline("reader poll\r\n");
    crun_c0_busy(3u);
    CHECK(mtu.host_in_n == from, "a line typed after the re-open waits for the old step's answer and the close");
    crun(50u);
    CHECK(!g_field, "closed: field off");
    CHECK(mtu.host_in_n - from == 32u && !memcmp(&mtu.host_in[from], "reader poll\r\nerr reader-closed\r\n", 32u),
          "no stray text: only the new line's reply (%u B) [%.*s]", (unsigned)(mtu.host_in_n - from),
          (int)(mtu.host_in_n - from), &mtu.host_in[from]);
    exchange("reader open\r\n", "reader open\r\nok mode=reader\r\n");
    rd_exchange("reader udump 135\r\n", ul_dump_text("reader udump 135\r\n", 135u), 600u);
    CHECK(usb_cdc_stats()->tx_dropped == 0u, "nothing dropped");
}

/* FeliCa (airfelica: a Lite-S image, system 88B4) */
static void sc_rd_felica(void)
{
    uboot(0u, 0u);
    g_card = false;
    static const uint8_t idm[8] = { 0x01, 0x2E, 0x4C, 0x5D, 0x6E, 0x7F, 0x80, 0x91 };
    CHECK(airfelica_add_card(&g_air_f, idm, 0u) == 0, "felica card");
    felica_card_t *fc = &g_air_f.cards[0].card;
    for (unsigned b = 0; b < 14u; b++)
        for (unsigned i = 0; i < 16u; i++) fc->block[b][i] = (uint8_t)(b * 16u + i * 3u + 7u);
    g_card_f = true;
    char card[96], idm_h[17], pmm_h[17], want[1024];
    idm_h[rd_hex(idm_h, fc->idm, 8u)] = 0;
    pmm_h[rd_hex(pmm_h, fc->pmm, 8u)] = 0;
    (void)snprintf(card, sizeof card, "card tech=felica idm=%s pmm=%s\r\n", idm_h, pmm_h);
    exchange("reader open\r\n", "reader open\r\nok mode=reader\r\n");
#if RF2040_CARRIER_C2
    g_peak = 200;
    window(200, 0);
    const unsigned probes = g_probes, polls = g_f_xfers;
    const uint32_t start = g_ctext_n;
    cline("reader fscan 2 pct 95 100 5\n");
    crun(1500u);
    CHECK(!strcmp(since(start),
             "reader fscan 2 pct 95 100 5\r\n"
             "fscan tx=full peak=200 pct=95 dac=190 hits=0/2 rate=0.0%\r\n"
             "fscan tx=full peak=200 pct=100 dac=200 hits=2/2 rate=100.0%\r\n"
             "fscan tx=high peak=200 pct=95 dac=190 hits=0/2 rate=0.0%\r\n"
             "fscan tx=high peak=200 pct=100 dac=200 hits=2/2 rate=100.0%\r\n"
             "fscan tx=mid peak=200 pct=95 dac=190 hits=0/2 rate=0.0%\r\n"
             "fscan tx=mid peak=200 pct=100 dac=200 hits=2/2 rate=100.0%\r\n"
             "fscan tx=low peak=200 pct=95 dac=190 hits=0/2 rate=0.0%\r\n"
             "fscan tx=low peak=200 pct=100 dac=200 hits=2/2 rate=100.0%\r\n"
             "best tx=low peak=200 pct=100 dac=200 hits=2/2 rate=100.0%\r\nok\r\n"), "scan results: %s", since(start));
    CHECK(!g_field && g_probes == probes + 4 && g_f_xfers == polls + 16, "one poll per trial, one peak per TX");
    exchange("reader fscan low peak\n", "reader fscan low peak\r\nok tx=low peak=200\r\n");
    CHECK(g_probes == probes + 5 && g_f_xfers == polls + 16 && g_tx_applied == RF_TX_LOW, "peak only");
    const uint32_t focus = g_ctext_n;
    cline("reader fscan mid 2 dac 199 201 1\n");
    crun(500u);
    CHECK(!strcmp(since(focus), "reader fscan mid 2 dac 199 201 1\r\n"
                   "fscan tx=mid dac=199 hits=0/2 rate=0.0%\r\n"
                   "fscan tx=mid dac=200 hits=2/2 rate=100.0%\r\n"
                   "fscan tx=mid dac=201 hits=0/2 rate=0.0%\r\n"
                   "window tx=mid lo=200 hi=200 points=1 edge=none\r\n"
                   "best tx=mid dac=200 hits=2/2 rate=100.0%\r\nok\r\n"), "target scan: %s", since(focus));
    CHECK(g_f_xfers == polls + 22 && g_probes == probes + 5 && g_tx_applied == RF_TX_MID, "only mid");
    exchange("reader fscan\nreader stop\n", "reader fscan\r\nerr cancelled\r\nreader stop\r\nok\r\n");
    CHECK(!g_field && !rf_reader_override() && rf_tx_requested() == RF_TX_FULL, "restore after scan");
    g_win_hi = g_win_lo = 0;
    g_peak = 0;
#endif
    (void)snprintf(want, sizeof want, "reader poll\r\n%sok cards=1\r\n", card);
    exchange("reader poll\r\n", want);
    (void)snprintf(want, sizeof want, "reader fpoll FFFF\r\n%sok\r\n", card);
    exchange("reader fpoll FFFF\r\n", want);
    (void)snprintf(want, sizeof want, "reader poll f\r\n%sok cards=1\r\n", card);
    exchange("reader poll f\r\n", want);
    (void)snprintf(want, sizeof want, "reader fpoll 88B4\r\n%sok\r\n", card);
    exchange("reader fpoll 88B4\r\n", want);
    exchange("reader fpoll 12FC\r\n", "reader fpoll 12FC\r\nerr no-card\r\n");   /* no NDEF system on this card */
    size_t k = (size_t)sprintf(want, "reader fblk 3\r\nblk 03 svc=0009 ");
    k += rd_hex(want + k, fc->block[3], 16u);
    (void)sprintf(want + k, "\r\nok\r\n");
    exchange("reader fblk 3\r\n", want);
    k = (size_t)sprintf(want, "reader fblk 0x0D\r\nblk 0D svc=000B ");
    k += rd_hex(want + k, fc->block[13], 16u);
    (void)sprintf(want + k, "\r\nok\r\n");
    exchange("reader fblk 0x0D\r\n", want);
    k = (size_t)sprintf(want, "reader fread 000B 2 3 88B4\r\n");
    for (unsigned b = 2; b < 5u; b++) {
        k += (size_t)sprintf(want + k, "blk %02u ", b);
        k += rd_hex(want + k, fc->block[b], 16u);
        k += (size_t)sprintf(want + k, "\r\n");
    }
    (void)sprintf(want + k, "ok\r\n");
    exchange("reader fread 000B 2 3 88B4\r\n", want);
    (void)snprintf(want, sizeof want, "reader fsys\r\nsys 88B4 idm=%s pmm=%s name=amusement-ic\r\nok systems=1\r\n",
                   idm_h, pmm_h);
    rd_exchange("reader fsys\r\n", want, 100u);
    exchange("reader upage 4\r\n", "reader upage 4\r\nerr no-card\r\n");   /* no NFC-A card */
    g_card_f = false;
    exchange("reader fpoll FFFF\r\n", "reader fpoll FFFF\r\nerr no-card\r\n");
    exchange("reader poll\r\n", "reader poll\r\nok cards=0\r\n");
    exchange("reader close\r\n", "reader close\r\nok mode=idle\r\n");
    CHECK(!g_field, "field off");
}

/* ISO 14443B (air14b): poll's rf2040 extension line */
static void sc_rd_iso14b(void)
{
    uboot(0u, 0u);
    g_card = false;
    static const uint8_t pupi[4] = { 0x1A, 0x2B, 0x3C, 0x4D };
    iso14b_card_t card;
    iso14b_generic_card(&card, pupi);
    CHECK(air14b_add_card(&g_air_b, &card, 1u) == 0, "14B card");
    g_card_b = true;
    uint8_t atqb[16];
    const size_t al = iso14b_picc_atqb(&g_air_b.cards[0].picc, atqb);
    char want[256], h[40];
    h[rd_hex(h, atqb, al)] = 0;
    (void)snprintf(want, sizeof want, "reader poll\r\ncard tech=iso14b pupi=1A2B3C4D atqb=%s\r\nok cards=1\r\n", h);
    exchange("reader open\r\n", "reader open\r\nok mode=reader\r\n");
    exchange("reader poll\r\n", want);
    (void)snprintf(want, sizeof want, "reader poll b\r\ncard tech=iso14b pupi=1A2B3C4D atqb=%s\r\nok cards=1\r\n", h);
    exchange("reader poll b\r\n", want);
    g_card_b = false;
    exchange("reader poll\r\n", "reader poll\r\nok cards=0\r\n");
}

/* ISO 15693 (air15693: generic SLIX-like tags, 28 blocks x 4 B): vinv, vinfo, vblk, vdump; two tags */
static void v_uid_msb(char *o, unsigned i)
{
    uint8_t m[8];
    for (unsigned b = 0; b < 8u; b++) m[b] = g_air_v.cards[i].card.uid[7u - b];
    o[rd_hex(o, m, 8u)] = 0;
}
static void sc_rd_iso15693(void)
{
    uboot(0u, 0u);
    g_card = false;
    static const uint8_t fid0[8] = { 0, 0, 0, 0x31, 0x32, 0x33, 0x34, 0x35 };
    static const uint8_t fid1[8] = { 0, 0, 0, 0x91, 0xA2, 0xB3, 0xC4, 0x45 };
    CHECK(air15693_add_card(&g_air_v, fid0) == 0, "15693 tag");
    g_card_v = true;
    const uint8_t *mem = g_air_v.cards[0].mem;
    char uid[17], want[4096];
    v_uid_msb(uid, 0u);
    CHECK(!strncmp(uid, "E004", 4), "UID MSB first: E0 04 .. (%s)", uid);
    exchange("reader open\r\n", "reader open\r\nok mode=reader\r\n");
    (void)snprintf(want, sizeof want, "reader vinv\r\ntag uid=%s dsfid=00\r\nok tags=1\r\n", uid);
    rd_exchange("reader vinv\r\n", want, 200u);
    (void)snprintf(want, sizeof want, "reader poll v\r\ntag uid=%s dsfid=00\r\nok tags=1\r\n", uid);
    rd_exchange("reader poll v\r\n", want, 200u);
    CHECK(g_reader_led == RF_LED_CARD, "reader colour CARD");
    const uint32_t watch_from = g_ctext_n;
    cline("reader watch v\n");
    crun(650u);
    CHECK(count_from(watch_from, uid) == 1 && count_from(watch_from, "\rok tags=1 x2") == 1,
          "watch v updates the count without repeating inventory lines");
    exchange("\003", "\r\nok stopped\r\n");
    (void)snprintf(want, sizeof want, "reader vinfo\r\nok uid=%s mfr=nxp blocks=28 bsize=4 afi=00 dsfid=00 ic=01\r\n",
                   uid);
    rd_exchange("reader vinfo\r\n", want, 200u);
    /* vblk: three blocks, one refused (past the end: ISO 15693 error 10), addressed by UID */
    size_t k = (size_t)sprintf(want, "reader vblk %s 0,27,40,5\r\n", uid);
    uint16_t crc = 0xFFFFu;
    static const uint8_t blks[3] = { 0, 27, 5 };
    for (unsigned i = 0; i < 3u; i++) {
        if (i == 2u) k += (size_t)sprintf(want + k, "040 -- code=10\r\n");
        k += (size_t)sprintf(want + k, "%03u ", blks[i]);
        k += rd_hex(want + k, mem + 4u * blks[i], 4u);
        k += (size_t)sprintf(want + k, "\r\n");
        crc = rd_crc(crc, mem + 4u * blks[i], 4u);
    }
    (void)sprintf(want + k, "ok blocks=3 len=12 crc=%04X\r\n", crc);
    char req[64];
    (void)snprintf(req, sizeof req, "reader vblk %s 0,27,40,5\r\n", uid);
    rd_exchange(req, want, 200u);
    /* vdump: every block from the system information */
    unsigned r0 = rd_reqs();
    k = (size_t)sprintf(want, "reader vdump\r\n");
    crc = 0xFFFFu;
    for (unsigned b = 0; b < 28u; b++) {
        k += (size_t)sprintf(want + k, "%03u ", b);
        k += rd_hex(want + k, mem + 4u * b, 4u);
        k += (size_t)sprintf(want + k, "\r\n");
        crc = rd_crc(crc, mem + 4u * b, 4u);
    }
    (void)sprintf(want + k, "ok blocks=28 len=112 crc=%04X\r\n", crc);
    rd_exchange("reader vdump\r\n", want, 600u);
    CHECK(rd_reqs() - r0 == 28u, "vdump: one block per step (%u)", rd_reqs() - r0);
    /* a second tag: both listed (inventory order), vinfo without a UID is a collision, with one it works */
    CHECK(air15693_add_card(&g_air_v, fid1) == 1, "15693 tag 2");
    char uid1[17];
    v_uid_msb(uid1, 1u);
    const uint32_t from = g_ctext_n;
    cline("reader vinv\r\n");
    crun(300u);
    char l0[64], l1[64];
    (void)snprintf(l0, sizeof l0, "\r\ntag uid=%s dsfid=00\r\n", uid);
    (void)snprintf(l1, sizeof l1, "\r\ntag uid=%s dsfid=00\r\n", uid1);
    const char *t = since(from);
    CHECK(!strncmp(t, "reader vinv\r\ntag uid=", 21) && strstr(t, l0) && strstr(t, l1) &&
              strlen(t) == strlen("reader vinv") + strlen(l0) + strlen(l1) - 2u + strlen("ok tags=2\r\n") &&
              !strcmp(t + strlen(t) - strlen("\r\nok tags=2\r\n"), "\r\nok tags=2\r\n"),
          "vinv: both tags, then ok tags=2\n%s", t);
    rd_exchange("reader vinfo\r\n", "reader vinfo\r\nerr collision\r\n", 200u);
    (void)snprintf(want, sizeof want, "reader vinfo %s\r\nok uid=%s mfr=nxp blocks=28 bsize=4 afi=00 dsfid=00 ic=01\r\n",
                   uid1, uid1);
    (void)snprintf(req, sizeof req, "reader vinfo %s\r\n", uid1);
    rd_exchange(req, want, 200u);
    g_card_v = false;
    rd_exchange("reader vinv\r\n", "reader vinv\r\nok tags=0\r\n", 200u);
    rd_exchange("reader vinfo\r\n", "reader vinfo\r\nerr no-card\r\n", 200u);
    exchange("reader close\r\n", "reader close\r\nok mode=idle\r\n");
    CHECK(!g_field, "field off");
}

#if RF2040_AIME_CMD
/* the console locks to Aime with a session open (fwtest_usb_aime_reader): the close goes ahead of the Aime
 * request and switches the session's field off, no emulation restart; Aime then owns the front end; after
 * the DTR edge the console is back and the session closed */
static void sc_rd_aime(void)
{
    uboot(0u, 0u);
    exchange("reader open\r\n", "reader open\r\nok mode=reader\r\n");
    exchange("reader poll\r\n", "reader poll\r\n" RD_NTAG_CARD);
    CHECK(g_field, "the session's field");
    g_set.boot_mode = 0x0202u;                   /* would restart an NTAG215 emulation: must not */
    const unsigned r0 = rd_reqs(), ons = g_field_ons;
    const uint8_t fw = 0x94;
    acheck(AIME_CMD_FW_VERSION, NULL, 0, 0, &fw, 1);   /* a local Aime command: the lock alone */
    crun(10u);
    CHECK(!g_field && rd_reqs() - r0 == 2u && g_field_ons == ons, "the close (ahead of the Aime request) switched "
          "the field off, no restart (requests %u)", rd_reqs() - r0);
    acheck(AIME_CMD_RADIO_ON, NULL, 0, 0, NULL, 0);
    CHECK(g_field, "Aime's field on");
    mtu_dtr(false);
    crun(10u);
    mtu_dtr(true);
    crun(10u);
    exchange("reader poll\r\n", "reader poll\r\nerr reader-closed\r\n");
    exchange("reader open\r\n", "reader open\r\nok mode=reader\r\n");
    exchange("reader poll\r\n", "reader poll\r\n" RD_NTAG_CARD);
    g_set.boot_mode = 0u;

    /* review lifecycle-2: the lock's close (seq A) and the Aime request (seq B) both still queued when DTR drops:
     * the Aime disconnect aborts up to B, so A comes back ABORTED without running; core1 must post the close
     * again (the session is still open on core0, its field on) */
    CHECK(g_field, "the session's field");
    static uint8_t w[513];
    mtu_cdc_host_write(w, awire(w, 0x31, AIME_CMD_FW_VERSION, -1, NULL, 0));
    crun_c0_busy(3u);
    CHECK(rf_mb_req_count(RF_LANE_REQ) == 2u, "the close and the Aime request wait for core0 (%u)",
          (unsigned)rf_mb_req_count(RF_LANE_REQ));
    mtu_dtr(false);
    crun_c0_busy(2u);
    mtu_dtr(true);
    crun(30u);
    CHECK(!g_field, "the aborted close was posted again: the session's field off");
    char info[192];
    info_expect(info, sizeof info, "idle", "none");
    exchange("info\r\n", info);
    exchange("reader poll\r\n", "reader poll\r\nerr reader-closed\r\n");
}
#endif
#endif

static void sc_history(void)
{
    uboot(0u, 0u);
    exchange("\033[A\033[B", "");
    for (unsigned i = 0; i < 6; i++) {
        char cmd[16], expected[32];
        snprintf(cmd, sizeof cmd, "ping %u\n", i);
        snprintf(expected, sizeof expected, "ping %u\r\nok pong\r\n", i);
        exchange(cmd, expected);
    }
    exchange("pi\033", "pi");
    exchange("[", "");
    exchange("A", "\r\033[2Kping 5");
    exchange("\033OA\033[B\033OB", "\r\033[2Kping 4\r\033[2Kping 5\r\033[2Kpi");
    exchange("\033[A\033[A\033[A\033[A\033[A\033[A",
             "\r\033[2Kping 5\r\033[2Kping 4\r\033[2Kping 3\r\033[2Kping 2\r\033[2Kping 1");
    exchange("\b9\n", "\b \b9\r\nok pong\r\n");
    exchange("\033[A\n", "\r\033[2Kping 9\r\nok pong\r\n");
#if RF2040_READER_CMD && FWTEST_READER_REAL
    exchange("reader mblk 1 a 112233445566\n", "reader mblk 1 a 112233445566\r\nerr reader-closed\r\n");
    exchange("\033[A", "\r\033[2Kreader mblk 1 a 112233445566");
#endif
    mtu_dtr(false);
    crun(5u);
    mtu_dtr(true);
    crun(5u);
    exchange("\033[A\n", "\r\n");
    exchange("ping\n", "ping\r\nok pong\r\n");
    const uint32_t start = mtu.host_in_n;
    mtu.host_reads = false;
    for (unsigned i = 0; i < 150; i++) cline("\033[A\033[B");
    crun(50u);
    CHECK(mtu.rx_head != mtu.rx_tail, "history backpressure");
    mtu.host_reads = true;
    crun(300u);
    static const char redraw[] = "\r\033[2Kping\r\033[2K";
    CHECK(mtu.host_in_n == start + 150u * (sizeof redraw - 1u) && !usb_cdc_stats()->tx_dropped,
          "history retries never lose or duplicate a redraw");
    for (unsigned i = 0; i < 150; i++)
        CHECK(!memcmp(mtu.host_in + start + i * (sizeof redraw - 1u), redraw, sizeof redraw - 1u), "history pair %u", i);
}

static void sc_tab(void)
{
    uboot(0u, 0u);
    exchange("pi", "pi");
    exchange("\t", "ng ");
    CHECK(!usb_cdc_stats()->lines, "completion does not submit input");
    exchange("\b\177g\r\n", "\b \b\b \bg\r\nok pong\r\n");
    exchange("  /rg\t  gr\t\n", "  /rgb   green \r\nrgb r=0 g=255 b=0\r\n");
    exchange("st\t\t", "stat\r\nstatus stats\r\nstat");
    exchange("s\tread\t", "s reader ");
    exchange("\n", "\r\nstats c0 none\r\nstats end\r\n");
    exchange("ta\tstar\tm\t\t", "tag start mf1-\r\nmf1-4b1k mf1-7b1k mf1-4b4k mf1-7b4k\r\ntag start mf1-");
    exchange("4b1\t", "4b1k ");
    mtu_dtr(false);
    crun(5u);
    mtu_dtr(true);
    crun(5u);
    exchange("pi\t\n", "ping \r\nok pong\r\n");
    exchange("xx\t\n", "xx\r\nerr unsupported\r\n");
    exchange("//pi\t\n/ pi\t\n", "//pi\r\nerr\r\n/ pi\r\nerr\r\n");
    exchange("p\001i\t\n", "pi\r\nerr unsupported\r\n");

    char line[161];
    memset(line, ' ', 155u);
    memcpy(line + 155u, "pi", 3u);
    exchange(line, line);
    exchange("\t\n", "ng\r\nok pong\r\n"); /* exact fit, no room for the space */
    memset(line, ' ', 158u);
    memcpy(line + 158u, "p", 2u);
    exchange(line, line);
    exchange("\ti\t\n", "i\r\nerr len\r\n");

#if RF2040_READER_CMD
    exchange("rea\tpo\t\t", "reader poll \r\na f b v\r\nreader poll ");
#else
    exchange("rea\t", "rea");
#endif
    mtu_dtr(false);
    crun(5u);
    mtu_dtr(true);
    crun(5u);
#if RF2040_ARCADE
    exchange("arc\tsin\t", "arcade single ");
#else
    exchange("arc\t", "arc");
#endif
    mtu_dtr(false);
    crun(5u);
    mtu_dtr(true);
    crun(5u);

    /* Retry a blocked listing and a blocked extension without echoing twice. */
    const uint32_t from = mtu.host_in_n;
    mtu.host_reads = false;
    for (unsigned i = 0; i < 120u; i++) cline("lo\to\tff\t\n");
    crun(50u);
    CHECK(mtu.rx_head != mtu.rx_tail, "tab menus backpressure RX");
    mtu.host_reads = true;
    crun(400u);
    static const char expect[] = "log o\r\non off\r\nlog off \r\nlog off\r\n";
    const unsigned len = sizeof expect - 1u;
    CHECK(mtu.host_in_n == from + 120u * len && !usb_cdc_stats()->tx_dropped, "tab output complete");
    for (unsigned i = 0; i < 120u; i++)
        CHECK(!memcmp(mtu.host_in + from + i * len, expect, len), "menu %u echoed once", i);
}

#if RF2040_ARCADE
#include "arcade_test.inc"
#endif
static const sc_t g_usb_sc[] = {
    { "touch", sc_touch },
    { "history", sc_history }, { "tab", sc_tab },
#if RF2040_ARCADE
    { "arcade_cancel", sc_arcade_cancel }, { "arcade_flow", sc_arcade_flow },
    { "arcade_legacy", sc_arcade_legacy }, { "arcade", sc_arcade }, { "arcade_v", sc_arcade_v }, { "arcade_switch", sc_arcade_switch },
#endif
#if RF2040_AIME_CMD
    { "aime_cdc", sc_aime_cdc }, { "aime_felica", sc_aime_felica }, { "aime_flow", sc_aime_flow },
#else
    { "aime_off", sc_aime_off },
#endif
    { "cdc_pn532", sc_cdc_pn532 }, { "console", sc_console }, { "msc", sc_msc }, { "lock_uart", sc_lock_uart },
    { "pn_handoff", sc_pn_handoff },
    { "rgb", sc_rgb }, { "echo", sc_echo }, { "words", sc_words }, { "words_tx", sc_words_tx },
    { "pending", sc_pending }, { "diagnostics", sc_diagnostics },
    { "binary", sc_binary }, { "binary_aime", sc_binary_aime },
    { "lock_i2c", sc_lock_i2c_cdc }, { "disconnect", sc_disconnect }, { "disconnect_full", sc_disconnect_full }, { "binary_tx", sc_binary_tx }, { "reboot", sc_reboot }, { "suspend_cdc", sc_suspend_cdc },
    { "sniff_tx", sc_sniff_tx }, { "stats", sc_stats }, { "uart_libnfc", sc_uart_libnfc },
#if RF2040_READER_CMD && FWTEST_READER_REAL
    { "rd_watch", sc_rd_watch }, { "rd_binary", sc_rd_binary }, { "rd_target", sc_rd_target },
    { "rd_threshold", sc_rd_threshold }, { "rd_ntag", sc_rd_ntag }, { "rd_uart", sc_rd_uart }, { "rd_dtr", sc_rd_dtr }, { "rd_felica", sc_rd_felica },
    { "rd_iso14b", sc_rd_iso14b }, { "rd_iso15693", sc_rd_iso15693 },
#if RF2040_AIME_CMD
    { "rd_aime", sc_rd_aime },
#endif
#elif RF2040_READER_CMD
    { "reader", sc_reader }, { "reader_paced", sc_reader_paced }, { "reader_stop", sc_reader_stop }, { "reader_dtr", sc_reader_dtr },
    { "reader_lock", sc_reader_lock }, { "reader_owner", sc_reader_owner },
    { "reader_owner_uart", sc_reader_owner_uart }, { "reader_emu", sc_reader_emu },
    { "reader_takeover", sc_reader_takeover },
#endif
};

int main(int argc, char **argv)
{
#if RF2040_ARCADE
    if (argc == 4 && !strcmp(argv[1],"--probe")) return game_probe(argv[2],argv[3]);
#endif
    int fails = 0;
    for (unsigned i = 0; i < sizeof g_usb_sc / sizeof g_usb_sc[0]; i++) {
        if (argc > 1 && strcmp(argv[1], g_usb_sc[i].name) != 0) continue;
        fflush(stdout);
        const pid_t p = fork();
        if (p == 0) {
            g_usb_sc[i].fn();
            printf("  %-11s %d checks, %d failures\n", g_usb_sc[i].name, g_checks, g_fail);
            fflush(stdout);
            _exit(g_fail > 100 ? 100 : g_fail);
        }
        int st = 0;
        (void)waitpid(p, &st, 0);
        if (!WIFEXITED(st)) {
            printf("  %s: crashed (status %d)\n", g_usb_sc[i].name, st);
            fails++;
        } else {
            fails += WEXITSTATUS(st);
        }
    }
    printf("fwtest_usb_cdc (board %s): %d failures\n", UH_BOARD ? "zero" : "pico", fails);
    return fails != 0;
}

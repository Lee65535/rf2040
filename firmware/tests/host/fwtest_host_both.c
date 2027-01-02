// SPDX-License-Identifier: MIT
/* fwtest_host_both (docs/m3-design.md §6.5 FR-HOST-1, §5.7, §5.9, §4.1 rule 3; §15.12 S3 + S4 merge).
 *
 * Both hosts in ONE image, every host-side module REAL: the I2C slave driver (src/host/i2c_slave.c) on the
 * DW_apb_i2c register model (i2c_model.c) AND the UART host (src/host/uart_host.c) on the PL011 + DMA
 * model (mock_uart_dma.c), under the real host_link (lock, §6.6 policy), the real core1 loop (rf_core1.c),
 * regmap, PN532 command layer and I2C tunnel glue, dispatcher (rf_dispatch.c), core0 PN532 backend
 * (rf_pn532_be.c), MF1 reader executor (rf_mf1_exec.c over mf1_reader / crypto1 / iso14a_pcd) and reader
 * exchange job (rf_reader.c), down to the virtual 14A air (air14a.c) with real PICC models (NTAG215,
 * MIFARE Classic 1K emulator). Mocked: the RF HAL, the personality runtime, the boot strap sampling
 * (src/hal/host_detect.c is firmware), the store (flash ops answer OK), the flash park's CORE side (the
 * test plays the park loop: core1 thread and tick stop, the I2C IRQ is masked, the service the driver
 * registered with rf_flash_park_set_service is called every ms; the UART DMA keeps running).
 *
 * Proves the S3 x S4 interactions no slice test could:
 *   i2c_first    auto transport: the first I2C trigger (Mode, the T2 script) is the FR-HOST-1 proof: the
 *                driver's host_link_i2c_note -> locked to I2C (rf_host_lock), the slave stays on, a UART
 *                PN532 frame is not answered (bytes dropped); the T2 REQA returns the NTAG's ATQA; then the
 *                I2C PN532 tunnel (Shortcut 0x0020): RFConfiguration, InListPassiveTarget (NTAG215 found
 *                through rf_pn532_be), InDataExchange READ 4 -- NFCStatus 0x0080, the answer in the port;
 *   uart_first   auto transport: a libnfc-style wake-up + SAMConfiguration locks UART; host_link disables
 *                the REAL slave (IRQ off, pins SIO, park service removed): an I2C write is NACKed and
 *                notes nothing; InListPassiveTarget + InDataExchange READ over the UART;
 *   uart_mf1     nfc-mfclassic over the UART through S3's REAL rf_mf1_exec (S4 tested a model): InList
 *                activates through the hook (§5.9 26), wrong key -> 0x14, AUTH A -> 0x00, READ / WRITE /
 *                READ back, nested AUTH B with the card's set key, the card image changes;
 *   tunnel_mf1   the same over I2C: regmap tunnel -> pn532 -> RF_OP_PN532 -> rf_pn532_be -> rf_mf1_exec;
 *   park         auto transport, a 300 ms flash park (core1 parked): the park service serves an I2C
 *                TagAddr write + read (no trigger: no proof) while a UART wake-up + SAMConfiguration
 *                frame fills the RX DMA ring with no CPU read; after the park the frame is ACKed <= 2 ms
 *                later and answered, UART locks, the slave goes off;
 *   park_tie     the same park with an I2C trigger committed by the park service AND a UART frame in the
 *                ring: host_link_poll takes the I2C note first (documented tie rule, §15.12): locked to
 *                I2C, the UART frame unanswered, the slave stays on;
 *   mid_write    a UART lock while an I2C trigger write is open (first data byte seen, early BUSY up): the
 *                disable abandons the write, BUSY (pin and status) drops, the write's tail changes nothing;
 *   fixed_uart   transport 1 (UART): the first poll disables the real slave; I2C never notes.
 *   tun_*        (final-review fixes 1/2, §15.20) an I2C tunnel InListPassiveTarget that never ends (14B, no
 *                card) is aborted by a held flash-lane trigger (EpWrite 1, SettingsCtl 1) and by a Mode write
 *                that leaves the tunnel (0x0100, 0x0300, unsupported); the control (Mode 0) as before.
 * Each scenario runs in a fork()ed child (every module keeps static state, as on the target). */
#define _DEFAULT_SOURCE
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include "pico/stdlib.h"
#include "mock_uart_dma.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"

#include "rf_board.h"
#include "uart_host.h"
#include "host_link.h"
#include "host_lock.h"
#include "i2c_slave.h"
#include "rf_app_cfg.h"
#include "rf_app_hooks.h"
#include "rf_dispatch.h"
#include "rf_core1.h"
#include "rf_status.h"
#include "rf_mailbox.h"
#include "rf_log.h"
#include "rf_pers.h"
#include "rf_reader.h"
#include "rf_settings.h"
#include "rf_flash_park.h"
#include "rf_pn532_be.h"
#include "rf_mf1_exec.h"
#include "nfcstatus.h"
#include "rf_flash_allow.h"   /* RF_FA_NOHOST_MS (tun_flash under FWTEST_APP) */
#include "regmap.h"
#include "pn532_cmd.h"
#include "pn532_frame.h"
#include "hal/rf_host_detect.h"
#include "hal/rf_leds.h"
#include "rf_engine.h"
#include "hal/rf_thresh.h"
#include "rf_thresh_search.h"
#include "iso14a_pcd.h"
#include "iso14a_reader.h"
#include "iso14b_reader_rf.h"
#include "iso14b_frame.h"
#include "felica_pcd.h"
#include "felica_reader_rf.h"
#include "iso15693_reader_rf.h"
#include "ntag21x.h"
#include "mf1_card.h"
#include "mf1_emul.h"
#include "air14a.h"
#include "iso14a.h"

int g_irq_depth, g_irq_errors;   /* hardware/sync.h mock */

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 60) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

/* ---------------------------------------------------------------- mock register blocks (uart_host pins) */
static union { pwm_hw_t hw; uint8_t raw[0x2000]; } s_pwm;
static union { io_bank0_hw_t hw; uint8_t raw[0x2000]; } s_io;
static union { pads_bank0_hw_t hw; uint8_t raw[0x2000]; } s_pads;
pwm_hw_t *const mock_pwm_hw = &s_pwm.hw;
io_bank0_hw_t *const mock_io_bank0_hw = &s_io.hw;
pads_bank0_hw_t *const mock_pads_bank0_hw = &s_pads.hw;

/* ---------------------------------------------------------------- flash park: the test is the park loop */
static void (*g_park_svc)(void);
void rf_flash_park_set_service(void (*svc)(void)) { g_park_svc = svc; }

/* ---------------------------------------------------------------- clock and the two cores */
static uint32_t g_now = 1000u;       /* virtual µs */
static uint32_t g_c1_last;           /* last core1 tick */
static bool g_parked;                /* core1 parked: no tick / step; the park service runs; DMA runs */
static unsigned g_park_calls;
static unsigned U_IDX;
volatile bool rf_core1_host_stop;

uint32_t time_us_32(void) { return g_now; }
uint64_t time_us_64(void) { return g_now; }
void busy_wait_us_32(uint32_t us) { g_now += us; }
bool rf_dispatch_host_alarm_armed(void) { return false; }
void rf_core1_host_feed(void) {}
#ifndef FWTEST_APP   /* fwtest_app_e2e (M3-S7c) includes this file with the real USB: core0 runs inside core1's waits */
void rf_core1_host_wfe(void) {}
#else
static int g_c1_nested;              /* core1 is inside rf_core1_wait (a TinyUSB callback / console wait) */
#endif

static uint32_t g_shift_acc;
static void wire_poll(void);
static void core1_ms(void)
{
    mock_dma_run();
    if (!g_parked) {
        rf_core1_tick();
        (void)rf_core1_step(g_c1_last);
    } else {
        if (g_park_svc != (void (*)(void))0) { g_park_svc(); g_park_calls++; }   /* rf_flash_park_loop */
        (void)mi2c_run();            /* the I2C master advances as far as the parked slave lets it */
        if (g_park_svc != (void (*)(void))0) g_park_svc();
    }
    mock_dma_run();
    const uint32_t baud = rf_uart_host_stats()->baud != 0u ? rf_uart_host_stats()->baud : 921600u;
    g_shift_acc += baud / 10u;
    const uint32_t n = g_shift_acc / 1000u;
    g_shift_acc -= n * 1000u;
    if (n != 0u) mock_uart_tx_shift(U_IDX, n);
    mock_dma_run();
    wire_poll();
}
static void core1_catchup(void)
{
#ifdef FWTEST_APP
    if (g_c1_nested) {               /* core1 sleeps in rf_core1_wait: its tick only, no step */
        while ((uint32_t)(g_now - g_c1_last) >= RF_APP_TICK_US) {
            g_c1_last += RF_APP_TICK_US;
            rf_core1_tick();
            mock_dma_run();
        }
        return;
    }
#endif
    while ((uint32_t)(g_now - g_c1_last) >= RF_APP_TICK_US) {
        g_c1_last += RF_APP_TICK_US;
        core1_ms();
    }
}
void rf_dispatch_host_wfe(void)
{
    g_now += 1000u;
    core1_catchup();
}
static void h_step(void)
{
    const uint32_t t0 = g_now;
    (void)rf_dispatch_iter();
    if (g_now == t0) g_now += 100u;
    core1_catchup();
}
static void run_ms(uint32_t ms)
{
    const uint32_t end = g_now + ms * 1000u;
    while ((int32_t)(g_now - end) < 0) h_step();
}

/* ---------------------------------------------------------------- RF HAL + air */
static bool g_field;
static unsigned g_xfers;
static air14a_t g_air;
static ntag21x_t g_tag;
static mf1_card_t g_mcard;
static mf1_emul_t g_emul;
static iso14a_pcd_t g_pcd;
#define AIR_T_RESET_US 5100u         /* a field gap this long resets the PICCs (ISO/IEC 14443-3 t_RESET) */
static uint32_t g_off_at;
static bool g_off_seen;
#include "rf_tx.h"
void rf_tx_apply(void) {}
void rf_field_on(void)
{
    if (!g_field && (!g_off_seen || g_now - g_off_at >= AIR_T_RESET_US)) air14a_field_reset(&g_air);
    g_field = true;
}
void rf_field_off(void)
{
    if (g_field) { g_off_at = g_now; g_off_seen = true; }
    g_field = false;
}
void rf_load_off(void) {}
bool rf_field_is_on(void) { return g_field; }
bool rf_engine_init(void) { return true; }
uint32_t rf_thresh_apply(uint16_t duty) { (void)duty; return 0u; }
uint16_t rf_thresh_cal_reader_peak(void) { return RF_THRESH_NONE; }
void rf_thresh_apply_async(uint16_t duty) { (void)duty; }
void rf_thresh_set_cancel(bool (*cancel)(void)) { (void)cancel; }
bool rf_thresh_cancelled(void) { return false; }
rf_status_t iso14a_reader_xfer(void *ctx, const iso14a_pcd_tx_t *tx, iso14a_pcd_rx_t *rx)
{
    (void)ctx;
    g_xfers++;
    g_now += 600u;
    rx->nbits = 0u;
    rx->coll_bit = -1;
    if (!g_field) return RF_NORESP;
    return air14a_xfer(&g_air, tx, rx);
}
iso14a_pcd_t *iso14a_reader_pcd(void) { return &g_pcd; }
rf_status_t iso14b_rf_xfer_ex(void *ctx, const uint8_t *wire, uint32_t n, uint32_t wait_nfc, uint8_t *rx,
                              uint32_t rx_max, uint32_t *rx_len, const iso14b_pcd_tx_t *tx)
{
    (void)ctx; (void)wire; (void)n; (void)wait_nfc; (void)rx; (void)rx_max; (void)tx;
    g_now += 1000u;
    *rx_len = 0u;
    return RF_NORESP;
}
rf_status_t felica_rf_xfer(void *ctx, const felica_pcd_req_t *rq, felica_pcd_resp_t *resp, uint32_t max, uint32_t *n)
{
    (void)ctx; (void)rq; (void)resp; (void)max;
    g_now += 3000u;
    *n = 0u;
    return RF_NORESP;
}
rf_status_t iso15693_rf_xfer(void *ctx, const uint8_t *wire, uint32_t n, uint32_t wait, uint8_t *rx, uint32_t rx_max,
                             uint32_t *rx_len)
{
    (void)ctx; (void)wire; (void)n; (void)wait; (void)rx; (void)rx_max;
    *rx_len = 0u;
    return RF_NORESP;
}

rf_status_t rf_pers_start(const rf_pers_desc_t *d, const uint8_t *img, uint32_t len)
{
    (void)d; (void)img; (void)len;
    return RF_PARAM;
}
rf_status_t rf_pers_run(uint32_t chunk_us, rf_pers_stats_t *acc) { (void)chunk_us; (void)acc; return RF_PARAM; }
void rf_pers_stop(void) {}
rf_status_t rf_pers_resume(void) { return RF_PARAM; }
uint32_t rf_pers_export(uint8_t *img, uint32_t max) { (void)img; return max; }
rf_pers_kind_t rf_pers_loaded(void) { return RF_PERS_NONE; }
bool rf_pers_running(void) { return false; }
void rf_pers_set_cal_cancel(bool (*cancel)(void)) { (void)cancel; }
#ifdef FWTEST_APP
static const rf_pers_diag_t g_tag_diag = {
    .switches = 3000000000u, .session_switches = 2u, .duty = 4123u, .kind = RF_PERS_NTAG,
    .reply_chunk_end_us = 415000u, .reply_duty = 1900u,
    .rssi_now = 812u, .rssi_start = 35u, .rssi_first_frame = 790u, .rssi_min = 12u, .rssi_max = 1450u,
    .field_ms = 61234u, .deaf_switches = 3u,
};
void rf_pers_diag_get(rf_pers_diag_t *out) { *out = g_tag_diag; }
#endif
void rf_leds_selftest_start(void) {}
static uint8_t g_led_level;
void rf_leds_brightness(uint8_t level) { g_led_level = level; }
static uint8_t g_led_speed = 100u;
void rf_leds_set_speed(uint8_t percent) { g_led_speed = percent; }
uint8_t rf_leds_speed(void) { return g_led_speed; }
uint8_t rf_leds_level(void) { return g_led_level; }
static rf_led_effect_t g_effect;
static uint8_t g_rgb[3];
void rf_leds_panel(uint8_t r, uint8_t g, uint8_t b) { rf_leds_effect(RF_LED_STATIC, r, g, b); }
void rf_leds_effect(rf_led_effect_t effect, uint8_t r, uint8_t g, uint8_t b)
{
    g_effect = effect;
    g_rgb[0] = r;
    g_rgb[1] = g;
    g_rgb[2] = b;
}
rf_led_effect_t rf_leds_get_effect(uint8_t rgb[3])
{
    memcpy(rgb, g_rgb, 3);
    return g_effect;
}
void rf_leds_reader(rf_reader_led_t state) { (void)state; }
bool rf_leds_step(uint32_t now_us) { (void)now_us; return false; }

/* ---------------------------------------------------------------- boot strap sampling (host_detect.c) */
static rf_transport_t g_strap = RF_TRANSPORT_NONE, g_locked = RF_TRANSPORT_NONE;
rf_transport_t rf_host_detect_boot(void) { return g_strap; }
void rf_host_lock(rf_transport_t t)
{
    if (g_locked == RF_TRANSPORT_NONE) g_locked = t;
}
rf_transport_t rf_host_transport(void) { return g_locked; }

/* ---------------------------------------------------------------- slices not under test (S2 store, S5, S6) */
static unsigned g_flash_ops;   /* final-review fixes 1/2 (§15.20): flash ops run */
int32_t rf_hook_flash_op(const rf_req_t *rq, uint16_t *nfc_status) { (void)rq; *nfc_status = 0u; g_flash_ops++; return 0; }
bool rf_hook_slot_read(uint32_t tag_addr, uint8_t *dst, uint32_t len, bool *torn)
{
    (void)tag_addr; (void)dst; (void)len;
    *torn = false;
    return false;
}
bool rf_hook_file_read(const rf_pers_desc_t *d, uint32_t tag_addr, uint8_t *dst, uint32_t len)
{
    (void)d; (void)tag_addr; (void)dst; (void)len;
    return false;
}
int32_t rf_hook_sniff_start(const rf_req_t *rq) { (void)rq; return (int32_t)RF_RC_REJECTED; }
void rf_hook_sniff_stop(void) {}
bool rf_hook_sniff_active(void) { return false; }
void rf_hook_sniff_step(uint32_t chunk_us) { (void)chunk_us; }
#ifndef FWTEST_APP   /* fwtest_app_e2e links the real rf_stats_c0.c */
uint32_t rf_hook_stats_c0(void *dst, uint32_t max) { (void)dst; (void)max; return 0u; }   /* M3-S7c /stats (rf_stats_c0.c in the app) */
#endif
void rf_hook_core1_park_init(void) {}
bool rf_hook_settings_read(void *out) { (void)out; return false; }
#ifndef FWTEST_APP                   /* fwtest_app_e2e links the real src/host/usb_*.c */
bool rf_hook_flash_allowed(uint32_t now_ms) { (void)now_ms; return true; }
void rf_hook_usb_init(void) {}
void rf_hook_usb_task(void) {}
bool rf_hook_cdc_rsp(const rf_rsp_t *rs) { (void)rs; return true; }
/* M3-S5 CDC /log mirror hooks (usb_cdc.c in the app): off here */
bool rf_hook_cdc_log_on(void) { return false; }
uint32_t rf_hook_cdc_log_sink(const uint8_t *b, uint32_t n, bool all) { (void)b; return all ? n : 0u; }
#endif

/* S3's real rf_hook_mf1_exec (rf_mf1_exec.c), counted through -Wl,--wrap (run.sh) */
int32_t __real_rf_hook_mf1_exec(rf_mf1_job_t *j, uint16_t *nfc_status, uint16_t *rx_len);
int32_t __wrap_rf_hook_mf1_exec(rf_mf1_job_t *j, uint16_t *nfc_status, uint16_t *rx_len);
static unsigned g_mf1_calls, g_mf1_act;
int32_t __wrap_rf_hook_mf1_exec(rf_mf1_job_t *j, uint16_t *nfc_status, uint16_t *rx_len)
{
    g_mf1_calls++;
    if (j->n >= 1u && (j->in[0] == 0x26u || j->in[0] == 0x52u)) g_mf1_act++;
    return __real_rf_hook_mf1_exec(j, nfc_status, rx_len);
}

/* ---------------------------------------------------------------- the UART host side of the wire */
static pn_rx_t g_hp;
static uint32_t g_wire_rd;
#define EV_MAX 64u
typedef struct { uint8_t kind; uint32_t t; uint16_t n; uint8_t body[PN532_BODY_MAX]; } ev_t;
static ev_t g_ev[EV_MAX];
static unsigned g_ev_n, g_ev_rd;

static void wire_poll(void)
{
    const uint32_t n = mock_ud.wire_n[U_IDX];
    while (g_wire_rd < n) {
        const uint8_t b = mock_ud.wire[U_IDX][g_wire_rd % sizeof mock_ud.wire[U_IDX]];
        g_wire_rd++;
        const pn_rx_ev_t e = pn_rx_byte(&g_hp, b);
        if (e == PN_RX_NONE || e == PN_RX_BAD) continue;
        if (g_ev_n < EV_MAX) {
            ev_t *v = &g_ev[g_ev_n++];
            v->kind = (uint8_t)e;
            v->t = g_c1_last;
            v->n = e == PN_RX_FRAME ? g_hp.len : 0u;
            if (e == PN_RX_FRAME) memcpy(v->body, g_hp.body, g_hp.len);
        }
    }
    if (mock_ud.wire_n[U_IDX] > 6000u && g_wire_rd == mock_ud.wire_n[U_IDX]) {
        mock_ud.wire_n[U_IDX] = 0u;
        g_wire_rd = 0u;
    }
}
static uint32_t g_last_rx_t;
static void host_send(const uint8_t *b, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        if (!mock_uart_rx_push(U_IDX, b[i])) {
            mock_dma_run();
            (void)mock_uart_rx_push(U_IDX, b[i]);
        }
    }
    mock_dma_run();
    g_last_rx_t = g_now;
}
static void host_frame(const uint8_t *body, uint16_t n)
{
    uint8_t f[PN532_FRAME_MAX];
    host_send(f, pn_build_frame(f, body, n));
}
static const ev_t *next_ev(uint32_t ms)
{
    const uint32_t end = g_now + ms * 1000u;
    while (g_ev_rd >= g_ev_n && (int32_t)(g_now - end) < 0) h_step();
    if (g_ev_rd >= g_ev_n) return (const ev_t *)0;
    return &g_ev[g_ev_rd++];
}
static void ev_flush(void) { g_ev_rd = g_ev_n; }
static uint16_t cmd(const uint8_t *body, uint16_t n, uint8_t *ans, uint32_t ms, const char *what)
{
    ev_flush();
    host_frame(body, n);
    const ev_t *a = next_ev(50u);
    CHECK(a != (const ev_t *)0 && a->kind == PN_RX_ACK, "%s: ACK", what);
    if (a == (const ev_t *)0 || a->kind != PN_RX_ACK) return 0u;
    CHECK(a->t - g_last_rx_t <= 2000u, "%s: ACK latency %u us > 2 ms", what, (unsigned)(a->t - g_last_rx_t));
    const ev_t *r = next_ev(ms);
    CHECK(r != (const ev_t *)0 && r->kind == PN_RX_FRAME, "%s: answer frame", what);
    if (r == (const ev_t *)0 || r->kind != PN_RX_FRAME) return 0u;
    memcpy(ans, r->body, r->n);
    return r->n;
}
#define CMD(ans, ms, what, ...) cmd((const uint8_t[]){ __VA_ARGS__ }, \
    (uint16_t)sizeof((const uint8_t[]){ __VA_ARGS__ }), ans, ms, what)
static const uint8_t g_wake[16] = { 0x55, 0x55, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
static const uint8_t g_sam[5] = { 0xD4, 0x14, 0x01, 0x14, 0x01 };
static void wake_and_sam(void)
{
    host_send(g_wake, sizeof g_wake);
    uint8_t a[PN532_BODY_MAX];
    const uint16_t n = cmd(g_sam, sizeof g_sam, a, 50u, "SAMConfiguration");
    CHECK(n == 2u && a[0] == 0xD5 && a[1] == 0x15, "SAMConfiguration answer (n %u)", n);
}

/* ---------------------------------------------------------------- the I2C master */
static unsigned bus_w(uint16_t reg, const uint8_t *d, unsigned n)
{
    mi2c_q_reg_write(reg, d, n);
    return mi2c_run();
}
static void bw(uint16_t reg, const uint8_t *d, unsigned n) { CHECK(bus_w(reg, d, n) == 0u, "I2C write %04x", reg); }
static void bw16(uint16_t reg, uint16_t v)
{
    const uint8_t b[2] = { (uint8_t)v, (uint8_t)(v >> 8) };
    bw(reg, b, 2u);
}
static void bw8(uint16_t reg, uint8_t v) { bw(reg, &v, 1u); }
static void br(uint16_t reg, uint8_t *d, unsigned n)
{
    mi2c_q_reg_read(reg, d, n);
    CHECK(mi2c_run() == 0u, "I2C read %04x", reg);
}
static uint16_t br16(uint16_t reg)
{
    uint8_t b[2] = { 0xEEu, 0xEEu };
    br(reg, b, 2u);
    return (uint16_t)(b[0] | (b[1] << 8));
}
static uint16_t poll_done(unsigned max_ms)
{
    unsigned ms = 0u;
    uint16_t st = br16(RM_A_NFCSTATUS);
    while ((st & RM_ST_BUSY) && ms < max_ms) {
        run_ms(1u);
        ms++;
        st = br16(RM_A_NFCSTATUS);
    }
    return st;
}
static void status_clear(void) { bw16(RM_A_NFCSTATUS, 0u); run_ms(2u); }
/* a data-port exchange (reader mode or the PN532 tunnel): NFCStatus, rx = RxLen bytes */
static uint16_t xchg(const uint8_t *tx, unsigned n, uint8_t *rx, uint16_t *rl, unsigned max_ms)
{
    status_clear();
    bw(RM_A_DATA, tx, n);
    const uint16_t st = poll_done(max_ms);
    *rl = br16(RM_A_RXLEN);
    if (*rl != 0u && rx != (uint8_t *)0) br(RM_A_DATA, rx, *rl > 64u ? 64u : *rl);
    return st;
}
#define TUN(rx, rl, ...) xchg((const uint8_t[]){ __VA_ARGS__ }, \
    (unsigned)sizeof((const uint8_t[]){ __VA_ARGS__ }), rx, rl, 500u)

/* ---------------------------------------------------------------- boot */
static rf_settings_t g_set;
static const uint8_t g_uid7[7] = { 0x04, 0x51, 0x2A, 0x6C, 0x1B, 0x77, 0x80 };
static const uint8_t g_muid[4] = { 0xC3u, 0x5Au, 0x10u, 0x7Eu };
static const uint8_t g_key2b[6] = { 0x1Au, 0x98u, 0x2Cu, 0x7Eu, 0x45u, 0x9Au };
static void boot(uint8_t transport, uint8_t diag, bool mf1)
{
    mock_uart_dma_reset();
#if RF2040_CARRIER_V1_0_0
    rf_board_select(RF_BOARD_ZERO, RF_BOARD_SRC_FORCED);
    rf_board_id_low_samples = rf_board_id2_low_samples = RF_BOARD_ID_SAMPLES;
#else
    rf_board_select(RF_BOARD_PICO, RF_BOARD_SRC_FORCED);
#endif
    U_IDX = rf_board.uart_index;
    for (unsigned g = 0; g < 30u; g++) {
        s_pads.hw.io[g] = 0x56u + g;
        s_io.hw.io[g].ctrl = 0x1fu | (g << 8);
    }
    mi2c_reset(RF_SYSCLK_KHZ_NOMINAL * 1000u);
    mi2c_cfg_isr_mode(MI2C_EAGER);
    rf_settings_defaults(&g_set);
    g_set.transport = transport;
    g_set.diag = diag;
    air14a_cfg_t c;
    memset(&c, 0, sizeof c);
    c.seed = 0x5EEDu;
    air14a_init(&g_air, &c);
    iso14a_picc_cfg_t pc;
    if (mf1) {
        CHECK(mf1_card_default(&g_mcard, MF1_TYPE_1K, g_muid, 4u), "mf1 card");
        memcpy(g_mcard.blocks[11] + 10, g_key2b, 6);     /* sector 2: key B set, access 7F 07 88 */
        g_mcard.blocks[11][6] = 0x7Fu;
        g_mcard.blocks[11][7] = 0x07u;
        g_mcard.blocks[11][8] = 0x88u;
        for (int i = 0; i < 16; i++) g_mcard.blocks[4][i] = (uint8_t)(0x40 + i);
        for (int i = 0; i < 16; i++) g_mcard.blocks[8][i] = (uint8_t)(0x80 + i);
        mf1_emul_init(&g_emul, &g_mcard, 0x1234567u);
        mf1_emul_picc_cfg(&g_emul, &pc);
    } else {
        CHECK(ntag21x_init(&g_tag, NTAG215, g_uid7), "ntag init");
        for (unsigned p = 4; p < 12; p++)
            for (unsigned k = 0; k < 4; k++) g_tag.pages[p][k] = (uint8_t)(p * 16u + k);
        ntag21x_picc_cfg(&g_tag, &pc);
    }
    CHECK(air14a_add_tag(&g_air, &pc, 0, 0x1000u) != (air14a_tag_t *)0, "air tag");
    (void)uart_init(U_IDX ? uart1 : uart0, 921600u);
    g_pcd.xfer = iso14a_reader_xfer;
    g_pcd.ctx = (void *)0;
    pn_rx_init(&g_hp);
    rf_mb_init();
    rf_status_init(-1);
    rf_log_reset();
    rf_dispatch_init();
    rf_core1_boot_args.settings = &g_set;
    rf_core1_boot_args.usb_serial = "0011223344556677";
    rf_core1_init();
    rf_mf1_exec_set_card((const iso14a_card_t *)0);
    g_c1_last = g_now;
    run_ms(5u);
}
static bool slave_on(void)
{
    const mi2c_stats_t *s = mi2c_stats();
    return s->irq_en && s->pins_i2c && g_park_svc == rf_i2c_slave_service && mi2c_reg(I2C_IC_ENABLE_OFFSET) == 1u;
}
static bool slave_off(void)
{
    const mi2c_stats_t *s = mi2c_stats();
    return !s->irq_en && !s->pins_i2c && g_park_svc == (void (*)(void))0 && mi2c_reg(I2C_IC_ENABLE_OFFSET) == 0u;
}

/* ================================================================ scenarios */
static void sc_i2c_first(void)
{
    boot(0u, 0u, false);
    CHECK(host_link_lock()->st == HL_LISTEN && slave_on() && g_locked == RF_TRANSPORT_NONE,
          "auto: listening on both, slave on");
    /* the T2 script: its first trigger is the proof */
    bw16(RM_A_MODE, RM_MODE_READER);
    run_ms(2u);
    CHECK(rf_i2c_slave_stats()->host_notes == 1u && host_link_stats()->i2c_notes == 1u,
          "the Mode write noted the I2C host once (driver %u, host_link %u)",
          (unsigned)rf_i2c_slave_stats()->host_notes, (unsigned)host_link_stats()->i2c_notes);
    CHECK(host_link_lock()->st == HL_LOCKED && host_link_lock()->t == RF_TRANSPORT_I2C && g_locked == RF_TRANSPORT_I2C,
          "locked to I2C (rf_host_lock)");
    CHECK(slave_on() && host_link_stats()->i2c_off == 0u, "the slave stays on");
    /* a UART PN532 host now: unanswered, bytes dropped */
    ev_flush();
    host_send(g_wake, sizeof g_wake);
    host_frame((const uint8_t[]){ 0xD4, 0x02 }, 2u);
    run_ms(20u);
    CHECK(g_ev_rd == g_ev_n && host_link_stats()->rx_dropped >= 9u, "UART frame not answered, dropped (%u)",
          (unsigned)host_link_stats()->rx_dropped);
    /* the rest of T2: REQA -> ATQA 44 00 */
    bw16(RM_A_RFCONFIG, 0x0101u);
    bw8(RM_A_RFON, 1u);
    bw8(RM_A_TXLASTBIT, 7u);
    uint8_t rx[64];
    uint16_t rl = 0u;
    uint16_t s = xchg((const uint8_t[]){ 0x26u }, 1u, rx, &rl, 200u);
    CHECK(s == RM_ST_DONE && rl == 2u && rx[0] == 0x44u && rx[1] == 0x00u, "T2: ATQA 44 00 (%04x, %u)", s, rl);
    /* the PN532 tunnel over I2C: a field cycle first (the NTAG is READY after the bare REQA) */
    bw8(RM_A_RFON, 0u);
    run_ms(10u);
    bw8(RM_A_TXLASTBIT, 0u);
    bw16(RM_A_SHORTCUT, RM_SC_PN532KILLER);
    run_ms(3u);
    s = TUN(rx, &rl, 0xD4, 0x02);
    CHECK(s == RM_ST_PN532_DONE && rl == 6u && rx[0] == 0xD5 && rx[1] == 0x03 && rx[2] == 0x32,
          "tunnel GetFirmwareVersion (%04x, %u)", s, rl);
    s = TUN(rx, &rl, 0xD4, 0x32, 0x01, 0x01);
    CHECK(s == RM_ST_PN532_DONE && rl == 2u && rx[1] == 0x33 && g_field, "tunnel RFConfiguration field on (%04x)", s);
    s = TUN(rx, &rl, 0xD4, 0x32, 0x05, 0xFF, 0x01, 0x02);
    CHECK(s == RM_ST_PN532_DONE && rl == 2u, "tunnel MaxRetries (%04x)", s);
    const unsigned x0 = g_xfers;
    s = TUN(rx, &rl, 0xD4, 0x4A, 0x01, 0x00);
    CHECK(s == RM_ST_PN532_DONE && rl == 15u && rx[1] == 0x4B && rx[2] == 1u && rx[5] == 0x44 && rx[6] == 0x00 &&
              rx[7] == 7u && memcmp(&rx[8], g_uid7, 7) == 0 && g_xfers - x0 >= 3u,
          "tunnel InListPassiveTarget through rf_pn532_be: NTAG215 (%04x, %u, NbTg %u)", s, rl, rl > 2u ? rx[2] : 0u);
    s = TUN(rx, &rl, 0xD4, 0x40, 0x01, 0x30, 0x04);
    CHECK(s == RM_ST_PN532_DONE && rl == 19u && rx[1] == 0x41 && rx[2] == 0x00 && memcmp(&rx[3], g_tag.pages[4], 16) == 0,
          "tunnel InDataExchange READ 4 (%04x, %u)", s, rl);
    CHECK(rf_i2c_slave_stats()->host_notes >= 2u && host_link_lock()->t == RF_TRANSPORT_I2C && slave_on(),
          "still locked to I2C, slave on");
    /* any Mode write leaves the tunnel */
    bw16(RM_A_MODE, RM_MODE_READER);
    run_ms(3u);
    s = xchg((const uint8_t[]){ 0x26u }, 1u, rx, &rl, 200u);
    CHECK((s & RM_ST_PN532_DONE) == 0u, "Mode left the tunnel (%04x)", s);
}

static void sc_uart_first(void)
{
    boot(0u, 0u, false);
    wake_and_sam();
    CHECK(host_link_lock()->t == RF_TRANSPORT_UART && g_locked == RF_TRANSPORT_UART, "locked to UART");
    CHECK(slave_off() && host_link_stats()->i2c_off == 1u, "host_link disabled the real slave (IRQ, pins, park svc)");
    const unsigned nack0 = mi2c_stats()->nacked;
    CHECK(bus_w(RM_A_MODE, (const uint8_t[]){ 0x00u, 0x01u }, 2u) == 0u && mi2c_stats()->nacked == nack0 + 1u,
          "an I2C write is NACKed");
    run_ms(3u);
    CHECK(rf_i2c_slave_stats()->host_notes == 0u && host_link_stats()->i2c_notes == 0u &&
              host_link_lock()->t == RF_TRANSPORT_UART, "and notes nothing");
    uint8_t a[PN532_BODY_MAX];
    uint16_t n = CMD(a, 50u, "RFConfiguration field on", 0xD4, 0x32, 0x01, 0x01);
    CHECK(n == 2u && g_field, "field on");
    n = CMD(a, 200u, "InListPassiveTarget", 0xD4, 0x4A, 0x01, 0x00);
    CHECK(n == 15u && a[2] == 1u && a[5] == 0x44 && memcmp(&a[8], g_uid7, 7) == 0, "NTAG215 found (n %u)", n);
    n = CMD(a, 100u, "InDataExchange READ 4", 0xD4, 0x40, 0x01, 0x30, 0x04);
    CHECK(n == 19u && a[2] == 0x00 && memcmp(&a[3], g_tag.pages[4], 16) == 0, "READ 4 (n %u)", n);
}

static void mf1_session(bool tunnel)
{
    uint8_t a[PN532_BODY_MAX];
    uint16_t n = 0u, st = 0u;
    const char *via = tunnel ? "I2C tunnel" : "UART";
    /* one command either way; a[] gets the answer body (D5 cmd+1 ...) */
#define MF(what, ...) do { \
        if (tunnel) { st = TUN(a, &n, __VA_ARGS__); \
            CHECK(st == RM_ST_PN532_DONE, "%s %s: NFCStatus %04x", via, what, st); } \
        else n = CMD(a, 300u, what, __VA_ARGS__); \
    } while (0)
    MF("field on", 0xD4, 0x32, 0x01, 0x01);
    MF("MaxRetries", 0xD4, 0x32, 0x05, 0xFF, 0x01, 0x02);
    const unsigned c0 = g_mf1_act;
    MF("InList Classic", 0xD4, 0x4A, 0x01, 0x00);
    CHECK(n == 12u && a[1] == 0x4B && a[2] == 1u && a[4] == 0x00 && a[5] == 0x04 && a[6] == 0x08 && a[7] == 4u &&
              memcmp(&a[8], g_muid, 4) == 0, "%s: MIFARE Classic 1K: ATQA 0004 SAK 08 UID (n %u)", via, n);
    CHECK(g_mf1_act > c0 && g_mf1_calls > 0u, "%s: activated through S3's rf_mf1_exec (§5.9 26 / 52)", via);
    MF("auth wrong key", 0xD4, 0x40, 0x01, 0x60, 0x04, 1, 2, 3, 4, 5, 6, 0xC3, 0x5A, 0x10, 0x7E);
    CHECK(n == 3u && a[2] == 0x14, "%s: wrong key -> 0x14 (n %u st %02x)", via, n, n > 2u ? a[2] : 0u);
    MF("InList again", 0xD4, 0x4A, 0x01, 0x00);
    CHECK(n == 12u && a[2] == 1u, "%s: re-activated after the failed auth (n %u)", via, n);
    MF("auth A", 0xD4, 0x40, 0x01, 0x60, 0x04, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xC3, 0x5A, 0x10, 0x7E);
    CHECK(n == 3u && a[2] == 0x00, "%s: AUTH A block 4 default key -> 0x00 (n %u st %02x)", via, n, n > 2u ? a[2] : 0u);
    MF("read 4", 0xD4, 0x40, 0x01, 0x30, 0x04);
    CHECK(n == 19u && a[2] == 0x00 && memcmp(&a[3], g_mcard.blocks[4], 16) == 0, "%s: READ 4 = the card (n %u)", via, n);
    MF("write 5", 0xD4, 0x40, 0x01, 0xA0, 0x05, 0xA5, 0xA4, 0xA7, 0xA6, 0xA1, 0xA0, 0xA3, 0xA2, 0xAD, 0xAC, 0xAF, 0xAE,
       0xA9, 0xA8, 0xAB, 0xAA);
    static const uint8_t w5[16] = { 0xA5, 0xA4, 0xA7, 0xA6, 0xA1, 0xA0, 0xA3, 0xA2, 0xAD, 0xAC, 0xAF, 0xAE, 0xA9, 0xA8,
                                    0xAB, 0xAA };
    CHECK(n == 3u && a[2] == 0x00 && memcmp(g_mcard.blocks[5], w5, 16) == 0, "%s: WRITE 5 -> 0x00, card image changed",
          via);
    MF("read 5", 0xD4, 0x40, 0x01, 0x30, 0x05);
    CHECK(n == 19u && a[2] == 0x00 && memcmp(&a[3], w5, 16) == 0, "%s: READ 5 back", via);
    MF("auth B sector 2", 0xD4, 0x40, 0x01, 0x61, 0x08, 0x1A, 0x98, 0x2C, 0x7E, 0x45, 0x9A, 0xC3, 0x5A, 0x10, 0x7E);
    CHECK(n == 3u && a[2] == 0x00, "%s: nested AUTH B with the set key -> 0x00 (st %02x)", via, n > 2u ? a[2] : 0u);
    MF("read 8", 0xD4, 0x40, 0x01, 0x30, 0x08);
    CHECK(n == 19u && a[2] == 0x00 && memcmp(&a[3], g_mcard.blocks[8], 16) == 0, "%s: READ 8 under key B", via);
#undef MF
}

static void sc_uart_mf1(void)
{
    boot(0u, 1u, true);
    wake_and_sam();
    CHECK(host_link_lock()->t == RF_TRANSPORT_UART && slave_off(), "UART lock, slave off");
    mf1_session(false);
}

static void sc_tunnel_mf1(void)
{
    boot(0u, 0u, true);
    bw16(RM_A_SHORTCUT, RM_SC_PN532KILLER);
    run_ms(3u);
    CHECK(host_link_lock()->t == RF_TRANSPORT_I2C && slave_on(), "the Shortcut write locked I2C");
    mf1_session(true);
}

static void sc_park(void)
{
    boot(0u, 0u, false);
    /* core1 parks for a 300 ms flash op: the I2C IRQ is masked, the park loop calls the service */
    mi2c_blackout(true);
    g_parked = true;
    const unsigned pc0 = g_park_calls;
    uint8_t rd[2] = { 0xEEu, 0xEEu };
    mi2c_q_reg_write(RM_A_TAGADDR, (const uint8_t[]){ 0x00u, 0x30u }, 2u);
    mi2c_q_reg_read(RM_A_TAGADDR, rd, 2u);
    ev_flush();
    host_send(g_wake, sizeof g_wake);
    host_frame(g_sam, sizeof g_sam);
    run_ms(300u);
    CHECK(mi2c_pending() == 0u && rd[0] == 0x00u && rd[1] == 0x30u && g_park_calls > pc0,
          "the park service served the I2C write + read while parked (%u calls)", g_park_calls - pc0);
    CHECK(g_ev_rd == g_ev_n, "no UART answer while parked (§2.2 exception)");
    CHECK(rf_uart_host_stats()->overruns == 0u && host_link_stats()->rx_bytes == 0u,
          "the frame waits in the RX DMA ring, no CPU read");
    CHECK(host_link_stats()->i2c_notes == 0u && rf_i2c_slave_stats()->host_notes == 0u,
          "TagAddr write / read: no I2C proof");
    g_parked = false;
    mi2c_blackout(false);
    const uint32_t tp = g_now;
    const ev_t *e = next_ev(10u);
    CHECK(e != (const ev_t *)0 && e->kind == PN_RX_ACK && e->t - tp <= 2000u, "ACK <= 2 ms after the park");
    e = next_ev(20u);
    CHECK(e != (const ev_t *)0 && e->kind == PN_RX_FRAME && e->n == 2u && e->body[1] == 0x15,
          "SAMConfiguration answered after the park");
    CHECK(host_link_lock()->t == RF_TRANSPORT_UART && slave_off(), "locked to UART, slave off");
}

static void sc_park_tie(void)
{
    boot(0u, 0u, false);
    mi2c_blackout(true);
    g_parked = true;
    mi2c_q_reg_write(RM_A_MODE, (const uint8_t[]){ 0x00u, 0x01u }, 2u);   /* a trigger: committed by the park */
    ev_flush();
    host_send(g_wake, sizeof g_wake);
    host_frame(g_sam, sizeof g_sam);
    run_ms(50u);
    CHECK(mi2c_pending() == 0u && rf_i2c_slave_stats()->host_notes == 1u, "the park service committed the trigger");
    CHECK(host_link_stats()->i2c_notes == 0u && host_link_lock()->st == HL_LISTEN, "nothing decided while parked");
    g_parked = false;
    mi2c_blackout(false);
    run_ms(20u);
    CHECK(host_link_lock()->t == RF_TRANSPORT_I2C && g_locked == RF_TRANSPORT_I2C && slave_on(),
          "same poll: the I2C note is taken first -> locked to I2C, slave on");
    CHECK(g_ev_rd == g_ev_n && host_link_stats()->rx_dropped >= 16u, "the UART frame is not answered (dropped %u)",
          (unsigned)host_link_stats()->rx_dropped);
    run_ms(5u);
    CHECK(br16(RM_A_MODE) == RM_MODE_READER && (br16(RM_A_NFCSTATUS) & RM_ST_BUSY) == 0u, "the Mode write decoded");
}

static void sc_mid_write(void)
{
    boot(0u, 0u, false);
    mi2c_q_start(0x48u, false);
    mi2c_q_byte(0x00u);
    mi2c_q_byte((uint8_t)RM_A_MODE);
    mi2c_q_byte((uint8_t)RM_MODE_READER);
    (void)mi2c_run();
    run_ms(2u);
    CHECK(rf_status_host_pin == 1 && rf_core1_rm()->phase == 3u, "Mode write open: early BUSY pin high");
    wake_and_sam();
    CHECK(host_link_lock()->t == RF_TRANSPORT_UART && slave_off(), "UART locked mid-write, slave off");
    run_ms(3u);
    rf_status_slot_t sl;
    rf_status_get(&sl);
    CHECK(rf_status_host_pin == 0 && sl.busy_early == 0u && rf_core1_rm()->phase == 0u,
          "the open write abandoned: BUSY pin and status bit released (pin %d early %u)", rf_status_host_pin,
          (unsigned)sl.busy_early);
    mi2c_q_byte((uint8_t)(RM_MODE_READER >> 8));
    mi2c_q_stop();
    (void)mi2c_run();
    run_ms(3u);
    CHECK(rf_status_host_pin == 0 && host_link_stats()->i2c_notes == 0u && rm_reg16(rf_core1_rm(), RM_A_MODE) != RM_MODE_READER,
          "the write's tail changes nothing (Mode %04x)", rm_reg16(rf_core1_rm(), RM_A_MODE));
    uint8_t a[PN532_BODY_MAX];
    CHECK(CMD(a, 50u, "GFV", 0xD4, 0x02) == 6u, "UART host served");
}

static void sc_fixed_uart(void)
{
    boot(1u, 0u, false);
    CHECK(g_locked == RF_TRANSPORT_UART && slave_off(), "transport 1: the first poll disabled the real slave");
    const unsigned nack0 = mi2c_stats()->nacked;
    CHECK(bus_w(RM_A_SHORTCUT, (const uint8_t[]){ 0x20u, 0x00u }, 2u) == 0u && mi2c_stats()->nacked == nack0 + 1u,
          "I2C NACKed");
    run_ms(3u);
    CHECK(host_link_stats()->i2c_notes == 0u, "no note");
    wake_and_sam();
}


/* ================================================================ final-review fixes 1/2 (§15.20) */
/* An I2C tunnel InListPassiveTarget (14B, no card) never ends by itself (PN532 power-on MaxRetries 0xFF,
 * pn532_cmd.c): a continuation of RF_SRC_I2C that serves the queue between attempts but holds every later
 * I2C request (rf_dispatch def_needed).
 *   tun_ep    EpWrite 1 meanwhile (flash lane; posted only with no I2C work outstanding): before fix 1 it
 *             stayed at the txq head for ever, so the aborting Mode 0 behind it was never decoded (BUSY
 *             stuck). Now it aborts the tunnel command (no answer), the slot program runs, Mode 0 clears.
 *   tun_set   the same with SettingsCtl 1.
 *   tun_ctrl  the control: no EpWrite, Mode 0 aborts the continuation.
 *   tun_rd    Mode 0x0100 (fix 2): it leaves the tunnel and now aborts the tunnel command, so RFOn and a
 *             REQA exchange run (before: BUSY stuck, the data write dropped as the port stayed lent).
 *   tun_mf1   the same with Mode 0x0300 and an MF1 REQA.
 *   tun_unsup an unsupported Mode leaves the tunnel too: the command is aborted, 0x0040 lands after it. */
static void tun_inlist_14b(void)
{
    boot(0u, 0u, false);
    bw16(RM_A_SHORTCUT, RM_SC_PN532KILLER);
    run_ms(3u);
    status_clear();
    bw(RM_A_DATA, (const uint8_t[]){ 0xD4, 0x4A, 0x01, 0x03, 0x00 }, 5u);   /* InListPassiveTarget 14B */
    run_ms(200u);
    const uint16_t st = br16(RM_A_NFCSTATUS);
    CHECK(st == RM_ST_BUSY, "InList 14B with no card keeps running (NFCStatus %04x)", st);
}
static void tun_flash(uint16_t reg)
{
    tun_inlist_14b();
    const unsigned f0 = g_flash_ops;
    bw8(reg, 1u);
    run_ms(300u);
    uint16_t st;
#ifdef FWTEST_APP
    /* fwtest_app_e2e links the real usb_app.c: no USB host, so the §7.1 start gate (rf_flash_allow.h, "no
     * mount within 2000 ms of the USB stack init") holds every flash-lane post, this one included, before
     * rm_post_ reaches the tunnel abort. The hold is bounded by the gate; once it opens the trigger aborts
     * the tunnel command and runs (§15.20 D-F.1 correction note) */
    st = br16(RM_A_NFCSTATUS);
    CHECK(st == RM_ST_BUSY && g_flash_ops == f0, "%04x = 1 held by the start gate (NFCStatus %04x, flash ops +%u)",
          reg, st, g_flash_ops - f0);
    run_ms(RF_FA_NOHOST_MS);
#endif
    st = br16(RM_A_NFCSTATUS);
    CHECK((st & RM_ST_BUSY) == 0u && g_flash_ops == f0 + 1u && br16(RM_A_RXLEN) == 0u,
          "%04x = 1 aborts the tunnel command and runs (NFCStatus %04x, flash ops +%u)", reg, st, g_flash_ops - f0);
    if (reg == RM_A_EPWRITE) {
        uint8_t ep = 0xEEu;
        br(RM_A_EPWRITE, &ep, 1u);
        CHECK(ep == 0u, "EpWrite 0 after the slot program (%u)", ep);
    }
    bw16(RM_A_MODE, 0x0000u);
    run_ms(3000u);
    st = br16(RM_A_NFCSTATUS);
    CHECK((st & RM_ST_BUSY) == 0u, "BUSY clear 3 s after Mode 0 (%04x)", st);
}
static void sc_tun_ep(void) { tun_flash(RM_A_EPWRITE); }
static void sc_tun_set(void) { tun_flash(RM_A_SETCTL); }
static void sc_tun_ctrl(void)
{
    tun_inlist_14b();
    bw16(RM_A_MODE, 0x0000u);
    run_ms(3000u);
    const uint16_t st = br16(RM_A_NFCSTATUS);
    CHECK((st & RM_ST_BUSY) == 0u, "control (no EpWrite): BUSY clear 3 s after Mode 0 (%04x)", st);
}
static void tun_reader(uint16_t mode)
{
    tun_inlist_14b();
    bw16(RM_A_MODE, mode);                    /* leaves the tunnel (§5.7) */
    run_ms(10u);
    bw16(RM_A_RFCONFIG, 0x0101u);
    bw8(RM_A_RFON, 1u);
    run_ms(3000u);
    const uint16_t st = br16(RM_A_NFCSTATUS);
    CHECK((st & RM_ST_BUSY) == 0u, "Mode %04x + RFOn 1: BUSY clear 3 s later (%04x)", mode, st);
    uint8_t rx[64];
    uint16_t rl = 0u;
    if (mode == RM_MODE_READER) {
        bw8(RM_A_TXLASTBIT, 7u);
        const uint16_t s2 = xchg((const uint8_t[]){ 0x26u }, 1u, rx, &rl, 500u);
        CHECK(s2 == RM_ST_DONE && rl == 2u, "REQA answered (%04x, RxLen %u)", s2, rl);
    } else {
        const uint16_t s2 = xchg((const uint8_t[]){ 0x26u }, 1u, rx, &rl, 500u);
        CHECK((s2 & RM_ST_BUSY) == 0u && s2 != RM_ST_PN532_DONE && rl != 0u,
              "MF1 REQA exchange ran (%04x, RxLen %u)", s2, rl);
    }
}
static void sc_tun_rd(void) { tun_reader(RM_MODE_READER); }
static void sc_tun_mf1(void) { tun_reader(RM_MODE_MF1RD); }
static void sc_tun_unsup(void)
{
    tun_inlist_14b();
    bw16(RM_A_MODE, 0x0999u);                 /* unsupported */
    run_ms(300u);
    const uint16_t st = br16(RM_A_NFCSTATUS);
    CHECK(st == RM_ST_NOTEXEC, "unsupported Mode: the tunnel command is aborted, 0x0040 (%04x)", st);
}

/* ================================================================ main */
typedef struct { const char *name; void (*fn)(void); } sc_t;
static const sc_t g_sc[] = {
    { "i2c_first", sc_i2c_first }, { "uart_first", sc_uart_first }, { "uart_mf1", sc_uart_mf1 },
    { "tunnel_mf1", sc_tunnel_mf1 }, { "park", sc_park }, { "park_tie", sc_park_tie }, { "mid_write", sc_mid_write },
    { "fixed_uart", sc_fixed_uart }, { "tun_ep", sc_tun_ep }, { "tun_set", sc_tun_set }, { "tun_ctrl", sc_tun_ctrl },
    { "tun_rd", sc_tun_rd }, { "tun_mf1", sc_tun_mf1 }, { "tun_unsup", sc_tun_unsup },
};
#ifndef FWTEST_APP   /* fwtest_app_e2e runs these too, with the USB stack linked */

int main(int argc, char **argv)
{
    int fails = 0;
    for (unsigned i = 0; i < sizeof g_sc / sizeof g_sc[0]; i++) {
        if (argc > 1 && strcmp(argv[1], g_sc[i].name) != 0) continue;
        fflush(stdout);
        const pid_t p = fork();
        if (p == 0) {
            g_sc[i].fn();
            printf("  %-10s %d checks, %d failures\n", g_sc[i].name, g_checks, g_fail);
            fflush(stdout);
            _exit(g_fail > 100 ? 100 : g_fail);
        }
        int st = 0;
        (void)waitpid(p, &st, 0);
        if (!WIFEXITED(st)) {
            printf("  %s: crashed (status %d)\n", g_sc[i].name, st);
            fails++;
        } else {
            fails += WEXITSTATUS(st);
        }
    }
    printf("%s: %d failures\n", __FILE__, fails);
    return fails != 0;
}
#endif /* FWTEST_APP */

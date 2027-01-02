// SPDX-License-Identifier: MIT
/* fwtest_dispatch (docs/m3-design.md §12.2; M3-S1b): the REAL core0 dispatcher (src/app/rf_dispatch.c)
 * and core1 host loop (src/app/rf_core1.c) with the real mailbox, status slot, log rings, regmap,
 * NFCStatus mapping, PN532 command layer + glue, sniff ring, settings codec and personality table, against
 * mocks of the RF layer (rf_reader_*, rf_pers_* runtime, field / load off), the LEDs and the slice hooks
 * (rf_app_hooks.h; a fake PN532 backend), plus tests/host/mock/pico/multicore.h (core1 as a pthread) and
 * pico/flash.h (flash_safe_execute calls the callback).
 *
 * Proves:
 *   1. request -> response for every rf_op_t (and an out-of-range op), the published NFCStatus / RxLen;
 *   2. abort by sequence: an aborted request is not executed (rc ABORTED); a stale abort cannot kill a
 *      newer session; a UART abort (ACK) does not kill an I2C XFER; a continuation's abort ends it;
 *   3. exactly one response per request, aborted ones included (every scenario's bookkeeping);
 *   4. continuation steps with the queue served between: other sources' non-RF requests are answered
 *      while InListPassiveTarget retries; another source's RF request ends it with "nothing found";
 *      same-source requests are held and answered after it, in order;
 *   5. the flash lane is served first; flash ops pause / resume or stop a tag session;
 *   6. watchdog liveness on the virtual clock (feed rule of rf_core1.c, WDT 3000 ms): 10 s idle, a tag
 *      session for 10 s, InListPassiveTarget retries 0xFF for 10 s: no reset; a stuck op: reset within
 *      RF_APP_WDT_LIVE_MS + RF_APP_WDT_MS;
 *   7. the boot sequence: STORE_BOOT first, then the settings' boot Mode through the regmap
 *      (TAG_START from the slot), BUSY clear afterwards;
 *   8. a pthread smoke run: core1 launched with multicore_launch_core1, core0 iterating, real clock.
 *   7c. (final-review fix 5, §15.20) core1's idle test rf_core1_may_sleep: true while a trigger is only
 *      held (start gate, wait_flash), false with a tick, a response or an undecoded trigger pending.
 *   9. RF_OP_READER (docs/reader-console.md §1, §3; the fwtest_dispatch_reader build, RF2040_READER_CMD=1, with
 *      tests/host/fake_reader_cmd.c as reader_cmd.c): rejected from a non-CDC source; `reader open` stops a tag
 *      session, a sniff session and another source's PN532 continuation; c0_state READER while open; an RF op
 *      from another source closes the session (reader_cmd_lost) with no field call and the next card command
 *      answers reader-closed without one; the console close (p NULL) reports whether it was open and switches
 *      the field off only then; an aborted step; a flash op re-applies the session's field. Without
 *      RF2040_READER_CMD the op is rejected from CDC too.
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <sched.h>

#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "pico/flash.h"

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
#include "nfcstatus.h"
#include "pn532_cmd.h"
#include "pn532_frame.h"
#include "sniff_rec.h"
#include "regmap.h"
#include "hal/rf_leds.h"
#include "reader_cmd.h"   /* reader_job_t (the module itself: only the fwtest_dispatch_reader build links one) */
#if RF2040_READER_CMD
#include "fake_reader_cmd.h"
#endif

int g_irq_depth, g_irq_errors;   /* hardware/sync.h mock */

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 80) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

/* ---------------------------------------------------------------- clock */
static volatile bool g_real_clock;
static uint32_t g_now = 1000u;   /* virtual µs */
static struct timespec g_t0;

uint32_t time_us_32(void)
{
    if (g_real_clock) {
        struct timespec t;
        clock_gettime(CLOCK_MONOTONIC, &t);
        return (uint32_t)((uint64_t)(t.tv_sec - g_t0.tv_sec) * 1000000u + (uint64_t)t.tv_nsec / 1000u -
                          (uint64_t)g_t0.tv_nsec / 1000u);
    }
    return g_now;
}
uint64_t time_us_64(void) { return time_us_32(); }   /* rf_core1.c's ms clock seed (no wrap in these runs) */
void busy_wait_us_32(uint32_t us) { if (!g_real_clock) g_now += us; }
static bool g_alarm_armed;          /* the TIMER ARMED bit of the default pool's alarm (§1.2 check) */
bool rf_dispatch_host_alarm_armed(void) { return g_alarm_armed; }

/* ---------------------------------------------------------------- watchdog model + core1 harness */
static unsigned g_feeds;
static uint32_t g_last_feed_ms;
static bool g_wd_reset;
static uint32_t g_wd_reset_ms;
static uint32_t g_c1_last;           /* virtual µs of core1's last tick */
static bool g_core1_on;              /* the virtual harness runs core1 steps */
static unsigned g_disp_wfe, g_c1_wfe;
volatile bool rf_core1_host_stop;

static uint32_t g_c1_cur;            /* the time core1's current step runs at (virtual) */
void rf_core1_host_feed(void)
{
    g_feeds++;
    g_last_feed_ms = (g_real_clock ? time_us_32() : g_c1_cur) / 1000u;
}
void rf_core1_host_wfe(void)
{
    g_c1_wfe++;
    if (g_real_clock) sched_yield();
}
static void core1_catchup(void);
/* core0 sleeps (c0_idle = 1, no heartbeat): virtual time passes in 1 ms steps with core1 running, until
 * a request is queued (core1's push wakes core0 with __sev) or 10 s passed: longer than the heartbeat
 * window, so an idle core0 stays fed only through the c0_idle rule */
void rf_dispatch_host_wfe(void)
{
    g_disp_wfe++;
    if (g_real_clock) {
        sched_yield();
        return;
    }
    for (int i = 0; i < 10000; i++) {
        g_now += 1000u;
        core1_catchup();
        if (rf_mb_req_count(RF_LANE_FLASH) != 0u || rf_mb_req_count(RF_LANE_REQ) != 0u) break;
    }
}

static void wd_check(uint32_t now_us)
{
    const uint32_t ms = now_us / 1000u;
    if (!g_wd_reset && (uint32_t)(ms - g_last_feed_ms) > RF_APP_WDT_MS) {
        g_wd_reset = true;
        g_wd_reset_ms = ms;
    }
}

/* core1 runs one tick + step per virtual ms that passed (its alarm fires every RF_APP_TICK_US) */
static void core1_catchup(void)
{
    if (!g_core1_on) return;
    while ((uint32_t)(g_now - g_c1_last) >= RF_APP_TICK_US) {
        g_c1_last += RF_APP_TICK_US;
        g_c1_cur = g_c1_last;
        rf_core1_tick();
        (void)rf_core1_step(g_c1_last);
        wd_check(g_c1_last);
    }
}

/* one core0 iteration; 1 ms passes if it consumed no time */
static void h_step(void)
{
    const uint32_t t0 = g_now;
    (void)rf_dispatch_iter();
    if (g_now == t0) g_now += 1000u;
    core1_catchup();
}
static void h_run_ms(uint32_t ms)
{
    const uint32_t end = g_now + ms * 1000u;
    while ((int32_t)(g_now - end) < 0) h_step();
}

/* ---------------------------------------------------------------- RF layer mocks */
static unsigned g_field_calls, g_field_off_calls, g_load_off_calls, g_xfer_calls;
static rf_rd_proto_t g_field_proto;
static bool g_field_on, g_field_timeout;
static bool g_xfer_stuck;
static uint32_t g_xfer_stuck_ms;
static rf_status_t g_xfer_st = RF_OK;

static bool g_defer_probes, g_field_deferred;
void rf_reader_defer_probes(bool defer) { g_defer_probes = defer; }
void rf_reader_set_cancel(bool (*cancel)(void)) { (void)cancel; }
rf_status_t rf_reader_field(rf_rd_proto_t p, bool on)
{
    g_field_deferred = g_defer_probes;
    g_field_calls++;
    if (on && p != RF_RD_14A && p != RF_RD_14B && p != RF_RD_FELICA212 && p != RF_RD_15693_ASK100 &&
        p != RF_RD_15693_ASK10) {
        return RF_PARAM;
    }
    g_field_proto = p;
    if (on && g_field_timeout) {
        g_field_on = false;
        return RF_TIMEOUT;
    }
    g_field_on = on;
    return RF_OK;
}

rf_status_t rf_reader_xfer(const rf_xfer_job_t *j, rf_xfer_out_t *o)
{
    g_xfer_calls++;
    if (g_xfer_stuck) {
        /* a stuck op: core0 never comes back; core1 keeps running, the watchdog must bite */
        const uint32_t start = g_now;
        while (!g_wd_reset && (uint32_t)(g_now - start) < 20000000u) {
            g_now += 1000u;
            core1_catchup();
        }
        g_xfer_stuck_ms = (g_now - start) / 1000u;
        g_xfer_stuck = false;
    }
    g_now += 2000u;
    memset(o, 0, sizeof *o);
    o->st = g_xfer_st;
    if (g_xfer_st == RF_OK && j->rx != (uint8_t *)0 && j->rx_max >= 2u) {
        j->rx[0] = 0x44u;
        j->rx[1] = 0x00u;
        o->rx_len = 2u;
    }
    return o->st;
}

void rf_field_off(void) { g_field_off_calls++; g_field_on = false; }
void rf_load_off(void) { g_load_off_calls++; }

/* personality runtime (rf_pers.c is firmware; rf_pers_lookup.c is real) */
static unsigned g_pers_start, g_pers_run, g_pers_stop, g_pers_resume, g_pers_export;
static rf_pers_kind_t g_pers_kind;
static bool g_pers_running;
static rf_status_t g_pers_start_rc = RF_OK;
static uint8_t g_pers_img0;

rf_status_t rf_pers_start(const rf_pers_desc_t *d, const uint8_t *img, uint32_t len)
{
    g_pers_start++;
    if (d == (const rf_pers_desc_t *)0 || img == (const uint8_t *)0 || len != 4096u) return RF_PARAM;
    if (g_pers_start_rc != RF_OK) return g_pers_start_rc;
    g_pers_kind = d->kind;
    g_pers_img0 = img[0];
    g_pers_running = d->kind != RF_PERS_NONE;
    return RF_OK;
}
rf_status_t rf_pers_run(uint32_t chunk_us, rf_pers_stats_t *acc)
{
    if (!g_pers_running) return RF_PARAM;
    g_pers_run++;
    g_now += chunk_us;
    if (acc != (rf_pers_stats_t *)0) {
        acc->chunks++;
        acc->frames += 3u;
    }
    return RF_OK;
}
void rf_pers_stop(void) { g_pers_stop++; g_pers_running = false; }
rf_status_t rf_pers_resume(void)
{
    g_pers_resume++;
    if (g_pers_kind == RF_PERS_NONE) return RF_PARAM;
    g_pers_running = true;
    return RF_OK;
}
uint32_t rf_pers_export(uint8_t *img, uint32_t max)
{
    g_pers_export++;
    if (img != (uint8_t *)0 && max > 0u) img[0] = 0xE5u;
    return max;
}
rf_pers_kind_t rf_pers_loaded(void) { return g_pers_kind; }
bool rf_pers_running(void) { return g_pers_running; }
static bool (*g_cal_cancel)(void);
void rf_pers_set_cal_cancel(bool (*cancel)(void)) { g_cal_cancel = cancel; }

/* LEDs (core1) */
static unsigned g_led_steps, g_led_start;
static uint8_t g_led_level, g_led_boot_level;
void rf_leds_brightness(uint8_t level) { g_led_level = level; }
void rf_leds_set_speed(uint8_t percent) { (void)percent; }
void rf_leds_effect(rf_led_effect_t effect, uint8_t r, uint8_t g, uint8_t b)
{
    (void)effect; (void)r; (void)g; (void)b;
}
void rf_leds_selftest_start(void) { g_led_start++; g_led_boot_level = g_led_level; }
bool rf_leds_step(uint32_t now_us) { (void)now_us; g_led_steps++; return false; }

/* ---------------------------------------------------------------- slice hooks */
static unsigned g_flash_ops;
static uint8_t g_flash_log[64];
static int32_t g_flash_rc = (int32_t)RF_RC_OK;
static uint16_t g_flash_st;
static bool g_flash_parked_seen;
static bool g_slot_ok = true;
static int32_t g_mf1_rc = (int32_t)RF_RC_REJECTED;
static bool g_pn_be_on = true;
static int32_t g_sniff_start_rc = (int32_t)RF_RC_REJECTED;
static bool g_sniff_active;
static unsigned g_sniff_steps, g_sniff_stops;
static unsigned g_host_rsp_n;
static rf_rsp_t g_host_rsp[256];
static unsigned g_log_bytes;
static rf_settings_t g_flash_settings;
static bool g_flash_settings_ok;

static void flash_cb(void *p)
{
    const rf_req_t *rq = (const rf_req_t *)p;
    g_flash_parked_seen = mock_flash_parked;
    if (g_flash_ops < sizeof g_flash_log) g_flash_log[g_flash_ops] = rq->op;
    g_flash_ops++;
    g_now += 3000u;
}
int32_t rf_hook_flash_op(const rf_req_t *rq, uint16_t *nfc_status)
{
    *nfc_status = 0u;
    if (g_flash_rc == (int32_t)RF_RC_REJECTED) return g_flash_rc;
    (void)flash_safe_execute(flash_cb, (void *)rq, 10u);   /* the M3-S2 path: core1 parked meanwhile */
    *nfc_status = g_flash_st;
    return g_flash_rc;
}
static bool g_slot_torn;             /* M3-S2: the slot read reports RF_SLOT_TORN */
bool rf_hook_slot_read(uint32_t tag_addr, uint8_t *dst, uint32_t len, bool *torn)
{
    *torn = false;
    if (!g_slot_ok || dst == (uint8_t *)0 || (tag_addr & 0xFFFu) != 0u) return false;
    memset(dst, (int)(0xA0u + (tag_addr >> 12)), len);
    *torn = g_slot_torn;
    return true;
}
static bool g_flash_gate = true;   /* final-review fix 5 test: the start gate closed */
bool rf_hook_flash_allowed(uint32_t now_ms) { (void)now_ms; return g_flash_gate; }
bool rf_hook_file_read(const rf_pers_desc_t *d, uint32_t tag_addr, uint8_t *dst, uint32_t len)
{
    (void)d; (void)tag_addr; (void)dst; (void)len;
    return false;
}
int32_t rf_hook_mf1_exec(rf_mf1_job_t *j, uint16_t *nfc_status, uint16_t *rx_len)
{
    (void)j;
    *nfc_status = g_mf1_rc == (int32_t)RF_RC_OK ? (uint16_t)(RM_ST_DONE | RM_ST_AUTHOK) : 0u;
    *rx_len = g_mf1_rc == (int32_t)RF_RC_OK ? 16u : 0u;
    return g_mf1_rc;
}

/* fake PN532 backend (core0): no card unless g_card; abort / beat as rf_pn532_be will do (S4) */
static bool g_card;
static unsigned g_activate, g_be_beats;
static rf_status_t be_field(void *c, rf_rd_proto_t p, bool on) { (void)c; return rf_reader_field(p, on); }
static rf_status_t be_xfer(void *c, const rf_xfer_job_t *j, rf_xfer_out_t *o) { (void)c; return rf_reader_xfer(j, o); }
static rf_status_t be_act(void *c, bool wupa, uint8_t *uid, uint8_t *uid_len, uint8_t atqa[2], uint8_t *sak,
                          uint8_t *ats, uint8_t *ats_len)
{
    (void)c; (void)wupa; (void)ats;
    g_activate++;
    g_now += 3000u;                  /* one activation attempt ~ 3 ms */
    if (!g_card) return RF_NORESP;
    static const uint8_t u[4] = { 0x01, 0x02, 0x03, 0x04 };
    memcpy(uid, u, 4);
    *uid_len = 4u;
    atqa[0] = 0x04u;
    atqa[1] = 0x00u;
    *sak = 0x08u;
    *ats_len = 0u;
    return RF_OK;
}
static rf_status_t be_mf1(void *c, const uint8_t *in, uint16_t n, uint8_t *out, uint16_t *out_n)
{
    (void)c; (void)in; (void)n; (void)out; *out_n = 0u;
    return RF_NORESP;
}
static rf_status_t be_fpoll(void *c, uint16_t sc, uint8_t rc, uint8_t tsn, uint8_t *out, uint16_t *out_n)
{
    (void)c; (void)sc; (void)rc; (void)tsn; (void)out; *out_n = 0u;
    return RF_NORESP;
}
static rf_status_t be_reqb(void *c, uint8_t afi, uint8_t *atqb, uint16_t *n)
{
    (void)c; (void)afi; (void)atqb; *n = 0u;
    return RF_NORESP;
}
static bool be_abort(void *c) { (void)c; return rf_dispatch_cur_aborted(); }
static void be_beat(void *c) { (void)c; g_be_beats++; rf_dispatch_beat(); }
static const pn532_be_t g_be = { be_field, be_xfer, be_act, be_mf1, be_fpoll, be_reqb, be_abort, be_beat };

const void *rf_hook_pn532_be(void **ctx)
{
    *ctx = (void *)0;
    return g_pn_be_on ? (const void *)&g_be : (const void *)0;
}
int32_t rf_hook_sniff_start(const rf_req_t *rq)
{
    (void)rq;
    if (g_sniff_start_rc == (int32_t)RF_RC_OK) g_sniff_active = true;
    return g_sniff_start_rc;
}
void rf_hook_sniff_stop(void) { g_sniff_stops++; g_sniff_active = false; }
bool rf_hook_sniff_active(void) { return g_sniff_active; }
void rf_hook_sniff_step(uint32_t chunk_us) { g_sniff_steps++; g_now += chunk_us; }
/* M3-S7c /stats: core0's snapshot into the lent buffer (rf_stats_c0.c in the app); 0 = too small */
static unsigned g_stats_calls;
uint32_t rf_hook_stats_c0(void *dst, uint32_t max)
{
    g_stats_calls++;
    if (dst == (void *)0 || max < 8u) return 0u;
    for (uint32_t i = 0; i < 8u; i++) ((uint8_t *)dst)[i] = (uint8_t)(0x50u + i);
    return 8u;
}

void rf_hook_core1_park_init(void) { (void)flash_safe_execute_core_init(); }
bool rf_hook_settings_read(void *out)
{
    if (!g_flash_settings_ok) return false;
    memcpy(out, &g_flash_settings, sizeof g_flash_settings);
    return true;
}
void rf_hook_i2c_init(void *rm) { (void)rm; }
void rf_hook_i2c_poll(void) {}
void rf_hook_host_init(const void *settings) { (void)settings; }
void rf_hook_host_poll(uint32_t now_us) { (void)now_us; }
bool rf_hook_host_rsp(const rf_rsp_t *rs)
{
    if (g_host_rsp_n < 256u) g_host_rsp[g_host_rsp_n] = *rs;
    g_host_rsp_n++;
    return true;
}
/* M3-S5: rf_core1 routes RF_SRC_BOOT responses other than its STORE_BOOT here (usb_msc's flushes in the
 * app); recorded with the host ones */
bool rf_hook_cdc_rsp(const rf_rsp_t *rs) { return rf_hook_host_rsp(rs); }
uint32_t rf_hook_log_sink(const uint8_t *b, uint32_t n) { (void)b; g_log_bytes += n; return n; }
bool rf_hook_log_sink_on(void) { return true; }
void rf_hook_usb_init(void) {}
void rf_hook_usb_task(void) {}

/* ---------------------------------------------------------------- bookkeeping (one response each) */
#define BK_MAX 512u
typedef struct { uint8_t src, op; uint16_t seq; uint8_t got; rf_rsp_t rs; } bk_t;
static bk_t g_bk[BK_MAX];
static unsigned g_bk_n, g_order_n;
static uint16_t g_order[BK_MAX];    /* response order: index into g_bk */

static void reset_all(void)
{
    g_real_clock = false;
    g_core1_on = false;
    g_alarm_armed = false;
    rf_mb_init();
    rf_status_init(-1);
    rf_log_reset();
    rf_dispatch_init();
    g_bk_n = g_order_n = 0u;
    g_field_calls = g_field_off_calls = g_load_off_calls = g_xfer_calls = 0u;
    g_field_on = false;
    g_field_timeout = false;
    g_xfer_stuck = false;
    g_xfer_st = RF_OK;
    g_pers_start = g_pers_run = g_pers_stop = g_pers_resume = g_pers_export = 0u;
    g_pers_kind = RF_PERS_NONE;
    g_pers_running = false;
    g_pers_start_rc = RF_OK;
    g_flash_ops = 0u;
    g_flash_rc = (int32_t)RF_RC_OK;
    g_flash_st = 0u;
    g_slot_ok = true;
    g_slot_torn = false;
    g_mf1_rc = (int32_t)RF_RC_REJECTED;
    g_pn_be_on = true;
    g_sniff_start_rc = (int32_t)RF_RC_REJECTED;
    g_sniff_active = false;
    g_sniff_steps = g_sniff_stops = 0u;
    g_card = false;
    g_activate = 0u;
    g_host_rsp_n = 0u;
    g_feeds = 0u;
    g_wd_reset = false;
    g_last_feed_ms = g_now / 1000u;
    g_c1_last = g_now;
    rf_dispatch_sniff_ring_set(false);
}

/* push as core1 would (I2C: BUSY posted before the push) */
static uint16_t push(rf_src_t src, uint8_t op, uint32_t a0, uint32_t a1, uint32_t a2, void *p)
{
    rf_req_t rq = { op, (uint8_t)src, rf_mb_next_seq(src), { a0, a1, a2 }, p };
    if (src == RF_SRC_I2C) (void)rf_status_busy_post(rq.seq, 0u);
    const rf_lane_t l = op < RF_OP_N ? rf_mb_lane_for_op(op) : RF_LANE_REQ;
    const bool ok = rf_mb_req_push(l, &rq);
    CHECK(ok, "push op %u src %u", op, (unsigned)src);
    if (ok && g_bk_n < BK_MAX) {
        g_bk[g_bk_n].src = (uint8_t)src;
        g_bk[g_bk_n].op = op;
        g_bk[g_bk_n].seq = rq.seq;
        g_bk[g_bk_n].got = 0u;
        g_bk_n++;
    }
    return rq.seq;
}

static bk_t *bk_find(uint8_t src, uint16_t seq)
{
    for (unsigned i = 0; i < g_bk_n; i++) {
        if (g_bk[i].src == src && g_bk[i].seq == seq) return &g_bk[i];
    }
    return (bk_t *)0;
}

/* core1's pop (direct tests: the test is core1) */
static unsigned pop_all(void)
{
    rf_rsp_t rs;
    unsigned n = 0u;
    while (rf_mb_rsp_pop(&rs)) {
        n++;
        bk_t *b = bk_find(rs.src, rs.seq);
        CHECK(b != (bk_t *)0, "response for an unknown request src %u seq %u", rs.src, rs.seq);
        if (b == (bk_t *)0) continue;
        CHECK(b->got == 0u, "second response for src %u seq %u op %u", rs.src, rs.seq, rs.op);
        CHECK(rs.op == b->op, "response op %u for request op %u", rs.op, b->op);
        b->got++;
        b->rs = rs;
        if (g_order_n < BK_MAX) g_order[g_order_n++] = (uint16_t)(b - g_bk);
    }
    return n;
}

/* iterate until no work is left (or n iterations); responses popped after each iteration */
static void drain(unsigned max_iter)
{
    for (unsigned i = 0; i < max_iter; i++) {
        const bool w = rf_dispatch_iter();
        pop_all();
        if (!w) break;
    }
}

static const rf_rsp_t *rsp_of(uint8_t src, uint16_t seq)
{
    bk_t *b = bk_find(src, seq);
    return b != (bk_t *)0 && b->got ? &b->rs : (const rf_rsp_t *)0;
}

static void check_all_answered(const char *what)
{
    unsigned missing = 0u;
    for (unsigned i = 0; i < g_bk_n; i++) {
        if (g_bk[i].got != 1u) missing++;
    }
    CHECK(missing == 0u, "%s: %u of %u requests without exactly one response", what, missing, g_bk_n);
}

static rf_status_slot_t slot(void)
{
    rf_status_slot_t s;
    rf_status_get(&s);
    return s;
}

/* ---------------------------------------------------------------- PN532 jobs */
static pn532_t g_pn_uart, g_pn_cdc;
static uint8_t g_pn_in_list[4] = { 0xD4, 0x4A, 0x01, 0x00 };   /* InListPassiveTarget 1 x 106A */
static uint8_t g_pn_out_u[PN532_BODY_MAX], g_pn_out_c[PN532_BODY_MAX];
static rf_pn532_job_t g_job_u, g_job_c;

static void jobs_init(void)
{
    pn532_init(&g_pn_uart);
    pn532_init(&g_pn_cdc);
    g_job_u = (rf_pn532_job_t){ (struct pn532 *)&g_pn_uart, g_pn_in_list, 4u, g_pn_out_u, PN532_BODY_MAX, 0u };
    g_job_c = (rf_pn532_job_t){ (struct pn532 *)&g_pn_cdc, g_pn_in_list, 4u, g_pn_out_c, PN532_BODY_MAX, 0u };
}

/* ---------------------------------------------------------------- 1. every op */
static uint8_t g_staging[4096];
static uint8_t g_rx[64];

static void test_every_op(void)
{
    reset_all();
    jobs_init();
    uint16_t s;
    const rf_rsp_t *r;

    /* NOP: a[0] / a[1] published on I2C */
    s = push(RF_SRC_I2C, RF_OP_NOP, 0x0201u, 7u, 0u, 0);
    drain(8);
    r = rsp_of(RF_SRC_I2C, s);
    CHECK(r && r->rc == RF_RC_OK, "NOP rc");
    CHECK(slot().nfc_status == 0x0201u && slot().rx_len == 7u, "NOP publish %04x/%u", slot().nfc_status,
          slot().rx_len);
    CHECK((slot().nfc_status & RM_ST_BUSY) == 0u, "BUSY clear after the NOP");

    /* FIELD on 14A / bad proto (RF_PARAM -> 0x4040) / off */
    s = push(RF_SRC_I2C, RF_OP_FIELD, 1u, RF_RD_14A, 0u, 0);
    drain(8);
    CHECK(g_field_on && g_field_proto == RF_RD_14A && slot().c0_state == RF_C0_HOST_READER,
          "FIELD on holds reader mode between requests");
    CHECK(rsp_of(RF_SRC_I2C, s) && rsp_of(RF_SRC_I2C, s)->rc == RF_RC_OK, "FIELD rc");
    s = push(RF_SRC_I2C, RF_OP_FIELD, 1u, 0x33u, 0u, 0);
    drain(8);
    CHECK(slot().nfc_status == RM_ST_PARAM, "FIELD bad proto -> 0x4040, got %04x", slot().nfc_status);
    g_field_timeout = true;
    s = push(RF_SRC_I2C, RF_OP_FIELD, 1u, RF_RD_14A, 0u, 0);
    drain(8);
    CHECK(!g_field_on && rsp_of(RF_SRC_I2C, s) && slot().nfc_status == RM_ST_TIMEOUT,
          "FIELD idle check timed out -> 0x4000, got %04x", slot().nfc_status);
    g_field_timeout = false;
    s = push(RF_SRC_I2C, RF_OP_FIELD, 0u, RF_RD_14A, 0u, 0);
    drain(8);
    CHECK(!g_field_on && slot().c0_state == RF_C0_IDLE, "FIELD off");

    /* XFER: REQA-like 1-byte job, answer 44 00 */
    static uint8_t tx[1] = { 0x26 };
    rf_xfer_job_t xj = { RF_RD_14A, 0u, 7u, 0u, 0u, 0u, 1u, sizeof g_rx, 0u, tx, g_rx };
    const unsigned xc = g_xfer_calls;
    s = push(RF_SRC_I2C, RF_OP_XFER, 0u, 0u, 0u, &xj);
    drain(8);
    r = rsp_of(RF_SRC_I2C, s);
    CHECK(g_xfer_calls == xc + 1u, "XFER executed once");
    CHECK(r && r->rc == RF_RC_OK && r->rx_len == 2u, "XFER rsp rx_len %u", r ? r->rx_len : 0u);
    CHECK(slot().rx_len == 2u && (slot().nfc_status & RM_ST_DONE) != 0u, "XFER publish %04x/%u",
          slot().nfc_status, slot().rx_len);
    CHECK(slot().activity != 0u, "XFER counts activity");
    s = push(RF_SRC_I2C, RF_OP_XFER, 0u, 0u, 0u, 0);   /* no job: rejected */
    drain(8);
    CHECK(rsp_of(RF_SRC_I2C, s) && rsp_of(RF_SRC_I2C, s)->rc == RF_RC_REJECTED, "XFER without job");

    /* MF1: S1 default rejected (0x0040); a built rf_mf1_exec publishes its status */
    static uint8_t mf_in[2] = { 0x60, 0x00 }, mf_out[16];
    rf_mf1_job_t mj = { mf_in, 2u, mf_out, sizeof mf_out };
    s = push(RF_SRC_I2C, RF_OP_MF1, 0u, 0u, 0u, &mj);
    drain(8);
    CHECK(rsp_of(RF_SRC_I2C, s) && rsp_of(RF_SRC_I2C, s)->rc == RF_RC_REJECTED, "MF1 S1 rejected");
    CHECK(slot().nfc_status == RM_ST_NOTEXEC && slot().rx_len == 0u, "MF1 rejected -> 0x0040");
    g_mf1_rc = (int32_t)RF_RC_OK;
    s = push(RF_SRC_I2C, RF_OP_MF1, 0u, 0u, 0u, &mj);
    drain(8);
    CHECK(slot().nfc_status == (RM_ST_DONE | RM_ST_AUTHOK) && slot().rx_len == 16u, "MF1 hook status");

    /* PN532 with a card: one attempt, answer D5 4B 01 01 ... */
    g_card = true;
    s = push(RF_SRC_UART, RF_OP_PN532, 0u, 0u, 0u, &g_job_u);
    drain(8);
    r = rsp_of(RF_SRC_UART, s);
    CHECK(r && r->rc > 3 && r->rx_len == (uint16_t)r->rc, "PN532 answer rc %d", r ? (int)r->rc : -99);
    CHECK(g_pn_out_u[0] == 0xD5 && g_pn_out_u[1] == 0x4B && g_pn_out_u[2] == 1u, "InList found the card");
    g_pn_be_on = false;
    s = push(RF_SRC_UART, RF_OP_PN532, 0u, 0u, 0u, &g_job_u);
    drain(8);
    CHECK(rsp_of(RF_SRC_UART, s) && rsp_of(RF_SRC_UART, s)->rc == RF_RC_REJECTED, "PN532 without backend");
    g_pn_be_on = true;

    /* TAG_START NTAG215 slot 1 (TagAddr 0x1000): image from the slot, session runs in chunks */
    s = push(RF_SRC_I2C, RF_OP_TAG_START, 0x0202u, 0u, 0x1000u, g_staging);
    drain(1);
    r = rsp_of(RF_SRC_I2C, s);
    CHECK(r && r->rc == RF_RC_OK, "TAG_START rc");
    CHECK(g_pers_start == 1u && g_pers_kind == RF_PERS_NTAG && g_pers_img0 == 0xA1u, "TAG_START image");
    CHECK(slot().c0_state == RF_C0_TAG && slot().pers == RF_PERS_NTAG, "c0 state TAG");
    const unsigned runs = g_pers_run;
    for (int i = 0; i < 5; i++) (void)rf_dispatch_iter();
    CHECK(g_pers_run == runs + 5u, "5 chunks ran (%u)", g_pers_run - runs);
    const rf_pers_stats_t *tag = rf_dispatch_tag_stats();
    CHECK(tag->chunks == 5u && tag->frames == 15u, "tag session counters");
    /* TAG_STOP */
    s = push(RF_SRC_I2C, RF_OP_TAG_STOP, 0u, 0u, 0u, 0);
    drain(4);
    CHECK(!g_pers_running && rsp_of(RF_SRC_I2C, s) && slot().c0_state == RF_C0_IDLE, "TAG_STOP");
    CHECK(tag->chunks == 5u && tag->frames == 15u, "stop retains the tag counters");
    /* TAG_START refusals: unsupported Mode / unreadable slot / personality refuses: 0x0040, rc OK */
    s = push(RF_SRC_I2C, RF_OP_TAG_START, 0x0299u, 0u, 0u, g_staging);
    drain(4);
    CHECK(slot().nfc_status == RM_ST_NOTEXEC && rsp_of(RF_SRC_I2C, s)->rc == RF_RC_OK, "TAG_START bad mode");
    s = push(RF_SRC_I2C, RF_OP_TAG_START, 0x0202u, 0u, 0x1234u, g_staging);
    drain(4);
    CHECK(slot().nfc_status == RM_ST_NOTEXEC, "TAG_START bad TagAddr");
    g_pers_start_rc = RF_PARAM;
    s = push(RF_SRC_I2C, RF_OP_TAG_START, 0x0202u, 0u, 0u, g_staging);
    drain(4);
    CHECK(slot().nfc_status == RM_ST_NOTEXEC && !g_pers_running, "TAG_START engine refuses");
    CHECK(tag->chunks == 5u && tag->frames == 15u, "failed start retains the tag counters");
    g_pers_start_rc = RF_OK;
    /* M3-S2 §4.3: a TORN slot (commit record mismatch) -> 0x0040, no session */
    g_slot_torn = true;
    const unsigned ps0 = g_pers_start;
    s = push(RF_SRC_I2C, RF_OP_TAG_START, 0x0202u, 0u, 0x3000u, g_staging);
    drain(4);
    CHECK(slot().nfc_status == RM_ST_NOTEXEC && g_pers_start == ps0 && !g_pers_running &&
          rsp_of(RF_SRC_I2C, s) && rsp_of(RF_SRC_I2C, s)->rc == RF_RC_OK, "TAG_START torn slot -> 0x0040, not started");
    g_slot_torn = false;

    /* RESET: session stop + field off + load off */
    (void)push(RF_SRC_I2C, RF_OP_TAG_START, 0x0202u, 0u, 0u, g_staging);
    drain(1);
    const unsigned fo = g_field_off_calls;
    s = push(RF_SRC_I2C, RF_OP_RESET, 0u, 0u, 0u, 0);
    drain(4);
    CHECK(!g_pers_running && g_field_off_calls == fo + 1u && rsp_of(RF_SRC_I2C, s), "RESET");

    /* SLOT_LOAD */
    memset(g_staging, 0, sizeof g_staging);
    s = push(RF_SRC_I2C, RF_OP_SLOT_LOAD, 0x2000u, 0x0002u, 0u, g_staging);
    drain(4);
    CHECK(rsp_of(RF_SRC_I2C, s) && rsp_of(RF_SRC_I2C, s)->rc == RF_RC_OK && g_staging[0] == 0xA2u, "SLOT_LOAD");
    s = push(RF_SRC_I2C, RF_OP_SLOT_LOAD, 0x0010u, 0x0002u, 0u, g_staging);
    drain(4);
    CHECK(slot().nfc_status == RM_ST_NOTEXEC, "SLOT_LOAD misaligned");
    /* M3-S2 §5.8: EpWrite 2 of a TORN slot still loads, but NFCStatus 0x0040 */
    rf_status_clear();
    memset(g_staging, 0, sizeof g_staging);
    g_slot_torn = true;
    s = push(RF_SRC_I2C, RF_OP_SLOT_LOAD, 0x4000u, 0x0002u, 0u, g_staging);
    drain(4);
    CHECK(rsp_of(RF_SRC_I2C, s) && g_staging[0] == 0xA4u && slot().nfc_status == RM_ST_NOTEXEC,
          "SLOT_LOAD torn: data %02x, status %04x", g_staging[0], slot().nfc_status);
    g_slot_torn = false;
    s = push(RF_SRC_I2C, RF_OP_SLOT_LOAD, 0u, 0x0403u, 0u, g_staging);   /* FILE: S5 hook not built */
    drain(4);
    CHECK(slot().nfc_status == RM_ST_NOTEXEC, "SLOT_LOAD FILE (S5)");

    /* the six flash ops: through the hook (core1 parked during the callback) */
    static const uint8_t fops[6] = { RF_OP_SLOT_PROGRAM, RF_OP_FILE_PROGRAM, RF_OP_FAT_FLUSH,
                                     RF_OP_FAT_FORMAT, RF_OP_SETTINGS_SAVE, RF_OP_STORE_BOOT };
    for (unsigned i = 0; i < 6u; i++) {
        const unsigned n0 = g_flash_ops;
        const rf_src_t src = fops[i] == RF_OP_STORE_BOOT ? RF_SRC_BOOT : RF_SRC_I2C;
        g_flash_st = src == RF_SRC_I2C ? RM_ST_WRITEOK : 0u;
        s = push(src, fops[i], 0u, 0u, 0u, g_staging);
        drain(4);
        r = rsp_of((uint8_t)src, s);
        CHECK(g_flash_ops == n0 + 1u && g_flash_log[n0] == fops[i] && g_flash_parked_seen, "flash op %u ran", fops[i]);
        CHECK(r && r->rc == RF_RC_OK, "flash op %u rc", fops[i]);
        if (src == RF_SRC_I2C) CHECK(slot().nfc_status == RM_ST_WRITEOK, "flash op %u publish", fops[i]);
    }
    g_flash_rc = (int32_t)RF_RC_REJECTED;   /* S1 default: not built */
    s = push(RF_SRC_I2C, RF_OP_SETTINGS_SAVE, 0u, 0u, 0u, 0);
    drain(4);
    CHECK(rsp_of(RF_SRC_I2C, s)->rc == RF_RC_REJECTED && slot().nfc_status == RM_ST_NOTEXEC, "flash op rejected");
    g_flash_rc = (int32_t)RF_RC_OK;
    g_flash_st = 0u;

    /* sniff: S1 default rejected; a built sniffer runs chunks; FETCH reads the ring */
    s = push(RF_SRC_I2C, RF_OP_SNIFF_START, 5u, 0u, 0u, 0);
    drain(4);
    CHECK(rsp_of(RF_SRC_I2C, s)->rc == RF_RC_REJECTED, "SNIFF_START S1 rejected");
    g_sniff_start_rc = (int32_t)RF_RC_OK;
    s = push(RF_SRC_I2C, RF_OP_SNIFF_START, 5u, 0u, 0u, 0);
    drain(1);
    for (int i = 0; i < 4; i++) (void)rf_dispatch_iter();
    CHECK(g_sniff_steps == 4u && slot().c0_state == RF_C0_SNIFF, "sniff chunks %u", g_sniff_steps);
    s = push(RF_SRC_I2C, RF_OP_SNIFF_FETCH, sizeof g_rx, 0u, 0u, g_rx);
    drain(1);
    CHECK(rsp_of(RF_SRC_I2C, s)->rc == RF_RC_REJECTED, "SNIFF_FETCH without ring");
    static uint8_t ringbuf[256];
    CHECK(rf_sniff_ring_init(rf_dispatch_sniff_ring(), ringbuf, sizeof ringbuf), "ring init");
    rf_dispatch_sniff_ring_set(true);
    const uint8_t d2[2] = { 0x93, 0x20 };
    rf_sniff_rec_t h = { 1234u, 0u, 1u, 16u };
    const uint32_t put = rf_sniff_rec_put(rf_dispatch_sniff_ring(), &h, d2, 0);
    s = push(RF_SRC_I2C, RF_OP_SNIFF_FETCH, sizeof g_rx, 0u, 0u, g_rx);
    drain(1);
    r = rsp_of(RF_SRC_I2C, s);
    CHECK(r && put > 0u && r->rx_len == put && (uint32_t)r->rc == put, "SNIFF_FETCH %u bytes", r ? r->rx_len : 0u);
    CHECK(slot().nfc_status == RM_ST_DONE && slot().rx_len == put, "SNIFF_FETCH publish");
    /* M3-S7c STATS: answered from the hook while the sniff session runs on (not an RF op: no stop) */
    {
        uint8_t sb[16];
        memset(sb, 0xEE, sizeof sb);
        const unsigned stops0 = g_sniff_stops, calls0 = g_stats_calls;
        s = push(RF_SRC_CDC, RF_OP_STATS, sizeof sb, 0u, 0u, sb);
        drain(1);
        r = rsp_of(RF_SRC_CDC, s);
        CHECK(r && r->rc == 8 && r->rx_len == 8u && sb[0] == 0x50u && sb[7] == 0x57u && sb[8] == 0xEEu &&
                  g_stats_calls == calls0 + 1u, "STATS: the hook's 8 bytes (rc %d)", r ? (int)r->rc : -99);
        CHECK(g_sniff_stops == stops0 && g_sniff_active && slot().c0_state == RF_C0_SNIFF,
              "STATS does not stop the sniff session");
        s = push(RF_SRC_CDC, RF_OP_STATS, 4u, 0u, 0u, sb);
        drain(1);
        r = rsp_of(RF_SRC_CDC, s);
        CHECK(r && r->rc == RF_RC_REJECTED && r->rx_len == 0u, "STATS: a buffer too small -> rejected");
    }
    s = push(RF_SRC_I2C, RF_OP_SNIFF_STOP, 7u, 0u, 0u, 0);
    drain(4);
    CHECK(!g_sniff_active && rsp_of(RF_SRC_I2C, s) && slot().c0_state == RF_C0_IDLE, "SNIFF_STOP");

    /* out-of-range ops: rejected, still answered */
    s = push(RF_SRC_UART, RF_OP_NONE, 0u, 0u, 0u, 0);
    drain(4);
    CHECK(rsp_of(RF_SRC_UART, s)->rc == RF_RC_REJECTED, "op NONE rejected");
    s = push(RF_SRC_UART, (uint8_t)RF_OP_N, 0u, 0u, 0u, 0);
    drain(4);
    CHECK(rsp_of(RF_SRC_UART, s)->rc == RF_RC_REJECTED, "op N rejected");

    check_all_answered("every op");
    CHECK((slot().nfc_status & RM_ST_BUSY) == 0u, "BUSY clear at the end");
    CHECK(rf_mb_inflight() == 0u, "nothing in flight");
}

/* ---------------------------------------------------------------- 2. abort by sequence */
static void test_abort(void)
{
    reset_all();
    jobs_init();
    static uint8_t tx[1] = { 0x26 };
    rf_xfer_job_t xj = { RF_RD_14A, 0u, 7u, 0u, 0u, 0u, 1u, sizeof g_rx, 0u, tx, g_rx };

    /* aborted before it runs: not executed, rc ABORTED, BUSY clear */
    uint16_t s = push(RF_SRC_I2C, RF_OP_XFER, 0u, 0u, 0u, &xj);
    rf_mb_abort_upto(RF_SRC_I2C, s);
    const unsigned xc = g_xfer_calls;
    drain(4);
    CHECK(g_xfer_calls == xc, "aborted XFER not executed");
    CHECK(rsp_of(RF_SRC_I2C, s) && rsp_of(RF_SRC_I2C, s)->rc == RF_RC_ABORTED, "rc ABORTED");
    CHECK((slot().nfc_status & RM_ST_BUSY) == 0u, "BUSY clear after the aborted request");

    /* stale abort cannot kill a newer session */
    const uint16_t s1 = push(RF_SRC_I2C, RF_OP_TAG_START, 0x0202u, 0u, 0u, g_staging);
    drain(1);
    CHECK(g_pers_running, "session 1 runs");
    rf_mb_abort_upto(RF_SRC_I2C, s1);   /* the host stops session 1 */
    (void)rf_dispatch_iter();
    CHECK(!g_pers_running && slot().c0_state == RF_C0_IDLE, "session 1 stopped by its abort");
    const uint16_t s2 = push(RF_SRC_I2C, RF_OP_TAG_START, 0x0203u, 0u, 0u, g_staging);
    drain(1);
    CHECK(rf_dispatch_tag_stats()->chunks == 0u && rf_dispatch_tag_stats()->frames == 0u,
          "new tag session resets the counters");
    rf_mb_abort_upto(RF_SRC_I2C, s1);   /* a late repeat of the old abort */
    const unsigned runs = g_pers_run;
    for (int i = 0; i < 20; i++) (void)rf_dispatch_iter();
    CHECK(g_pers_running && g_pers_run == runs + 20u, "session 2 (seq %u) survives the stale abort of %u", s2, s1);
    s = push(RF_SRC_I2C, RF_OP_TAG_STOP, 0u, 0u, 0u, 0);
    drain(4);

    /* a UART ACK (abort of the UART source) does not kill an I2C XFER */
    s = push(RF_SRC_I2C, RF_OP_XFER, 0u, 0u, 0u, &xj);
    rf_mb_abort_upto(RF_SRC_UART, rf_mb_next_seq(RF_SRC_UART));
    const unsigned xc2 = g_xfer_calls;
    drain(4);
    CHECK(g_xfer_calls == xc2 + 1u && rsp_of(RF_SRC_I2C, s)->rc == RF_RC_OK, "I2C XFER survives a UART abort");

    /* a continuation's abort ends it with rc ABORTED */
    g_card = false;
    s = push(RF_SRC_UART, RF_OP_PN532, 0u, 0u, 0u, &g_job_u);
    for (int i = 0; i < 10; i++) { (void)rf_dispatch_iter(); pop_all(); }
    CHECK(slot().c0_state == RF_C0_CONT && rsp_of(RF_SRC_UART, s) == (const rf_rsp_t *)0, "InList continues");
    rf_mb_abort_upto(RF_SRC_UART, s);
    drain(4);
    CHECK(rsp_of(RF_SRC_UART, s) && rsp_of(RF_SRC_UART, s)->rc == RF_RC_ABORTED, "continuation aborted");
    CHECK(g_field_on && slot().c0_state == RF_C0_HOST_READER, "aborting the continuation leaves the field on");

    /* An I2C Mode change aborts a lent tunnel command. A competing source's
     * RF request can run before the next continuation step sees that abort. */
    const uint16_t tunnel = push(RF_SRC_I2C, RF_OP_PN532, 0u, 0u, 0u, &g_job_c);
    drain(1);
    CHECK(slot().c0_state == RF_C0_CONT, "tunnel continuation started");
    rf_mb_abort_upto(RF_SRC_I2C, tunnel);
    const uint16_t field = push(RF_SRC_UART, RF_OP_FIELD, 0u, RF_RD_NONE, 0u, 0);
    const unsigned cancelled = rf_dispatch_stats()->cont_aborted;
    drain(4);
    const rf_rsp_t *r = rsp_of(RF_SRC_I2C, tunnel);
    CHECK(r && r->rc == RF_RC_ABORTED && r->rx_len == 0u && rf_dispatch_stats()->cont_aborted == cancelled + 1u,
          "an already aborted tunnel stays aborted on pre-emption");
    CHECK(slot().nfc_status != RM_ST_PN532_DONE && !(slot().nfc_status & RM_ST_BUSY),
          "no synthetic PN532 DONE on the aborted I2C command");
    CHECK(rsp_of(RF_SRC_UART, field) && rsp_of(RF_SRC_UART, field)->rc == RF_RC_OK,
          "competing field request still runs");

    /* flash-lane requests ignore aborts (they always run) */
    s = push(RF_SRC_I2C, RF_OP_SETTINGS_SAVE, 0u, 0u, 0u, 0);
    rf_mb_abort_upto(RF_SRC_I2C, s);
    const unsigned f0 = g_flash_ops;
    drain(4);
    CHECK(g_flash_ops == f0 + 1u && rsp_of(RF_SRC_I2C, s)->rc == RF_RC_OK, "flash op not abortable");

    check_all_answered("abort");
    CHECK((slot().nfc_status & RM_ST_BUSY) == 0u, "BUSY clear");
}

/* ---------------------------------------------------------------- 2b. long-lived holds (review fix) */
/* One same-source request that does not stop the session, pushed and answered outside the bookkeeping
 * (thousands of them), then one session chunk. */
static void quiet_req(rf_src_t src, uint8_t op, void *p)
{
    rf_req_t rq = { op, (uint8_t)src, rf_mb_next_seq(src), { 0u, 0u, 0u }, p };
    if (src == RF_SRC_I2C) (void)rf_status_busy_post(rq.seq, 0u);
    CHECK(rf_mb_req_push(RF_LANE_REQ, &rq), "quiet push op %u", op);
    (void)rf_dispatch_iter();   /* the request */
    (void)rf_dispatch_iter();   /* a session chunk */
    rf_rsp_t rs;
    while (rf_mb_rsp_pop(&rs)) {}
}

static void test_long_holds(void)
{
    const unsigned n_req = RF_MB_ABORT_WINDOW + 200u;
    /* tag session + SLOT_LOAD / NOP traffic of the same source: no abort was raised, so it runs on */
    reset_all();
    const uint16_t s1 = push(RF_SRC_I2C, RF_OP_TAG_START, 0x0202u, 0u, 0u, g_staging);
    drain(1);
    CHECK(g_pers_running, "long tag session starts");
    const unsigned stops0 = g_pers_stop;
    unsigned died = 0u;
    for (unsigned i = 0; i < n_req; i++) {
        quiet_req(RF_SRC_I2C, (i & 1u) ? RF_OP_NOP : RF_OP_SLOT_LOAD, g_staging);
        if (died == 0u && !g_pers_running) died = i + 1u;
    }
    CHECK(died == 0u && g_pers_stop == stops0 && slot().c0_state == RF_C0_TAG,
          "tag session (seq %u) stopped by nobody's abort after %u same-source requests", s1, died);
    /* a raise of a seq older than the session does not stop it; the TAG_STOP abort of its own (now old)
     * seq does */
    rf_mb_abort_upto(RF_SRC_I2C, (uint16_t)(s1 - 1u));
    (void)rf_dispatch_iter();
    CHECK(g_pers_running, "a raise older than the session leaves it running");
    rf_mb_abort_upto(RF_SRC_I2C, s1);
    (void)rf_dispatch_iter();
    CHECK(!g_pers_running && slot().c0_state == RF_C0_IDLE, "the abort of the session's old seq stops it");

    /* a session older than a whole seq wrap (65535 issues): a fresh RM_AB_PREV-style raise still stops it */
    reset_all();
    (void)push(RF_SRC_I2C, RF_OP_TAG_START, 0x0202u, 0u, 0u, g_staging);
    drain(1);
    for (unsigned i = 0; i < 0x10000u + 300u; i++) quiet_req(RF_SRC_I2C, RF_OP_NOP, (void *)0);
    CHECK(g_pers_running, "tag session survives a full seq wrap of same-source traffic");
    const uint16_t sn = rf_mb_next_seq(RF_SRC_I2C);
    rf_mb_abort_upto(RF_SRC_I2C, (uint16_t)(sn - 1u));
    (void)rf_dispatch_iter();
    CHECK(!g_pers_running, "a fresh raise stops a session older than the wrap");

    /* sniff session polled by SNIFF_FETCH (RM_AB_NONE, as the regmap data port does) */
    reset_all();
    g_sniff_start_rc = (int32_t)RF_RC_OK;
    g_sniff_active = true;
    const uint16_t sp = push(RF_SRC_I2C, RF_OP_SNIFF_START, 0x0404u, 0u, 0u, (void *)0);
    drain(1);
    CHECK(slot().c0_state == RF_C0_SNIFF, "sniff session starts");
    died = 0u;
    for (unsigned i = 0; i < n_req; i++) {
        quiet_req(RF_SRC_I2C, RF_OP_SNIFF_FETCH, g_rx);
        if (died == 0u && slot().c0_state != RF_C0_SNIFF) died = i + 1u;
    }
    CHECK(died == 0u && g_sniff_stops == 0u, "sniff session (seq %u) stopped after %u fetches", sp, died);
    rf_mb_abort_upto(RF_SRC_I2C, rf_mb_next_seq(RF_SRC_I2C));
    (void)rf_dispatch_iter();
    CHECK(g_sniff_stops == 1u && slot().c0_state == RF_C0_IDLE, "a raised abort stops the sniff session");
}

/* Cleanup is conditional on the most recent RF owner. A close queued by
 * a previous transport must never stop a newer field or tag session. */
static void test_pn_handoff(void)
{
    reset_all();
    jobs_init();
    g_card = true;
    (void)push(RF_SRC_CDC, RF_OP_PN532, 0u, 0u, 0u, &g_job_c);
    drain(8);
    CHECK(g_field_on && g_pn_cdc.field_on && g_pn_cdc.tg_active, "CDC owns the field");
    (void)push(RF_SRC_UART, RF_OP_PN532, 0u, 0u, 0u, &g_job_u);
    drain(8);
    const unsigned before = g_field_calls;
    const uint16_t close = push(RF_SRC_CDC, RF_OP_FIELD, 0u, RF_RD_NONE, RF_FIELD_PN532_CLOSE, 0);
    drain(8);
    CHECK(rsp_of(RF_SRC_CDC, close) && g_field_on && g_field_calls == before && slot().c0_state == RF_C0_HOST_READER,
          "the old USB port cannot switch off the UART field");
    (void)push(RF_SRC_UART, RF_OP_FIELD, 0u, RF_RD_NONE, RF_FIELD_PN532_CLOSE, 0);
    drain(8);
    CHECK(!g_field_on && g_field_calls == before + 1u && slot().c0_state == RF_C0_IDLE,
          "current owner releases the field exactly once");

    /* Another source reset the radio without access to the lent session.
     * Reacquisition must restart it even on the same protocol. */
    (void)push(RF_SRC_CDC, RF_OP_PN532, 0u, 0u, 0u, &g_job_c);
    drain(8);
    CHECK(g_field_on && g_pn_cdc.tg_active, "reacquire with stale same-profile state");
    (void)push(RF_SRC_I2C, RF_OP_TAG_START, 0x0202u, 0u, 0x1000u, g_staging);
    drain(1);
    CHECK(g_pers_running, "I2C tag active");
    (void)push(RF_SRC_CDC, RF_OP_FIELD, 0u, RF_RD_NONE, RF_FIELD_PN532_CLOSE, 0);
    drain(1);
    CHECK(g_pers_running && slot().c0_state == RF_C0_TAG, "late close cannot cancel emulation");
    (void)push(RF_SRC_I2C, RF_OP_FIELD, 0u, RF_RD_NONE, 0u, 0);
    drain(1);
    CHECK(!g_pers_running && !g_field_on, "explicit host field-off remains unconditional");
}

static void test_pn_field_ownership(void)
{
    static const uint8_t retries[] = { 0xD4, 0x32, 0x05, 0xFF, 0x01, 0x00 };
    static const uint8_t off[] = { 0xD4, 0x32, 0x01, 0x00 };
    reset_all();
    jobs_init();
    g_card = true;
    (void)push(RF_SRC_UART, RF_OP_PN532, 0u, 0u, 0u, &g_job_u);
    drain(8);
    CHECK(g_field_on && g_pn_uart.tg_active && slot().c0_state == RF_C0_HOST_READER,
          "UART selected a card and kept reader mode");

    /* Item 05 changes the borrower's polling policy without taking the radio. */
    rf_pn532_job_t cfg = g_job_c;
    cfg.in = retries;
    cfg.n = sizeof retries;
    const unsigned before = g_field_calls;
    uint16_t s = push(RF_SRC_CDC, RF_OP_PN532, 0u, 0u, 0u, &cfg);
    drain(8);
    const rf_rsp_t *r = rsp_of(RF_SRC_CDC, s);
    CHECK(r && r->rc == 2 && g_pn_cdc.max_retry_passive == 0u && g_field_on && g_field_calls == before,
          "CDC MaxRetries leaves the UART field undisturbed");
    (void)push(RF_SRC_UART, RF_OP_FIELD, 0u, RF_RD_NONE, RF_FIELD_PN532_CLOSE, 0);
    drain(8);
    CHECK(!g_field_on, "UART still owns cleanup after CDC MaxRetries");

    /* Item 01 only powers down the caller's field. */
    (void)push(RF_SRC_UART, RF_OP_PN532, 0u, 0u, 0u, &g_job_u);
    drain(8);
    CHECK(g_field_on && g_pn_uart.tg_active, "UART reacquired the field");
    cfg.in = off;
    cfg.n = sizeof off;
    const unsigned acquired = g_field_calls;
    s = push(RF_SRC_CDC, RF_OP_PN532, 0u, 0u, 0u, &cfg);
    drain(8);
    r = rsp_of(RF_SRC_CDC, s);
    CHECK(r && r->rc == 2 && g_pn_out_c[1] == 0x33 && g_field_on && g_field_calls == acquired,
          "CDC field off leaves the UART reader active");
    cfg.pn = &g_pn_uart;
    cfg.out = g_pn_out_u;
    s = push(RF_SRC_UART, RF_OP_PN532, 0u, 0u, 0u, &cfg);
    drain(8);
    r = rsp_of(RF_SRC_UART, s);
    CHECK(r && r->rc == 2 && !g_field_on && g_field_calls == acquired + 1u && !g_pn_uart.tg_active,
          "UART field off releases its selection and stops RF exactly once");
    (void)push(RF_SRC_UART, RF_OP_PN532, 0u, 0u, 0u, &g_job_u);
    drain(8);
    CHECK(g_field_on && g_pn_uart.tg_active, "same-protocol UART InList starts RF again after field off");

    g_field_timeout = true;
    s = push(RF_SRC_CDC, RF_OP_PN532, 0u, 0u, 0u, &g_job_c);
    drain(8);
    r = rsp_of(RF_SRC_CDC, s);
    CHECK(r && r->rc == 3 && g_pn_out_c[2] == 0u && !g_field_on && !g_pn_cdc.field_on &&
              !g_pn_cdc.tg_active && g_pn_cdc.last_err == PN532_ST_TIMEOUT,
          "failed CDC takeover reports no target and leaves the field off");
    g_field_timeout = false;
    (void)push(RF_SRC_UART, RF_OP_PN532, 0u, 0u, 0u, &g_job_u);
    drain(8);
    CHECK(g_field_on && g_pn_uart.tg_active, "UART can reacquire after a failed CDC takeover");

    g_slot_torn = true;
    (void)push(RF_SRC_I2C, RF_OP_TAG_START, 0x0202u, 0u, 0x1000u, g_staging);
    drain(8);
    CHECK(slot().nfc_status == RM_ST_NOTEXEC && !g_pers_running && !g_field_on,
          "a torn tag slot cannot strand the PN532 field");
    check_all_answered("PN532 field ownership");
}

/* §1.2: the default-pool alarm must not be armed when an engine starts (XFER, tag chunk) */
static void test_alarm_check(void)
{
    reset_all();
    static uint8_t tx[1] = { 0x26 };
    rf_xfer_job_t xj = { RF_RD_14A, 0u, 7u, 0u, 0u, 0u, 1u, sizeof g_rx, 0u, tx, g_rx };
    const uint32_t a0 = rf_dispatch_stats()->alarm_armed;
    (void)push(RF_SRC_I2C, RF_OP_XFER, 0u, 0u, 0u, &xj);
    drain(4);
    CHECK(rf_dispatch_stats()->alarm_armed == a0, "no alarm: nothing counted");
    g_alarm_armed = true;
    const uint32_t lp = rf_log_pending();
    (void)push(RF_SRC_I2C, RF_OP_XFER, 0u, 0u, 0u, &xj);
    drain(4);
    CHECK(rf_dispatch_stats()->alarm_armed == a0 + 1u && rf_log_pending() > lp, "armed at XFER start: counted, logged");
    /* M3-S3: RF_OP_MF1 runs reader exchanges too (rf_mf1_exec): checked at its start */
    static uint8_t mf1_in[2] = { 0x30u, 0x04u };
    rf_mf1_job_t mj = { mf1_in, 2u, g_rx, (uint16_t)sizeof g_rx };
    g_mf1_rc = (int32_t)RF_RC_OK;
    (void)push(RF_SRC_I2C, RF_OP_MF1, 0u, 0u, 0u, &mj);
    drain(4);
    CHECK(rf_dispatch_stats()->alarm_armed == a0 + 2u, "armed at MF1 start: counted");
    (void)push(RF_SRC_I2C, RF_OP_TAG_START, 0x0202u, 0u, 0u, g_staging);
    drain(1);
    for (int i = 0; i < 3; i++) (void)rf_dispatch_iter();
    CHECK(rf_dispatch_stats()->alarm_armed >= a0 + 5u, "armed at every tag chunk start");
    g_alarm_armed = false;
    (void)push(RF_SRC_I2C, RF_OP_TAG_STOP, 0u, 0u, 0u, 0);
    drain(4);
    check_all_answered("alarm check");
}

/* ---------------------------------------------------------------- 4. continuation */
static void test_continuation(void)
{
    reset_all();
    jobs_init();
    g_card = false;
    const uint16_t sp = push(RF_SRC_UART, RF_OP_PN532, 0u, 0u, 0u, &g_job_u);
    (void)rf_dispatch_iter();
    CHECK(slot().c0_state == RF_C0_CONT, "continuation started");
    /* other sources' non-RF requests are served between the attempts */
    uint16_t sn[5];
    unsigned act0 = g_activate;
    for (int i = 0; i < 5; i++) {
        sn[i] = push(RF_SRC_I2C, RF_OP_NOP, 0x0001u, (uint32_t)i, 0u, 0);
        (void)rf_dispatch_iter();   /* the NOP */
        (void)rf_dispatch_iter();   /* one attempt */
        pop_all();
    }
    for (int i = 0; i < 5; i++) CHECK(rsp_of(RF_SRC_I2C, sn[i]) != (const rf_rsp_t *)0, "NOP %d served", i);
    CHECK(g_activate == act0 + 5u, "5 attempts between (%u)", g_activate - act0);
    CHECK(rsp_of(RF_SRC_UART, sp) == (const rf_rsp_t *)0, "InList still pending");

    /* same-source requests are held behind it, answered after it, in order */
    const uint16_t su1 = push(RF_SRC_UART, RF_OP_NOP, 0u, 0u, 0u, 0);
    const uint16_t su2 = push(RF_SRC_UART, RF_OP_TAG_STOP, 0u, 0u, 0u, 0);
    for (int i = 0; i < 6; i++) { (void)rf_dispatch_iter(); pop_all(); }
    CHECK(rsp_of(RF_SRC_UART, su1) == (const rf_rsp_t *)0 && rsp_of(RF_SRC_UART, su2) == (const rf_rsp_t *)0,
          "same-source requests held");
    CHECK(rf_dispatch_stats()->deferred >= 2u, "deferred counted");

    /* another source's RF request ends the continuation with "nothing found" (D5 4B 00) */
    static uint8_t tx[1] = { 0x26 };
    rf_xfer_job_t xj = { RF_RD_14A, 0u, 7u, 0u, 0u, 0u, 1u, sizeof g_rx, 0u, tx, g_rx };
    const uint16_t sx = push(RF_SRC_CDC, RF_OP_XFER, 0u, 0u, 0u, &xj);
    drain(16);
    const rf_rsp_t *r = rsp_of(RF_SRC_UART, sp);
    CHECK(r && r->rc == 3 && g_pn_out_u[0] == 0xD5 && g_pn_out_u[1] == 0x4B && g_pn_out_u[2] == 0u,
          "InList ended with NbTg 0 (rc %d)", r ? (int)r->rc : -99);
    CHECK(rsp_of(RF_SRC_CDC, sx) && rsp_of(RF_SRC_CDC, sx)->rc == RF_RC_OK, "the XFER ran");
    /* order: InList answer, then the XFER, then the held UART requests (in their order) */
    int ip = -1, ix = -1, i1 = -1, i2 = -1;
    for (unsigned k = 0; k < g_order_n; k++) {
        const bk_t *b = &g_bk[g_order[k]];
        if (b->src == RF_SRC_UART && b->seq == sp) ip = (int)k;
        if (b->src == RF_SRC_CDC && b->seq == sx) ix = (int)k;
        if (b->src == RF_SRC_UART && b->seq == su1) i1 = (int)k;
        if (b->src == RF_SRC_UART && b->seq == su2) i2 = (int)k;
    }
    CHECK(ip >= 0 && ix > ip && i1 > ix && i2 > i1, "order InList %d < XFER %d < held %d < %d", ip, ix, i1, i2);

    /* a continuation that finds the card ends by itself */
    g_card = false;
    const uint16_t sp2 = push(RF_SRC_CDC, RF_OP_PN532, 0u, 0u, 0u, &g_job_c);
    for (int i = 0; i < 3; i++) (void)rf_dispatch_iter();
    g_card = true;
    drain(8);
    r = rsp_of(RF_SRC_CDC, sp2);
    CHECK(r && r->rc > 3 && g_pn_out_c[2] == 1u, "InList found the card on a later attempt");

    /* a flash op during a continuation runs; the field is re-applied afterwards */
    g_card = false;
    const uint16_t sp3 = push(RF_SRC_UART, RF_OP_PN532, 0u, 0u, 0u, &g_job_u);
    for (int i = 0; i < 3; i++) (void)rf_dispatch_iter();
    const unsigned fc = g_field_calls;
    const uint16_t sf = push(RF_SRC_I2C, RF_OP_SETTINGS_SAVE, 0u, 0u, 0u, 0);
    (void)rf_dispatch_iter();
    pop_all();
    CHECK(rsp_of(RF_SRC_I2C, sf) && g_field_calls == fc + 1u && g_field_on, "field re-applied after the flash op");
    CHECK(g_field_deferred && !g_defer_probes, "field restoration defers calibration only for this call");
    CHECK(slot().c0_state == RF_C0_CONT, "continuation resumes after the flash op");
    g_field_timeout = true;
    const uint16_t sf2 = push(RF_SRC_I2C, RF_OP_SETTINGS_SAVE, 0u, 0u, 0u, 0);
    drain(8);
    r = rsp_of(RF_SRC_UART, sp3);
    CHECK(rsp_of(RF_SRC_I2C, sf2) && r && r->rc == 3 && g_pn_out_u[2] == 0u &&
              !g_pn_uart.field_on && g_pn_uart.last_err == PN532_ST_TIMEOUT &&
              !g_defer_probes && slot().c0_state == RF_C0_IDLE,
          "failed field restore ends the continuation and clears the cached field");
    check_all_answered("continuation");
}

/* ---------------------------------------------------------------- 5. flash lane first, pause / stop */
static void test_flash_lane(void)
{
    reset_all();
    const uint16_t sa = push(RF_SRC_I2C, RF_OP_NOP, 1u, 0u, 0u, 0);
    const uint16_t sb = push(RF_SRC_UART, RF_OP_NOP, 1u, 0u, 0u, 0);
    const uint16_t sf = push(RF_SRC_I2C, RF_OP_SETTINGS_SAVE, 0u, 0u, 0u, 0);
    (void)rf_dispatch_iter();
    pop_all();
    CHECK(rsp_of(RF_SRC_I2C, sf) && !rsp_of(RF_SRC_I2C, sa) && !rsp_of(RF_SRC_UART, sb), "flash lane first");
    drain(8);
    CHECK(g_order_n == 3u && g_bk[g_order[1]].seq == sa && g_bk[g_order[2]].seq == sb, "then the request lane");

    /* FAT_FLUSH during a session: pause (stop, op, resume) */
    (void)push(RF_SRC_I2C, RF_OP_TAG_START, 0x0202u, 0u, 0u, g_staging);
    drain(1);
    (void)push(RF_SRC_I2C, RF_OP_FAT_FLUSH, 3u, 0u, 0u, g_staging);
    (void)rf_dispatch_iter();
    pop_all();
    CHECK(g_pers_stop == 1u && g_pers_resume == 1u && g_pers_running && slot().c0_state == RF_C0_TAG,
          "session paused and resumed (%u/%u)", g_pers_stop, g_pers_resume);
    /* SLOT_PROGRAM during a flash-slot session: exported into staging, then stopped */
    memset(g_staging, 0, sizeof g_staging);
    (void)push(RF_SRC_I2C, RF_OP_SLOT_PROGRAM, 0u, 0u, 0u, g_staging);
    (void)rf_dispatch_iter();
    pop_all();
    CHECK(g_pers_export == 1u && g_staging[0] == 0xE5u && !g_pers_running && slot().c0_state == RF_C0_IDLE,
          "SLOT_PROGRAM exports then stops the session");
    drain(8);
    check_all_answered("flash lane");
}

/* ---------------------------------------------------------------- 6. watchdog liveness (virtual) */
/* Host build of the SRAM handler's alarm programming, with the timer
 * register sampled at the instant after the write. */
uint32_t rf_core1_arm_tick(volatile uint32_t *alarm, const volatile uint32_t *clock_us,
                           const volatile uint32_t *armed, uint32_t next);

static void test_tick_alarm(void)
{
    uint32_t alarm = 0u, armed = 1u << RF_APP_CORE1_ALARM_NUM;
    uint32_t now = 1200u;
    CHECK(rf_core1_arm_tick(&alarm, &now, &armed, 1500u) == 1500u && alarm == 1500u,
          "keep the tick phase when on time");
    CHECK(rf_core1_arm_tick(&alarm, &now, &armed, 1199u) == now + RF_APP_TICK_US && alarm == now + RF_APP_TICK_US,
          "pre-emption through the alarm write: re-arm a missed match");
    CHECK(rf_core1_arm_tick(&alarm, &now, &armed, now) == now + RF_APP_TICK_US,
          "still armed at equality: do not trust a match");
    armed = 0u;
    CHECK(rf_core1_arm_tick(&alarm, &now, &armed, 1199u) == 1199u && alarm == 1199u,
          "a match already fired: leave the pending IRQ alone");
    armed = 1u << RF_APP_CORE1_ALARM_NUM;
    now = UINT32_MAX - 5u;
    CHECK(rf_core1_arm_tick(&alarm, &now, &armed, 4u) == 4u, "deadline just after wrap is still ahead");
    now = 4u;
    CHECK(rf_core1_arm_tick(&alarm, &now, &armed, UINT32_MAX) == now + RF_APP_TICK_US,
          "missed write across timer wrap");
}

static void c1_start(const rf_settings_t *st)
{
    reset_all();
    g_disp_wfe = 0u;
    jobs_init();
    rf_core1_boot_args.settings = st;
    rf_core1_boot_args.usb_serial = "0011223344556677";
    rf_core1_host_stop = false;
    rf_hook_core1_park_init();
    rf_core1_init();
    g_core1_on = true;
    g_c1_last = g_now;
    g_last_feed_ms = g_now / 1000u;
}

static void test_watchdog(void)
{
    /* 10 s idle */
    c1_start((const rf_settings_t *)0);
    h_run_ms(10000u);
    CHECK(!g_wd_reset, "10 s idle: no reset");
    CHECK(g_feeds >= 9000u, "10 s idle: fed every tick (%u)", g_feeds);
    CHECK(g_disp_wfe < 20u, "10 s idle: core0 slept through (%u wakeups)", g_disp_wfe);
    CHECK(rf_core1_storage_ready() && g_flash_ops == 1u && g_flash_log[0] == RF_OP_STORE_BOOT, "STORE_BOOT ran");
    CHECK(g_disp_wfe > 0u, "core0 slept between requests");
    CHECK(g_led_steps > 0u && g_led_start == 1u, "LED self-test stepped on core1");
    CHECK(g_led_boot_level == RF_SET_LED_DEFAULT, "brightness defaults before self-test");

    /* a tag session for 10 s (200 ms chunks, heartbeat between) */
    c1_start((const rf_settings_t *)0);
    (void)push(RF_SRC_UART, RF_OP_TAG_START, 0x0202u, 0u, 0u, g_staging);
    h_run_ms(10000u);
    CHECK(!g_wd_reset && g_pers_run >= 40u, "10 s session: no reset (%u chunks)", g_pers_run);
    (void)push(RF_SRC_UART, RF_OP_TAG_STOP, 0u, 0u, 0u, 0);
    h_run_ms(50u);

    /* InListPassiveTarget, MxRtyPassiveActivation 0xFF, no card, for 10 s */
    c1_start((const rf_settings_t *)0);
    const uint16_t sp = push(RF_SRC_UART, RF_OP_PN532, 0u, 0u, 0u, &g_job_u);
    const unsigned a0 = g_activate;
    h_run_ms(10000u);
    CHECK(!g_wd_reset, "InList 0xFF for 10 s: no reset");
    CHECK(g_activate - a0 > 1000u, "InList retried (%u attempts)", g_activate - a0);
    CHECK(slot().c0_state == RF_C0_CONT, "still a continuation");
    unsigned got = 0u;
    for (unsigned k = 0; k < g_host_rsp_n && k < 256u; k++) {
        if (g_host_rsp[k].src == RF_SRC_UART && g_host_rsp[k].seq == sp) got++;
    }
    CHECK(got == 0u, "no answer while retrying");
    rf_mb_abort_upto(RF_SRC_UART, sp);
    h_run_ms(20u);
    got = 0u;
    for (unsigned k = 0; k < g_host_rsp_n && k < 256u; k++) {
        if (g_host_rsp[k].src == RF_SRC_UART && g_host_rsp[k].seq == sp) got++;
    }
    CHECK(got == 1u, "one answer after the abort");

    /* a stuck op: core0 never returns from the XFER; the watchdog bites */
    c1_start((const rf_settings_t *)0);
    h_run_ms(100u);
    static uint8_t tx[1] = { 0x26 };
    rf_xfer_job_t xj = { RF_RD_14A, 0u, 7u, 0u, 0u, 0u, 1u, sizeof g_rx, 0u, tx, g_rx };
    g_xfer_stuck = true;
    (void)push(RF_SRC_UART, RF_OP_XFER, 0u, 0u, 0u, &xj);
    h_run_ms(5u);
    CHECK(g_wd_reset, "stuck op: watchdog reset");
    printf("fwtest_dispatch: stuck op -> watchdog reset after %u ms (bound %u)\n", g_xfer_stuck_ms,
           (unsigned)(RF_APP_WDT_LIVE_MS + RF_APP_WDT_MS));
    CHECK(g_xfer_stuck_ms <= RF_APP_WDT_LIVE_MS + RF_APP_WDT_MS + 2u && g_xfer_stuck_ms >= RF_APP_WDT_MS,
          "stuck op: reset after %u ms", g_xfer_stuck_ms);
    g_core1_on = false;
}

/* the pure feed rule at its edges (rf_wd_live): heartbeat window, idle with nothing outstanding, idle
 * with a request outstanding (a lost request: core0 sleeps, core1 still waits) */
static void test_wd_rule(void)
{
    rf_wd_t w;
    rf_status_slot_t sl;
    memset(&sl, 0, sizeof sl);
    rf_wd_init(&w, 0u, 1000u);
    CHECK(rf_wd_live(&w, &sl, false, true, 1000u + RF_APP_WDT_LIVE_MS), "beat window: live at the limit");
    CHECK(!rf_wd_live(&w, &sl, false, true, 1001u + RF_APP_WDT_LIVE_MS), "no beat, busy: starve");
    sl.heartbeat0 = 1u;
    CHECK(rf_wd_live(&w, &sl, false, true, 5000u), "a new beat: live");
    sl.c0_idle = 1u;
    CHECK(rf_wd_live(&w, &sl, true, false, 60000u), "idle, lanes empty, nothing outstanding: live");
    CHECK(!rf_wd_live(&w, &sl, false, false, 60001u), "idle flag but a lane not empty: starve");
    CHECK(rf_wd_live(&w, &sl, true, true, 70000u), "idle, a request just went outstanding: live");
    CHECK(rf_wd_live(&w, &sl, true, true, 70000u + RF_APP_WDT_LIVE_MS), "outstanding at the limit: live");
    CHECK(!rf_wd_live(&w, &sl, true, true, 70001u + RF_APP_WDT_LIVE_MS), "outstanding too long while idle: starve");
    CHECK(rf_wd_live(&w, &sl, true, false, 80000u), "answered: live again");
    CHECK(rf_wd_live(&w, &sl, true, true, 90000u), "a new request restarts the window");
}

/* ---------------------------------------------------------------- 7. boot sequence (virtual) */
static void test_boot(void)
{
    static rf_settings_t st;
    rf_settings_defaults(&st);
    st.boot_mode = 0x0202u;          /* NTAG215 tag from slot 2 */
    st.boot_rfconfig = 0u;
    st.boot_tag_addr = 0x2000u;
    st.led_level = 17u;
    c1_start(&st);
    CHECK(g_led_boot_level == 17u, "saved brightness applies before the first self-test frame");
    h_run_ms(5u);
    CHECK(g_flash_ops >= 1u && g_flash_log[0] == RF_OP_STORE_BOOT, "STORE_BOOT first");
    h_run_ms(50u);
    CHECK(rf_core1_storage_ready(), "storage ready");
    CHECK(g_pers_start == 1u && g_pers_kind == RF_PERS_NTAG && g_pers_img0 == 0xA2u,
          "boot Mode started NTAG from slot 2 (starts %u, kind %u, img %02x)", g_pers_start, g_pers_kind, g_pers_img0);
    CHECK(slot().c0_state == RF_C0_TAG, "boot session runs");
    CHECK((slot().nfc_status & RM_ST_BUSY) == 0u, "BUSY clear after the boot TAG_START");
    /* SettingsCtl backend: defaults / reload */
    rm_t *m = rf_core1_rm();
    CHECK(m != (rm_t *)0, "regmap instance");
    h_run_ms(1000u);
    CHECK(!g_wd_reset && g_log_bytes == g_log_bytes, "boot: no reset");
    g_core1_on = false;
}

/* ---------------------------------------------------------------- 7b. EpWrite with BUSY (review fix) */
static void rm_put(rm_t *m, uint16_t a, const uint8_t *b, uint16_t n)
{
    rm_cursor_t c = { a, 0u, 0u };
    for (uint16_t i = 0; i < n; i++) rm_write_at(m, &c, b[i]);
    rm_commit_at(m, &c, a, n);
}
static uint8_t rm_get(rm_t *m, uint16_t a)
{
    rm_cursor_t c = { a, 0u, 0u };
    return rm_read_at(m, &c);
}

/* §5.8 step 4/5: "EpWrite := 0, BUSY off" together. core0 completes SLOT_PROGRAM (BUSY drops) before
 * core1 pops the response: a host read in that gap must not see EpWrite 1 with BUSY clear. */
static void test_epwrite_busy(void)
{
    c1_start((const rf_settings_t *)0);
    h_run_ms(50u);
    CHECK(rf_core1_storage_ready(), "epwrite: storage ready");
    g_core1_on = false;                       /* core1 is stepped by hand below */
    rm_t *m = rf_core1_rm();
    static const uint8_t tag[2] = { 0x00u, 0x10u }, one = 1u;
    rm_put(m, RM_A_TAGADDR, tag, 2u);
    rm_put(m, RM_A_EPWRITE, &one, 1u);
    (void)rf_core1_step(g_now);               /* core1 decodes the write: SLOT_PROGRAM posted */
    CHECK(rf_mb_req_count(RF_LANE_FLASH) == 1u, "SLOT_PROGRAM on the flash lane");
    CHECK(rm_get(m, RM_A_EPWRITE) == 1u && (rm_get(m, RM_A_NFCSTATUS + 1u) & 0x80u) != 0u,
          "running: EpWrite 1, BUSY");
    const unsigned f0 = g_flash_ops;
    (void)rf_dispatch_iter();                 /* core0 runs it and publishes; core1 has not popped yet */
    CHECK(g_flash_ops == f0 + 1u, "the flash op ran");
    const uint8_t busy = rm_get(m, RM_A_NFCSTATUS + 1u) & 0x80u, ep = rm_get(m, RM_A_EPWRITE);
    CHECK(busy == 0u && ep == 0u, "done before core1's pop: BUSY %s with EpWrite %u", busy ? "on" : "off", ep);
    (void)rf_core1_step(g_now);               /* the pop */
    CHECK(rm_get(m, RM_A_EPWRITE) == 0u && (rm_get(m, RM_A_NFCSTATUS + 1u) & 0x80u) == 0u, "after the pop");
}

/* ---------------------------------------------------------------- 7c. core1 idle test (final-review fix 5) */
/* rf_core1_may_sleep after a step that did no work: true while a trigger is only held (start gate,
 * wait_flash), so core1 sleeps in __wfe instead of re-polling from flash (§2.4); false while a tick, a
 * response or a not yet decoded trigger is pending (each of those is work the next step must do). */
static void test_may_sleep(void)
{
    c1_start((const rf_settings_t *)0);
    h_run_ms(50u);
    CHECK(rf_core1_storage_ready(), "may_sleep: storage ready");
    g_core1_on = false;                       /* core1 is stepped by hand below */
    rm_t *m = rf_core1_rm();
    (void)rf_core1_step(g_now);
    CHECK(rf_core1_may_sleep(), "idle: may sleep");
    g_flash_gate = false;
    static const uint8_t tag[2] = { 0x00u, 0x10u }, one = 1u, zero2[2] = { 0u, 0u };
    rm_put(m, RM_A_TAGADDR, tag, 2u);
    rm_put(m, RM_A_EPWRITE, &one, 1u);
    CHECK(!rf_core1_may_sleep(), "a trigger not decoded yet: no sleep");
    (void)rf_core1_step(g_now);
    CHECK(rf_mb_req_count(RF_LANE_FLASH) == 0u && !rm_idle(m) && rf_core1_may_sleep(),
          "EpWrite 1 held by the start gate: core1 may sleep (it spun before the fix)");
    rm_put(m, RM_A_MODE, zero2, 2u);
    CHECK(rf_core1_may_sleep(), "Mode 0 committed behind the held head: still nothing to decode");
    rf_core1_tick();
    CHECK(!rf_core1_may_sleep(), "a tick pending: no sleep");
    (void)rf_core1_step(g_now);
    CHECK(rf_core1_may_sleep(), "tick served, still held: may sleep");
    g_flash_gate = true;
    rf_core1_tick();                          /* the gate is re-checked at the next wake (tick) */
    (void)rf_core1_step(g_now);
    CHECK(rf_mb_req_count(RF_LANE_FLASH) == 1u && rf_core1_may_sleep(),
          "SLOT_PROGRAM posted, Mode held behind wait_flash: may sleep");
    const unsigned f0 = g_flash_ops;
    (void)rf_dispatch_iter();                 /* core0 runs it and pushes the response (its __sev) */
    CHECK(g_flash_ops == f0 + 1u && !rf_core1_may_sleep(), "a response to pop: no sleep");
    (void)rf_core1_step(g_now);               /* pop, re-poll: Mode 0 posted */
    CHECK(rf_mb_req_count(RF_LANE_REQ) == 1u && rf_core1_may_sleep(), "Mode 0 posted: may sleep");
    (void)rf_dispatch_iter();
    (void)rf_core1_step(g_now);
    CHECK(rm_idle(m) && rf_core1_may_sleep() && (rm_get(m, RM_A_NFCSTATUS + 1u) & 0x80u) == 0u, "all done");
    g_core1_on = true;
}

/* ---------------------------------------------------------------- 8. pthread smoke */
static void test_pthread(void)
{
    static rf_settings_t st;
    rf_settings_defaults(&st);
    st.boot_mode = 0x0201u;
    st.boot_tag_addr = 0x1000u;
    reset_all();
    clock_gettime(CLOCK_MONOTONIC, &g_t0);
    g_real_clock = true;
    g_last_feed_ms = 0u;
    rf_core1_boot_args.settings = &st;
    rf_core1_host_stop = false;
    multicore_launch_core1(rf_core1_main);
    const uint32_t t0 = time_us_32();
    bool started = false;
    while ((uint32_t)(time_us_32() - t0) < 3000000u) {
        (void)rf_dispatch_iter();
        if (g_pers_start >= 1u && rf_core1_storage_ready()) {
            started = true;
            break;
        }
    }
    /* let core1 see a few ticks' worth of loop iterations */
    const uint32_t t1 = time_us_32();
    while ((uint32_t)(time_us_32() - t1) < 20000u) (void)rf_dispatch_iter();
    rf_core1_host_stop = true;
    multicore_reset_core1();
    g_real_clock = false;
    CHECK(started, "pthread: core1 booted, STORE_BOOT answered, boot Mode started a session");
    CHECK(g_pers_kind == RF_PERS_NTAG && g_pers_img0 == 0xA1u, "pthread: NTAG213 from slot 1");
    CHECK(mock_flash_core_init_done, "pthread: core1 ran its park init");
    CHECK(rf_core1_stats()->steps > 0u, "pthread: core1 stepped");
}

/* ---------------------------------------------------------------- 9. RF_OP_READER */
static void test_reader(void)
{
    reset_all();
    jobs_init();
    static reader_job_t j;
    const rf_rsp_t *r;
    uint16_t s;
#if RF2040_READER_CMD
    char rep[48];
    frd_reset();
    /* a non-CDC source: rejected, the step never runs */
    CHECK(reader_cmd_parse("open", &j, rep, sizeof rep) == READER_PARSE_JOB, "parse open");
    j.owner_ok = 1u;
    s = push(RF_SRC_UART, RF_OP_READER, 0u, 0u, 0u, &j);
    const uint16_t si = push(RF_SRC_I2C, RF_OP_READER, 0u, 0u, 0u, &j);
    drain(8);
    r = rsp_of(RF_SRC_UART, s);
    CHECK(r && r->rc == RF_RC_REJECTED && rsp_of(RF_SRC_I2C, si) && rsp_of(RF_SRC_I2C, si)->rc == RF_RC_REJECTED &&
              frd.steps == 0u && slot().c0_state == RF_C0_IDLE, "READER from UART / I2C rejected");
    s = push(RF_SRC_UART, RF_OP_READER, 0u, 0u, 0u, (void *)0);
    drain(4);
    CHECK(rsp_of(RF_SRC_UART, s)->rc == RF_RC_REJECTED && frd.closes == 0u && frd.lost == 0u,
          "a close from UART rejected too");

    /* open while a tag session runs: stopped as an RF op stops it, the session open, c0 READER */
    g_slot_ok = true;
    s = push(RF_SRC_I2C, RF_OP_TAG_START, 0x0202u, 0u, 0x1000u, g_staging);
    drain(2);
    CHECK(slot().c0_state == RF_C0_TAG, "tag session runs");
    const unsigned stop0 = g_pers_stop;
    s = push(RF_SRC_CDC, RF_OP_READER, 0u, 0u, 0u, &j);
    drain(4);
    r = rsp_of(RF_SRC_CDC, s);
    CHECK(r && r->rc == RF_RC_OK && j.done && j.sess_open && r->rx_len == j.out_len && j.out_len != 0u &&
              !memcmp(j.out, "ok mode=reader\r\n", j.out_len), "open: rc OK, rx_len = out_len, session open");
    CHECK(g_pers_stop == stop0 + 1u && !g_pers_running && slot().c0_state == RF_C0_READER,
          "open stopped the tag session; c0_state READER (%u)", slot().c0_state);
    const unsigned run0 = g_pers_run;
    for (int i = 0; i < 4; i++) (void)rf_dispatch_iter();
    CHECK(slot().c0_state == RF_C0_READER && g_pers_run == run0, "READER stays, no background work");

    /* a card command switches the field on through the backend */
    const unsigned fc0 = g_field_calls;
    CHECK(reader_cmd_parse("poll", &j, rep, sizeof rep) == READER_PARSE_JOB, "parse poll");
    s = push(RF_SRC_CDC, RF_OP_READER, 0u, 0u, 0u, &j);
    drain(4);
    CHECK(rsp_of(RF_SRC_CDC, s)->rc == RF_RC_OK && g_field_calls == fc0 + 1u && g_field_on &&
              g_field_proto == RF_RD_14A && frd.field_on == 1u, "poll: field on (14A)");

    /* a flash op meanwhile re-applies the session's field (as for a continuation) */
    const unsigned fc1 = g_field_calls;
    s = push(RF_SRC_I2C, RF_OP_SETTINGS_SAVE, 0u, 0u, 0u, g_staging);
    drain(4);
    CHECK(g_field_calls == fc1 + 1u && g_field_on && slot().c0_state == RF_C0_READER, "flash op: field re-applied");

    g_field_timeout = true;
    s = push(RF_SRC_I2C, RF_OP_SETTINGS_SAVE, 0u, 0u, 0u, g_staging);
    drain(4);
    CHECK(rsp_of(RF_SRC_I2C, s) && !g_field_on && slot().c0_state == RF_C0_IDLE,
          "failed field restore invalidates the reader selection");
    g_field_timeout = false;
    CHECK(reader_cmd_parse("open", &j, rep, sizeof rep) == READER_PARSE_JOB, "reopen after failed field restore");
    j.owner_ok = 1u;
    s = push(RF_SRC_CDC, RF_OP_READER, 0u, 0u, 0u, &j);
    drain(4);
    CHECK(rsp_of(RF_SRC_CDC, s) && j.sess_open, "reader reopened");
    CHECK(reader_cmd_parse("poll", &j, rep, sizeof rep) == READER_PARSE_JOB, "poll after failed field restore");
    s = push(RF_SRC_CDC, RF_OP_READER, 0u, 0u, 0u, &j);
    drain(4);
    CHECK(rsp_of(RF_SRC_CDC, s) && g_field_on && slot().c0_state == RF_C0_READER, "fresh selection after reopen");

    /* an RF op from another source: the session is lost, no field call from the reader */
    const unsigned lost0 = frd.lost, off0 = frd.field_off;
    s = push(RF_SRC_I2C, RF_OP_FIELD, 1u, RF_RD_FELICA212, 0u, 0);
    drain(4);
    CHECK(rsp_of(RF_SRC_I2C, s)->rc == RF_RC_OK && frd.lost == lost0 + 1u && frd.field_off == off0 &&
              g_field_on && g_field_proto == RF_RD_FELICA212, "another RF op: reader_cmd_lost, its field stays");
    CHECK(slot().c0_state == RF_C0_HOST_READER, "I2C took the field from the console (%u)", slot().c0_state);
    const unsigned fc2 = g_field_calls;
    CHECK(reader_cmd_parse("poll", &j, rep, sizeof rep) == READER_PARSE_JOB, "parse poll");
    s = push(RF_SRC_CDC, RF_OP_READER, 0u, 0u, 0u, &j);
    drain(4);
    CHECK(rsp_of(RF_SRC_CDC, s)->rc == RF_RC_OK && j.done && !j.sess_open && j.out_len == 19u &&
              !memcmp(j.out, "err reader-closed\r\n", 19u) && g_field_calls == fc2, "then: err reader-closed, no field call");
    /* the console close of a lost session: rx_len 0, nothing switched */
    s = push(RF_SRC_CDC, RF_OP_READER, 0u, 0u, 0u, (void *)0);
    drain(4);
    r = rsp_of(RF_SRC_CDC, s);
    CHECK(r && r->rc == RF_RC_OK && r->rx_len == 0u && frd.closes == 0u && g_field_calls == fc2 && g_field_on,
          "close of a lost session: was not open, the other owner's field untouched");
    /* `reader close` reports the board's mode (review conf-1): with a host's emulation running (an I2C TAG_START
     * ended nothing here: the session was already lost) core0 sets a0 -> `ok mode=emulate`, the tag session
     * untouched; without one `ok mode=idle` */
    s = push(RF_SRC_I2C, RF_OP_TAG_START, 0x0202u, 0u, 0x1000u, g_staging);
    drain(2);
    CHECK(slot().c0_state == RF_C0_TAG && g_pers_running, "a host's emulation runs");
    CHECK(reader_cmd_parse("close", &j, rep, sizeof rep) == READER_PARSE_JOB && j.a0 == 0u, "parse close");
    s = push(RF_SRC_CDC, RF_OP_READER, 0u, 0u, 0u, &j);
    drain(4);
    r = rsp_of(RF_SRC_CDC, s);
    CHECK(r && r->rc == RF_RC_OK && j.done && j.out_len == 17u && !memcmp(j.out, "ok mode=emulate\r\n", 17u) &&
              slot().c0_state == RF_C0_TAG && g_pers_running, "reader close during an emulation: mode=emulate, it runs on");
    s = push(RF_SRC_I2C, RF_OP_TAG_STOP, 0u, 0u, 0u, 0);
    drain(4);
    CHECK(slot().c0_state == RF_C0_IDLE, "emulation stopped");
    CHECK(reader_cmd_parse("close", &j, rep, sizeof rep) == READER_PARSE_JOB, "parse close");
    s = push(RF_SRC_CDC, RF_OP_READER, 0u, 0u, 0u, &j);
    drain(4);
    CHECK(rsp_of(RF_SRC_CDC, s)->rc == RF_RC_OK && j.out_len == 14u && !memcmp(j.out, "ok mode=idle\r\n", 14u),
          "reader close without an emulation: mode=idle");

    /* open while a sniff session and another source's PN532 continuation run: both end */
    g_sniff_start_rc = (int32_t)RF_RC_OK;
    s = push(RF_SRC_I2C, RF_OP_SNIFF_START, 5u, 0u, 0u, 0);
    drain(2);
    CHECK(slot().c0_state == RF_C0_SNIFF, "sniff runs");
    CHECK(reader_cmd_parse("open force", &j, rep, sizeof rep) == READER_PARSE_JOB && j.force, "parse open force");
    j.owner_ok = 1u;
    const unsigned sstop0 = g_sniff_stops;
    s = push(RF_SRC_CDC, RF_OP_READER, 0u, 0u, 0u, &j);
    drain(4);
    CHECK(rsp_of(RF_SRC_CDC, s)->rc == RF_RC_OK && g_sniff_stops == sstop0 + 1u && !g_sniff_active &&
              slot().c0_state == RF_C0_READER && frd.last_owner_ok == 1u, "open stopped the sniff session");
    g_card = false;
    const uint16_t sp = push(RF_SRC_UART, RF_OP_PN532, 0u, 0u, 0u, &g_job_u);
    (void)rf_dispatch_iter();
    pop_all();
    CHECK(slot().c0_state == RF_C0_CONT && !rsp_of(RF_SRC_UART, sp), "a UART continuation runs (it took the field)");
    const unsigned fin0 = rf_dispatch_stats()->cont_finished;
    CHECK(reader_cmd_parse("open", &j, rep, sizeof rep) == READER_PARSE_JOB, "parse open");
    j.owner_ok = 1u;
    s = push(RF_SRC_CDC, RF_OP_READER, 0u, 0u, 0u, &j);
    drain(8);
    r = rsp_of(RF_SRC_UART, sp);
    CHECK(r && r->rc == 3 && g_pn_out_u[1] == 0x4B && g_pn_out_u[2] == 0u &&
              rf_dispatch_stats()->cont_finished == fin0 + 1u, "open ended the continuation with NbTg 0");
    CHECK(rsp_of(RF_SRC_CDC, s)->rc == RF_RC_OK && slot().c0_state == RF_C0_READER, "then the session is open");

    /* poll (field on), then the console close: rx_len 1, the session's field off */
    CHECK(reader_cmd_parse("poll", &j, rep, sizeof rep) == READER_PARSE_JOB, "parse poll");
    s = push(RF_SRC_CDC, RF_OP_READER, 0u, 0u, 0u, &j);
    drain(4);
    CHECK(g_field_on && g_field_proto == RF_RD_14A, "poll: field on");
    s = push(RF_SRC_CDC, RF_OP_READER, 0u, 0u, 0u, (void *)0);
    drain(4);
    r = rsp_of(RF_SRC_CDC, s);
    CHECK(r && r->rc == RF_RC_OK && r->rx_len == 1u && frd.closes == 1u && !g_field_on &&
              slot().c0_state == RF_C0_IDLE, "close of the open session: rx_len 1, field off, idle");

    /* A torn slot fails before the personality engine can turn the old field off. */
    CHECK(reader_cmd_parse("open", &j, rep, sizeof rep) == READER_PARSE_JOB, "open before failed tag start");
    j.owner_ok = 1u;
    (void)push(RF_SRC_CDC, RF_OP_READER, 0u, 0u, 0u, &j);
    drain(4);
    CHECK(reader_cmd_parse("poll", &j, rep, sizeof rep) == READER_PARSE_JOB, "poll before failed tag start");
    (void)push(RF_SRC_CDC, RF_OP_READER, 0u, 0u, 0u, &j);
    drain(4);
    CHECK(g_field_on && slot().c0_state == RF_C0_READER, "console owns a live field");
    g_slot_torn = true;
    (void)push(RF_SRC_I2C, RF_OP_TAG_START, 0x0202u, 0u, 0x1000u, g_staging);
    drain(4);
    CHECK(slot().nfc_status == RM_ST_NOTEXEC && slot().c0_state == RF_C0_IDLE && !g_pers_running && !g_field_on,
          "a rejected tag takeover releases the console field");
    g_slot_torn = false;

    /* a step aborted before it runs: ABORTED, the step never called */
    CHECK(reader_cmd_parse("open", &j, rep, sizeof rep) == READER_PARSE_JOB, "parse open");
    const unsigned st0 = frd.steps;
    s = push(RF_SRC_CDC, RF_OP_READER, 0u, 0u, 0u, &j);
    rf_mb_abort_upto(RF_SRC_CDC, s);
    drain(4);
    CHECK(rsp_of(RF_SRC_CDC, s)->rc == RF_RC_ABORTED && frd.steps == st0 && slot().c0_state == RF_C0_IDLE,
          "aborted open: not run");
    /* the backend's abort inside a step (rf_dispatch_cur_aborted: the request's own seq) */
    CHECK(reader_cmd_parse("open", &j, rep, sizeof rep) == READER_PARSE_JOB, "parse open");
    s = push(RF_SRC_CDC, RF_OP_READER, 0u, 0u, 0u, &j);
    drain(4);
    CHECK(rsp_of(RF_SRC_CDC, s)->rc == RF_RC_OK, "open again");
    CHECK(reader_cmd_parse("vinv", &j, rep, sizeof rep) == READER_PARSE_JOB, "parse vinv (scripted ABORTED)");
    s = push(RF_SRC_CDC, RF_OP_READER, 0u, 0u, 0u, &j);
    drain(4);
    r = rsp_of(RF_SRC_CDC, s);
    CHECK(r && r->rc == RF_RC_ABORTED && r->rx_len == 0u, "a step's ABORTED: rx_len 0");
#else
    /* built without RF2040_READER_CMD: rejected from CDC too */
    s = push(RF_SRC_CDC, RF_OP_READER, 0u, 0u, 0u, &j);
    drain(4);
    r = rsp_of(RF_SRC_CDC, s);
    CHECK(r && r->rc == RF_RC_REJECTED && slot().c0_state == RF_C0_IDLE, "READER without RF2040_READER_CMD: rejected");
#endif
    check_all_answered("reader");
    CHECK(rf_mb_inflight() == 0u, "nothing in flight");
}

int main(void)
{
    test_every_op();
    test_reader();
    test_abort();
    test_long_holds();
    test_alarm_check();
    test_pn_handoff();
    test_pn_field_ownership();
    test_continuation();
    test_flash_lane();
    test_tick_alarm();
    test_watchdog();
    test_wd_rule();
    test_boot();
    test_epwrite_busy();
    test_may_sleep();
    test_pthread();
    CHECK(g_irq_errors == 0, "IRQ save/restore balanced");
    printf("fwtest_dispatch: %d checks, %d failures\n", g_checks, g_fail);
    return g_fail ? EXIT_FAILURE : EXIT_SUCCESS;
}

// SPDX-License-Identifier: MIT
/* core1 host loop (docs/m3-design.md §3.4; M3-S1b). See rf_core1.h. */
#include "rf_core1.h"

#include "rf_app_cfg.h"
#include "rf_app_hooks.h"
#include "rf_status.h"
#include "rf_log.h"
#include "rf_pers.h"
#include "pn532_cmd.h"
#include "pn532_glue.h"
#include "hal/rf_leds.h"
#include "pico/stdlib.h"   /* time_us_32 / time_us_64 (target and host mock) */
#include "rf_flash_allow.h"   /* rf_fa_ms: the 2^32-ms clock of the start gate and the watchdog rule */

#if defined(RF_FIRMWARE)
#include "hardware/timer.h"
#include "hardware/irq.h"
#include "hardware/structs/timer.h"
#include "hardware/watchdog.h"
#include "hardware/structs/scb.h"
#include "hardware/sync.h"
#define C1_WFE()  __wfe()
#define C1_FEED() watchdog_update()
#else
void rf_core1_host_wfe(void);       /* fwtest: core1's sleep */
void rf_core1_host_feed(void);      /* fwtest: the watchdog model */
extern volatile bool rf_core1_host_stop;
#define C1_WFE()  rf_core1_host_wfe()
#define C1_FEED() rf_core1_host_feed()
#endif

rf_core1_boot_args_t rf_core1_boot_args;

static rm_t s_rm;
static uint8_t s_staging[RM_WINDOW_LEN] __attribute__((aligned(4)));   /* window / EpWrite / TAG_START image */
static pn532_t s_tun_pn;
static pn532_i2c_t s_tun;
static volatile uint8_t s_tick;
static rf_wd_t s_wd;
static rf_core1_stats_t S;
static uint8_t s_lb[RF_APP_LOG_DRAIN_MAX];
static uint32_t s_lb_n, s_lb_off;
static uint16_t s_boot_seq;
static uint8_t s_boot_state;        /* 0 not posted, 1 STORE_BOOT outstanding, 2 done */
#if RF2040_READER_CMD
static bool s_boot_restart;         /* rf_core1_boot_restart: boot_autostart owed (rf_core1_step runs it) */
#endif
static bool s_storage_ready;
/* M3-S5 (§7.1): responses popped inside rf_core1_wait that are not USB ones, handled by the next step in
 * pop order (the wait runs inside tud_task, nested in rf_hook_usb_task: the regmap / host sessions are not
 * re-entered from there). Depth: every response core1 can have outstanding (rf_mb_req_push refuses a
 * post beyond RF_MB_RSP_DEPTH unpopped). */
static rf_rsp_t s_defer[RF_MB_RSP_DEPTH];
static uint32_t s_defer_head, s_defer_n;
static volatile bool s_fat_sync;    /* a FAT-reading post waits for the MSC flush (be_post) */
static uint32_t s_fat_gen;          /* I2C FILE_PROGRAMs answered OK (the MSC media-changed report) */
static volatile uint32_t s_fed_us;   /* finding 6 (§15.20): time_us_32() of the last watchdog feed */
static rf_mb_lend_t s_fat_fence;    /* the last FAT op be_post posted (I2C seq), until seq_done passes it;
                                     * released when its (or a later) I2C response is routed, as the regmap
                                     * releases its lends, so it never compares across a seq wrap */

/* ---------------------------------------------------------------- rm_backend_t (§5.3, §15.6) */
/* M3-S5 (§7.1 "coherence with core0 FAT reads", §7.3 step 1): a request that makes core0 read or write
 * the FAT volume (TAG_START / SLOT_LOAD in a FILE mode 0x04tt, FILE_PROGRAM, FAT_FORMAT) is held while
 * the MSC cache has host writes not yet posted (status msc_dirty, written by usb_msc on this core): post
 * returns false (the regmap keeps the trigger and retries at the next rm_thread_poll) and s_fat_sync
 * asks usb_msc to post its flushes now. Flushes travel in the flash lane, which core0 drains first, so
 * once they are posted core0 sees the host's writes before this request (as built, D-S5.4: the hold
 * kept core1 spinning on rm_thread_poll, bounded by the flash-allowed gate, at most ~2 s; final-review
 * fix 5, §15.20: core1 now sleeps in __wfe while the regmap is quiet, rf_core1_may_sleep).
 * Final-review fix 4 (§15.20): the tag-off sniff start (Shortcut 0x0006) reads ISO14A/MF1_4B1K.BIN from
 * the volume (sniff14a.c tagoff_start), so it is a FAT op too (flush first, D-S5.10 fence); a dirty cache
 * made that read fail and the sniff fell back to the default card silently. */
static bool fat_op(const rf_req_t *rq)
{
    switch (rq->op) {
    case RF_OP_TAG_START: return (rq->a[0] >> 8) == 0x04u;
    case RF_OP_SLOT_LOAD: return (rq->a[1] >> 8) == 0x04u;
    case RF_OP_SNIFF_START: return rq->a[0] == RM_SC_TAGOFFSNIFF;
    case RF_OP_FILE_PROGRAM:
    case RF_OP_FAT_FORMAT: return true;
    default: return false;
    }
}
/* Review fix (D-S5.10, FAT op fence): once posted, a FAT op stays "in flight" for usb_msc until core0
 * has completed it (seq_done[I2C] >= its seq, rf_core1_fat_busy): meanwhile tud_msc_write10_cb fills no
 * cache buffer from flash (it stalls as with both buffers busy). A buffer filled from the pre-patch flash
 * would otherwise roll back a FILE_PROGRAM at its next flush, and a host write landing in the cache
 * would set msc_dirty again and make core0 refuse the request it was ordered for (0x0040). */
static bool be_post(void *ctx, rf_lane_t l, const rf_req_t *rq)
{
    (void)ctx;
    const bool fat = fat_op(rq);
    if (fat) {
        rf_status_slot_t sl;
        rf_status_get(&sl);
        if (sl.msc_dirty != 0u) {
            s_fat_sync = true;
            S.fat_holds++;
            return false;
        }
    }
    if (!rf_mb_req_push(l, rq)) return false;
    if (fat) rf_mb_lend(&s_fat_fence, rq->seq);   /* the regmap posts on RF_SRC_I2C only */
    return true;
}
static bool be_busy_post(void *ctx, uint16_t seq, uint8_t ep) { (void)ctx; return rf_status_busy_post(seq, ep); }
static void be_busy_undo(void *ctx, uint16_t seq) { (void)ctx; rf_status_busy_undo(seq); }
static void be_local(void *ctx, uint16_t st, uint16_t rx_len) { (void)ctx; rf_status_publish(st, rx_len); }
static void be_clear(void *ctx) { (void)ctx; rf_status_clear(); }
static const rf_pers_desc_t *be_lookup(void *ctx, uint16_t mode, uint16_t rfc, rf_pers_desc_t *d)
{
    (void)ctx;
    return rf_pers_lookup(mode, rfc, d) ? d : (const rf_pers_desc_t *)0;
}
static uint16_t be_next_seq(void *ctx) { (void)ctx; return rf_mb_next_seq(RF_SRC_I2C); }
static void be_abort_upto(void *ctx, uint16_t seq) { (void)ctx; rf_mb_abort_upto(RF_SRC_I2C, seq); }
/* SettingsCtl 2 (reload the active record from flash) / 3 (defaults, RAM only) into the shadow */
static bool be_settings_ctl(void *ctx, uint8_t code, uint8_t shadow[RM_SET_LEN])
{
    (void)ctx;
    rf_settings_t s;
    if (code == 3u) {
        rf_settings_defaults(&s);
    } else if (code == 2u) {
        if (!rf_hook_settings_read(&s)) return false;
    } else {
        return false;
    }
    rf_settings_encode(&s, shadow);
    return true;
}
static uint16_t be_tunnel(void *ctx, const uint8_t *in, uint16_t n, uint8_t *out, uint16_t out_max)
{
    (void)ctx;
    return pn532_i2c_local(&s_tun, in, n, out, out_max);
}
/* §4.1 rule 6: flash-lane posts (EpWrite 1, SettingsCtl 1) wait while this is false (M3-S2 hook; M3-S5's
 * usb_msc_flash_allowed replaces the default) */
/* core1's ms clock (M3-S2 review fix): the start gate (rf_fa_allowed) and the watchdog rule (rf_wd_live)
 * compare "(uint32_t)(now_ms - t)", which is wrap-safe only for a clock that wraps at 2^32 ms;
 * time_us_32() / 1000 wraps at 4294967 ms (every 71.6 min with the us timer) and closed the gate for 2 s
 * after each wrap. The ms come from a 64-bit us count: seeded from time_us_64() at init (the clock
 * rf_hook_usb_init seeds the gate with) and advanced by the now_us every step passes (a step that goes
 * back in time, as a host harness may pass, adds nothing; on the target core1 steps far more often than
 * every 2^31 us). */
static uint64_t s_now_us64;
static uint32_t s_now_us32, s_now_ms;
static void c1_clock_seed(void)
{
    s_now_us64 = time_us_64();
    s_now_us32 = (uint32_t)s_now_us64;
    s_now_ms = rf_fa_ms(s_now_us64);
}
static void c1_clock_step(uint32_t now_us)
{
    const int32_t d = (int32_t)(now_us - s_now_us32);
    if (d > 0) {
        s_now_us64 += (uint32_t)d;
        s_now_us32 = now_us;
        s_now_ms = rf_fa_ms(s_now_us64);
    }
}
static bool be_flash_allowed(void *ctx) { (void)ctx; return rf_hook_flash_allowed(s_now_ms); }
static const rm_backend_t s_be = {
    .post = be_post, .busy_post = be_busy_post, .busy_undo = be_busy_undo, .status_local = be_local,
    .status_clear = be_clear, .lookup = be_lookup, .next_seq = be_next_seq, .abort_upto = be_abort_upto,
    .flash_allowed = be_flash_allowed,
    .settings_ctl = be_settings_ctl, .tunnel_local = be_tunnel,
};

rm_t *rf_core1_rm(void) { return &s_rm; }
bool rf_core1_storage_ready(void) { return s_storage_ready; }
bool rf_core1_fat_sync_take(void)
{
    const bool w = s_fat_sync;
    s_fat_sync = false;
    return w;
}
uint32_t rf_core1_fat_gen(void) { return s_fat_gen; }
bool rf_core1_fat_busy(void)
{
    rf_status_slot_t sl;
    rf_status_get(&sl);
    return !rf_status_lend_free(&sl, RF_SRC_I2C, &s_fat_fence);
}
const rf_core1_stats_t *rf_core1_stats(void) { return &S; }

/* ---------------------------------------------------------------- watchdog rule */
void rf_wd_init(rf_wd_t *w, uint32_t heartbeat0, uint32_t now_ms)
{
    w->hb = heartbeat0;
    w->hb_ms = now_ms;
    w->out_ms = now_ms;
    w->out = false;
}

bool rf_wd_live(rf_wd_t *w, const rf_status_slot_t *s, bool lanes_empty, bool outstanding, uint32_t now_ms)
{
    if (s->heartbeat0 != w->hb) {
        w->hb = s->heartbeat0;
        w->hb_ms = now_ms;
    }
    if (outstanding && !w->out) {
        w->out_ms = now_ms;
    }
    w->out = outstanding;
    const bool beating = (uint32_t)(now_ms - w->hb_ms) <= RF_APP_WDT_LIVE_MS;
    const bool idle_ok = s->c0_idle != 0u && lanes_empty &&
                         (!outstanding || (uint32_t)(now_ms - w->out_ms) <= RF_APP_WDT_LIVE_MS);
    return beating || idle_ok;
}

/* ---------------------------------------------------------------- boot sequence */
static void boot_post_store(void)
{
    rf_req_t rq;
    rq.op = RF_OP_STORE_BOOT;
    rq.src = (uint8_t)RF_SRC_BOOT;
    rq.seq = rf_mb_next_seq(RF_SRC_BOOT);
    rq.a[0] = rq.a[1] = rq.a[2] = 0u;
    rq.p = (void *)0;
    if (rf_mb_req_push(RF_LANE_FLASH, &rq)) {
        s_boot_seq = rq.seq;
        s_boot_state = 1u;
    }
}

static void rm_write16_(rm_cursor_t *c, uint16_t v)
{
    rm_write_at(&s_rm, c, (uint8_t)v);
    rm_write_at(&s_rm, c, (uint8_t)(v >> 8));
}

/* Boot Mode (settings): TagAddr + RFConfig (plain registers), then the Mode trigger, through a cursor of
 * its own, exactly as a host's writes. */
static void boot_autostart(void)
{
    const rf_settings_t *st = rf_core1_boot_args.settings;
    if (st == (const rf_settings_t *)0 || st->boot_mode == 0u) return;
    rm_cursor_t c = { RM_A_TAGADDR, 0u, 0u };
    rm_write16_(&c, st->boot_tag_addr);
    rm_write16_(&c, st->boot_rfconfig);
    rm_commit_at(&s_rm, &c, RM_A_TAGADDR, 4u);
    rm_cursor_t m = { RM_A_MODE, 0u, 0u };
    rm_write16_(&m, st->boot_mode);
    rm_commit_at(&s_rm, &m, RM_A_MODE, 2u);
    rm_thread_poll(&s_rm);
}

/* docs/reader-console.md §3 (the USB console's emulation restart rule): the same auto-start once the boot
 * sequence is done (before it, boot_rsp runs it anyway); usb_cdc.c checks the host-link lock. Decided here,
 * run by rf_core1_step after its responses (integration fix, docs/reader-console.md §9.3): the caller is a
 * response hook (usb_cdc_rsp), which is also reachable from rf_core1_wait inside a TinyUSB MSC callback, and
 * the regmap thread / settings path must not run from there (in the stack bound it was a false 736 B path). */
#if RF2040_READER_CMD
bool rf_core1_boot_restart(void)
{
    const rf_settings_t *st = rf_core1_boot_args.settings;
    if (s_boot_state != 2u || st == (const rf_settings_t *)0 || st->boot_mode == 0u) return false;
    s_boot_restart = true;
    return true;
}
#endif

static bool is_boot_rsp(const rf_rsp_t *rs)
{
    return rs->src == (uint8_t)RF_SRC_BOOT && s_boot_state == 1u && rs->seq == s_boot_seq &&
           rs->op == (uint8_t)RF_OP_STORE_BOOT;
}

static void boot_rsp(const rf_rsp_t *rs)
{
    s_boot_state = 2u;
    s_storage_ready = rs->rc == (int32_t)RF_RC_OK;
    boot_autostart();
}

/* One popped response (rf_core1_step): I2C -> the regmap thread; the boot sequence's STORE_BOOT; other
 * RF_SRC_BOOT responses (M3-S5: usb_msc's FAT_FLUSH / FAT_FORMAT, D-S5.1) and RF_SRC_CDC -> usb_app
 * (rf_hook_cdc_rsp); RF_SRC_UART -> host_link (rf_hook_host_rsp). */
static void rsp_route(const rf_rsp_t *rs)
{
    S.rsp++;
    if (rs->src == (uint8_t)RF_SRC_I2C) {
        if (rs->op == (uint8_t)RF_OP_FILE_PROGRAM && rs->rc == (int32_t)RF_RC_OK) s_fat_gen++;
        rf_mb_lend_release(&s_fat_fence, rs->seq);   /* D-S5.10: never stale across an I2C seq wrap */
        rm_thread_complete(&s_rm, rs);
    } else if (rs->src == (uint8_t)RF_SRC_BOOT) {
        if (is_boot_rsp(rs)) boot_rsp(rs);
        else (void)rf_hook_cdc_rsp(rs);
    } else {
        (void)rf_hook_host_rsp(rs);
    }
}

/* ---------------------------------------------------------------- loop */
/* the tick's watchdog rule (rf_core1_step and rf_core1_wait): at most one feed per tick */
static void tick_service(void)
{
    s_tick = 0u;
    S.ticks++;
    rf_status_slot_t sl;
    rf_status_get(&sl);
    const bool empty = rf_mb_req_count(RF_LANE_FLASH) == 0u && rf_mb_req_count(RF_LANE_REQ) == 0u;
    if (rf_wd_live(&s_wd, &sl, empty, rf_mb_inflight() != 0u, s_now_ms)) {
        C1_FEED();
        s_fed_us = time_us_32();
        S.feeds++;
    } else {
        S.starve++;
    }
}

void RF_RAMFUNC(rf_core1_tick)(void)
{
    s_tick = 1u;
}

void rf_core1_init(void)
{
    rm_init(&s_rm, s_staging, &s_be, (void *)0);
    pn532_i2c_init(&s_tun, &s_tun_pn, &s_rm);
    const rf_settings_t *st = rf_core1_boot_args.settings;
    if (st != (const rf_settings_t *)0) {
        uint8_t rec[RM_SET_LEN];
        rf_settings_encode(st, rec);
        rm_settings_set(&s_rm, rec);
    }
    rf_status_slot_t sl;
    rf_status_get(&sl);
    c1_clock_seed();
    rf_wd_init(&s_wd, sl.heartbeat0, s_now_ms);
    s_fed_us = time_us_32();
    s_lb_n = s_lb_off = 0u;
    s_boot_state = 0u;
#if RF2040_READER_CMD
    s_boot_restart = false;
#endif
    s_storage_ready = false;
    s_defer_head = s_defer_n = 0u;
    s_fat_sync = false;
    s_fat_gen = 0u;
    rf_mb_lend(&s_fat_fence, 0u);
    /* M3-S4: host_link_init first: its rf_host_detect_boot drives the I2C pins as SIO inputs for the
     * strap sampling, so the I2C slave claims them after it; host_link_poll disables the slave again when
     * the lock is not I2C (§6.5) */
    rf_hook_host_init(st);             /* M3-S4: host_link_init (src/host/host_link.c) */
    rf_hook_i2c_init(&s_rm);           /* M3-S3 i2c_slave: after the detection, which gpio_inits the I2C
                                          pins (§2.5 order; §15.10) */
    rf_hook_usb_init();                /* M3-S5: usb_app_init (src/host/usb_app.c) */
    rf_leds_brightness(st ? st->led_level : RF_SET_LED_DEFAULT);
    if (st && st->led_mode && st->led_mode <= RF_LED_RAINBOW + 1u) {
        rf_leds_set_speed(st->led_speed);
        rf_leds_effect((rf_led_effect_t)(st->led_mode - 1u), st->led_rgb[0], st->led_rgb[1], st->led_rgb[2]);
    } else {
        rf_leds_selftest_start();
    }
    boot_post_store();
}

bool rf_core1_step(uint32_t now_us)
{
    bool work = false;
    S.steps++;
    c1_clock_step(now_us);
    rf_hook_usb_task();
    rf_hook_i2c_poll();                /* M3-S3: a deferred I2C STOP commit (i2c_slave.h) */
    rm_thread_poll(&s_rm);
    rf_hook_host_poll(now_us);
    rf_rsp_t rs;
    while (s_defer_n != 0u) {          /* popped inside rf_core1_wait: they come first (pop order) */
        work = true;
        rs = s_defer[s_defer_head];
        s_defer_head = (s_defer_head + 1u) % RF_MB_RSP_DEPTH;
        s_defer_n--;
        rsp_route(&rs);
    }
    while (rf_mb_rsp_pop(&rs)) {
        work = true;
        rsp_route(&rs);
    }
#if RF2040_READER_CMD
    if (s_boot_restart) {              /* rf_core1_boot_restart (a response hook decided it) */
        s_boot_restart = false;
        work = true;
        boot_autostart();
    }
#endif
    if (work) rm_thread_poll(&s_rm);   /* triggers held behind the completed work */
    rf_leds_step(now_us);
    rf_log_service();
    if (s_lb_off == s_lb_n && rf_hook_log_sink_on()) {   /* §6.6: off -> the rings keep it for the LogPort */
        s_lb_n = rf_log_drain(s_lb, RF_APP_LOG_DRAIN_MAX);
        s_lb_off = 0u;
    }
    if (s_lb_off < s_lb_n) {
        const uint32_t k = rf_hook_log_sink(&s_lb[s_lb_off], s_lb_n - s_lb_off);
        s_lb_off += k;
        S.log_bytes += k;
        if (k != 0u) work = true;
    }
    if (s_tick) tick_service();
    return work;
}

uint32_t rf_core1_fed_us(void) { return s_fed_us; }

bool rf_core1_may_sleep(void)
{
    return !s_tick && rf_mb_rsp_count() == 0u && s_defer_n == 0u && !s_fat_sync && rm_quiet(&s_rm);
}

/* M3-S5 (§7.1): a wait inside a TinyUSB MSC callback (write10 with no free cache buffer: one tick;
 * SYNCHRONIZE CACHE / eject: until the flushes are answered). Sleeps in WFE (ISRs, the tick and core0's
 * __sev wake it); each pass advances core1's clock, pops responses (RF_SRC_BOOT ones that are not the
 * boot sequence's go to usb_app at once, every other one is deferred to the next rf_core1_step) and runs
 * the tick's watchdog rule, so a wait of up to max_ticks keeps the feed policy. Returns done(ctx) (NULL:
 * false) once true, or false after max_ticks ticks. The rest of the step (I2C commit poll, regmap thread,
 * UART host, log drain) waits until the callback returns (as built, D-S5.5). */
bool rf_core1_wait(bool (*done)(void *ctx), void *ctx, uint32_t max_ticks)
{
    uint32_t ticks = 0u;
    S.waits++;
    for (;;) {
        if (done != (bool (*)(void *))0 && done(ctx)) return true;
        if (ticks >= max_ticks) return false;
        c1_clock_step(time_us_32());
        bool any = false;
        rf_rsp_t rs;
        while (s_defer_n < RF_MB_RSP_DEPTH && rf_mb_rsp_pop(&rs)) {
            any = true;
            if (rs.src == (uint8_t)RF_SRC_BOOT && !is_boot_rsp(&rs)) {
                S.rsp++;
                (void)rf_hook_cdc_rsp(&rs);
            } else {
                s_defer[(s_defer_head + s_defer_n) % RF_MB_RSP_DEPTH] = rs;
                s_defer_n++;
                S.deferred++;
            }
        }
        if (s_tick) {
            tick_service();
            ticks++;
            continue;
        }
        if (!any) C1_WFE();
    }
}

/* The timer matches equality only. A higher-priority IRQ can span the
 * deadline between a clock sample and the alarm store. Check after the
 * store: a disarmed alarm has fired and its IRQ is already pending. If
 * still armed and late, start a fresh period instead of waiting 2^32 us.
 * Inlined in the SRAM handler, callable with mock registers in host tests. */
_Static_assert(RF_APP_TICK_US > 0u && RF_APP_TICK_US <= INT32_MAX, "tick fits signed timer delta");
#if defined(RF_FIRMWARE)
static inline __attribute__((always_inline))
#endif
uint32_t rf_core1_arm_tick(volatile uint32_t *alarm, const volatile uint32_t *clock_us,
                           const volatile uint32_t *armed, uint32_t next)
{
    for (;;) {
        *alarm = next;
        const uint32_t now = *clock_us;
        if ((int32_t)(next - now) > 0 || (*armed & (1u << RF_APP_CORE1_ALARM_NUM)) == 0u) return next;
        next = now + RF_APP_TICK_US;
    }
}

#if defined(RF_FIRMWARE)
/* The 1 ms tick (S1 review fix, §15.7): a raw hardware alarm with rf2040's own SRAM handler, not an SDK
 * alarm pool, whose vector entry (alarm_pool_irq_handler, timer_time_us_64) runs from flash. The handler
 * touches only TIMER registers and the tick flag (check_ramfunc host root); the IRQ is enabled in
 * core1's NVIC only, at priority RF_APP_CORE1_TICK_PRIO (§1.2: below USBCTRL and the I2C slave). */
#define TICK_IRQ (TIMER_IRQ_0 + RF_APP_CORE1_ALARM_NUM)
static uint32_t s_tick_next;

void RF_RAMFUNC(rf_core1_tick_isr)(void)
{
    timer_hw->intr = 1u << RF_APP_CORE1_ALARM_NUM;              /* clear the latched match */
    s_tick_next = rf_core1_arm_tick(&timer_hw->alarm[RF_APP_CORE1_ALARM_NUM], &timer_hw->timerawl,
                                  &timer_hw->armed, s_tick_next + RF_APP_TICK_US);
    rf_core1_tick();
}

static void tick_start(void)
{
    hardware_alarm_claim(RF_APP_CORE1_ALARM_NUM);              /* panics if taken: core0 never uses it */
    irq_set_exclusive_handler(TICK_IRQ, rf_core1_tick_isr);
    irq_set_priority(TICK_IRQ, RF_APP_CORE1_TICK_PRIO);
    hw_set_bits(&timer_hw->inte, 1u << RF_APP_CORE1_ALARM_NUM);
    s_tick_next = rf_core1_arm_tick(&timer_hw->alarm[RF_APP_CORE1_ALARM_NUM], &timer_hw->timerawl,
                                  &timer_hw->armed, timer_hw->timerawl + RF_APP_TICK_US);
    irq_set_enabled(TICK_IRQ, true);                           /* this core's NVIC: core1 */
}

void rf_core1_main(void)
{
    rf_hook_core1_park_init();                      /* M3-S2: rf_flash_park_init (before any flash request) */
    scb_hw->scr |= M0PLUS_SCR_SEVONPEND_BITS;       /* any pending IRQ wakes __wfe (§1.2) */
    tick_start();
    rf_core1_init();
    for (;;) {
        if (!rf_core1_step(time_us_32()) && rf_core1_may_sleep()) C1_WFE();   /* fix 5 (§15.20) */
    }
}
#else
void rf_core1_main(void)
{
    rf_hook_core1_park_init();
    rf_core1_init();
    while (!rf_core1_host_stop) {
        if (!rf_core1_step(time_us_32()) && rf_core1_may_sleep()) C1_WFE();
    }
}
#endif

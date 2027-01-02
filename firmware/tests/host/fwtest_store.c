// SPDX-License-Identifier: MIT
/* fwtest_store (docs/m3-design.md §11 S2 "done when", §12.2; M3-S2): EpWrite, settings and a journalled
 * FAT block-0 flush round-trip through the REAL runtime and the REAL storage backend, with a simulated
 * power cut at EVERY flash step.
 *
 * Linked for real: rf_dispatch.c, rf_core1.c (+ regmap, status slot, mailbox, log, settings codec,
 * flash logs, fat12, personality table: M3_PURE), and the S2 modules rf_store.c, rf_flash.c,
 * rf_flash_park.c (RF_APP_FLASH_PARK = 0: the SDK-lockout fallback path of the park init), rf_tagstore.c,
 * rf_settings_flash.c, rf_arena.c, rf_flash_allow.c. Mocked: the RF layer and the personality runtime
 * (a session is a flag), pico/flash.h (flash_safe_execute calls the callback with "core1 parked" set),
 * hardware/flash.h: flash_range_erase / flash_range_program over a 2 MB NOR model (erase -> 0xFF,
 * program ANDs bytes in) that can CUT POWER inside its k-th call after b bytes (an interrupted erase
 * leaves the first b bytes erased and the rest unchanged; an interrupted program leaves the first b bytes
 * programmed); after a cut every later flash call does nothing (no power) until the next power-on, and
 * every RAM module is re-initialised ("reboot": core0 boot incl. rf_settings_load, core1 init,
 * STORE_BOOT through the dispatcher).
 *
 * Proves:
 *   1. §4.1 rules: the start gate (no write before core1's park init), the lane gate (no write outside a
 *      dispatcher flash op, none with IRQs masked), SRAM-only sources, retries on a lockout (2 retries,
 *      then RF_FL_LOCKOUT, nothing written), every flash primitive inside flash_safe_execute, verify
 *      failures reported; the §4.1 log wrappers.
 *   2. §4.1 rule 6 start gate on core1: EpWrite 1 / SettingsCtl 1 wait (BUSY on, nothing posted) until
 *      the flash-allowed predicate (rf_flash_allow.h, default: 2 s after core1 init) is true.
 *   3. EpWrite (regmap TagAddr + window + EpWrite 1 -> SLOT_PROGRAM -> slot + commit record) and EpWrite 2
 *      (-> SLOT_LOAD -> window) round trip; a cut at every step (incl. a commit-log rollover): after the
 *      reboot the slot reads the old or the new image with status OK, or TORN (EpWrite 2 and TAG_START
 *      answer 0x0040, no session); never "OK" for other data; another slot keeps its data and is never
 *      TORN; a retry of the EpWrite heals the slot.
 *   4. Settings (regmap shadow + SettingsCtl 1 -> SETTINGS_SAVE): round trip (shadow sealed with the new
 *      seq, reload / reboot load it); a cut at every step: the reboot loads the old or the new record,
 *      never the defaults, the next save goes to the other copy and wins.
 *   5. Journalled block-0 flush (RF_OP_FAT_FLUSH sector 0): round trip; a cut at every step: after the
 *      reboot (STORE_BOOT replay) block 0 is the new image iff its journal record was committed, the old
 *      one otherwise, the volume stays valid and is never reformatted; a second cut inside the boot
 *      replay is replayed at the next boot; a direct (non-block-0) sector flush; FAT_FORMAT.
 *      test_review_fixes (e), M3-S5: FILE_PROGRAM over a journalled block with a replay armed for another
 *      block (the replay is applied before the record's block is read into the arena).
 *      test_format_replay (final-review fix 3, §15.20): FAT_FORMAT with a replay armed for another block:
 *      the replay is applied before the formatted image is built in the arena (it overwrote it before).
 *   7. test_wd_pace (final-review finding 6, §15.20): the longest STORE_BOOT at the datasheet worst flash
 *      times (3.86 s of back-to-back ops) with core1 running only between dispatcher iterations and in
 *      core0's waits: the watchdog feed gap stays <= RF_APP_WDT_PACE_MS + one op + the wait bound.
 *   6. STORE_BOOT on a blank / stale flash: stale logs erased, the volume formatted through
 *      the journal; a cut at every step of that first boot recovers at the next boot (§4.1 rules 7, 8).
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pico/stdlib.h"
#include "pico/flash.h"
#include "hardware/flash.h"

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
#include "rf_flash.h"
#include "rf_flash_park.h"
#include "rf_flash_allow.h"
#include "rf_store.h"
#include "rf_arena.h"
#include "rf_tagstore.h"
#include "nfcstatus.h"
#include "regmap.h"
#include "fat12.h"
#include "hal/rf_leds.h"

int g_irq_depth, g_irq_errors;   /* hardware/sync.h mock */

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 60) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

/* ---------------------------------------------------------------- clock / core hooks */
static uint64_t g_now = 1000u;   /* the 64-bit us timer (time_us_32 = its low word, as on the RP2040) */
uint32_t time_us_32(void) { return (uint32_t)g_now; }
uint64_t time_us_64(void) { return g_now; }
/* finding 6 (§15.20): flash op times (datasheet worst: erase 400 ms, page 3 ms) and the watchdog's view */
static uint32_t g_erase_us, g_page_us;
static uint64_t g_last_feed, g_max_feed_gap;
static bool g_c1_runs_in_wait;       /* core1 runs while core0 busy-waits (false: a hung core1) */
static void c1_catchup(uint64_t from, uint64_t to);
void busy_wait_us_32(uint32_t us)
{
    const uint64_t t0 = g_now;
    g_now += us;
    if (g_c1_runs_in_wait) c1_catchup(t0, g_now);
}
bool rf_dispatch_host_alarm_armed(void) { return false; }
void rf_dispatch_host_wfe(void) {}
void rf_core1_host_wfe(void) {}
void rf_core1_host_feed(void)
{
    if (g_now - g_last_feed > g_max_feed_gap) g_max_feed_gap = g_now - g_last_feed;
    g_last_feed = g_now;
}
volatile bool rf_core1_host_stop;

/* ---------------------------------------------------------------- flash model (2 MB NOR) */
static uint8_t g_fl[RF_FLASH_SIZE_MIN];
uint8_t *rf_flash_host_mem = g_fl;
static bool g_masked;
bool rf_flash_host_masked(void) { return g_masked; }

static struct {
    uint32_t prims;        /* flash_range_* calls since the last reset */
    uint32_t cut_at;       /* 1-based primitive that loses power (0 = none) */
    uint32_t cut_bytes;
    bool dead, cut_hit;
    uint32_t outside;      /* primitives outside flash_safe_execute */
    uint32_t bad_src;      /* program sources inside the flash model */
    int32_t stuck_off;     /* a bit-0-stuck-at-1 byte (verify failure), -1 none */
} M;

/* heartbeat0 seen by each primitive since the last reset (the dispatcher beats once per iteration, so
 * only a change BETWEEN the primitives of one op proves the store's own beats, §3.3) */
static uint32_t g_prim_hb[16];
static uint32_t prim_hb_now(void)
{
    rf_status_slot_t sl;
    rf_status_get(&sl);
    return sl.heartbeat0;
}

static void model_reset_counters(void)
{
    M.prims = 0u;
    M.cut_at = 0u;
    M.cut_bytes = 0u;
    M.dead = M.cut_hit = false;
}

void flash_range_erase(uint32_t off, size_t count)
{
    if (!mock_flash_parked) M.outside++;
    CHECK(off % FLASH_SECTOR_SIZE == 0u && count == FLASH_SECTOR_SIZE && off + count <= sizeof g_fl,
          "erase %06x +%zu", off, count);
    if (M.dead) return;
    if (M.prims < 16u) g_prim_hb[M.prims] = prim_hb_now();
    M.prims++;
    g_now += g_erase_us;
    size_t n = count;
    if (M.cut_at != 0u && M.prims == M.cut_at) {
        n = M.cut_bytes < count ? M.cut_bytes : count;
        M.dead = M.cut_hit = true;
    }
    memset(g_fl + off, 0xFF, n);
}

void flash_range_program(uint32_t off, const uint8_t *data, size_t count)
{
    if (!mock_flash_parked) M.outside++;
    if (data >= g_fl && data < g_fl + sizeof g_fl) M.bad_src++;
    CHECK(off % FLASH_PAGE_SIZE == 0u && count % FLASH_PAGE_SIZE == 0u && off + count <= sizeof g_fl,
          "program %06x +%zu", off, count);
    if (M.dead) return;
    if (M.prims < 16u) g_prim_hb[M.prims] = prim_hb_now();
    M.prims++;
    g_now += (uint64_t)g_page_us * (count / FLASH_PAGE_SIZE);
    size_t n = count;
    if (M.cut_at != 0u && M.prims == M.cut_at) {
        n = M.cut_bytes < count ? M.cut_bytes : count;
        M.dead = M.cut_hit = true;
    }
    for (size_t i = 0; i < n; i++) {
        uint8_t v = data[i];
        if (M.stuck_off >= 0 && off + i == (uint32_t)M.stuck_off) v |= 1u;
        g_fl[off + i] &= v;
    }
}

/* ---------------------------------------------------------------- RF layer / personality mocks */
static unsigned g_pers_start;
static bool g_pers_running;
void rf_reader_defer_probes(bool defer) { (void)defer; }
void rf_reader_set_cancel(bool (*cancel)(void)) { (void)cancel; }
rf_status_t rf_reader_field(rf_rd_proto_t p, bool on) { (void)p; (void)on; return RF_OK; }
rf_status_t rf_reader_xfer(const rf_xfer_job_t *j, rf_xfer_out_t *o)
{
    (void)j;
    memset(o, 0, sizeof *o);
    return RF_NORESP;
}
void rf_field_off(void) {}
void rf_load_off(void) {}
rf_status_t rf_pers_start(const rf_pers_desc_t *d, const uint8_t *img, uint32_t len)
{
    (void)d; (void)img; (void)len;
    g_pers_start++;
    g_pers_running = true;
    return RF_OK;
}
rf_status_t rf_pers_run(uint32_t chunk_us, rf_pers_stats_t *acc)
{
    (void)acc;
    g_now += chunk_us / 100u;
    return RF_OK;
}
void rf_pers_stop(void) { g_pers_running = false; }
rf_status_t rf_pers_resume(void) { g_pers_running = true; return RF_OK; }
uint32_t rf_pers_export(uint8_t *img, uint32_t max) { (void)img; (void)max; return 0u; }
rf_pers_kind_t rf_pers_loaded(void) { return RF_PERS_NONE; }
bool rf_pers_running(void) { return g_pers_running; }
void rf_pers_set_cal_cancel(bool (*cancel)(void)) { (void)cancel; }
void rf_leds_set_speed(uint8_t percent) { (void)percent; }
void rf_leds_effect(rf_led_effect_t effect, uint8_t r, uint8_t g, uint8_t b)
{
    (void)effect; (void)r; (void)g; (void)b;
}
void rf_leds_selftest_start(void) {}
void rf_leds_brightness(uint8_t level) { (void)level; }
bool rf_leds_step(uint32_t now_us) { (void)now_us; return false; }

/* ---------------------------------------------------------------- slice hooks of later slices */
/* rf_hook_file_read: the real one (rf_store.c, M3-S5) */
int32_t rf_hook_mf1_exec(rf_mf1_job_t *j, uint16_t *nfc_status, uint16_t *rx_len)
{
    (void)j; *nfc_status = 0u; *rx_len = 0u;
    return (int32_t)RF_RC_REJECTED;
}
const void *rf_hook_pn532_be(void **ctx) { *ctx = (void *)0; return (const void *)0; }
int32_t rf_hook_sniff_start(const rf_req_t *rq) { (void)rq; return (int32_t)RF_RC_REJECTED; }
void rf_hook_sniff_stop(void) {}
bool rf_hook_sniff_active(void) { return false; }
void rf_hook_sniff_step(uint32_t chunk_us) { (void)chunk_us; }
uint32_t rf_hook_stats_c0(void *dst, uint32_t max) { (void)dst; (void)max; return 0u; }   /* M3-S7c /stats (rf_stats_c0.c in the app) */
void rf_hook_i2c_init(void *rm) { (void)rm; }
void rf_hook_i2c_poll(void) {}
void rf_hook_host_init(const void *settings) { (void)settings; }
void rf_hook_host_poll(uint32_t now_us) { (void)now_us; }
bool rf_hook_host_rsp(const rf_rsp_t *rs) { (void)rs; return true; }
bool rf_hook_cdc_rsp(const rf_rsp_t *rs) { (void)rs; return true; }   /* M3-S5 (usb_app in the app) */
uint32_t rf_hook_log_sink(const uint8_t *b, uint32_t n) { (void)b; return n; }
bool rf_hook_log_sink_on(void) { return true; }
void rf_hook_usb_task(void) {}
/* the S2 start-gate default, as rf_app_hooks.c (the app's file is firmware-only); g_gate_force skips it */
static rf_fa_t g_fa;
static bool g_gate_force;
void rf_hook_usb_init(void) { rf_fa_init(&g_fa, rf_fa_ms(time_us_64())); }
bool rf_hook_flash_allowed(uint32_t now_ms) { return g_gate_force || rf_fa_allowed(&g_fa, now_ms); }
/* SettingsCtl 2 (core1): the same read-only XIP read as rf_app_hooks.c */
static const uint8_t *ro_ptr(void *ctx, uint32_t off) { (void)ctx; return g_fl + off; }
static const rf_fl_dev_t g_ro_dev = { ro_ptr, 0, 0, 0 };
bool rf_hook_settings_read(void *out)
{
    return rf_settings_load_dev(&g_ro_dev, (rf_settings_t *)out) != RF_SET_COPY_NONE;
}

/* ---------------------------------------------------------------- harness */
static rf_settings_t g_boot_settings;
static rf_rsp_t g_rsp;
static bool g_rsp_got;

/* core1's ticks and steps for the virtual ms in (from, to] (core1 running while core0 waits) */
static void c1_catchup(uint64_t from, uint64_t to)
{
    for (uint64_t t = from - from % 1000u + 1000u; t <= to; t += 1000u) {
        rf_core1_tick();
        (void)rf_core1_step((uint32_t)t);
    }
}

/* one core0 iteration + one core1 tick and step per virtual ms */
static void run(unsigned ms)
{
    for (unsigned i = 0; i < ms; i++) {
        (void)rf_dispatch_iter();
        rf_core1_tick();
        (void)rf_core1_step((uint32_t)g_now);
        g_now += 1000u;
    }
}

/* power on: RAM reset, core0 boot (settings load before core1), core1 init (park init, STORE_BOOT
 * posted), then run until the STORE_BOOT response */
static void power_on(void)
{
    M.dead = false;
    rf_mb_init();
    rf_status_init(-1);
    rf_log_reset();
    rf_dispatch_init();
    const rf_settings_t *st = rf_settings_load();
    g_boot_settings = *st;
    rf_core1_boot_args.settings = st;
    rf_core1_boot_args.usb_serial = "0011223344556677";
    rf_hook_core1_park_init();
    rf_core1_init();
    for (unsigned i = 0; i < 50u && rf_store_last_boot() != (const rf_store_boot_report_t *)0; i++) {
        run(1u);
        rf_status_slot_t sl;
        rf_status_get(&sl);
        if (sl.seq_done[RF_SRC_BOOT] != 0u) break;
    }
    run(3u);
}

static void rm_put(uint16_t a, const uint8_t *b, uint16_t n)
{
    rm_t *m = rf_core1_rm();
    rm_cursor_t c = { a, 0u, 0u };
    for (uint16_t i = 0; i < n; i++) rm_write_at(m, &c, b[i]);
    rm_commit_at(m, &c, a, n);
}
static void rm_put16(uint16_t a, uint16_t v)
{
    const uint8_t b[2] = { (uint8_t)v, (uint8_t)(v >> 8) };
    rm_put(a, b, 2u);
}
static void rm_put8(uint16_t a, uint8_t v) { rm_put(a, &v, 1u); }
/* a write through the I2C slave byte events (early BUSY, §5.10), as the M3-S3 ISR will feed them */
static void bus_put8(uint16_t a, uint8_t v)
{
    rm_t *m = rf_core1_rm();
    rm_isr_start(m);
    rm_isr_write_byte(m, (uint8_t)(a >> 8), true);
    rm_isr_write_byte(m, (uint8_t)a, false);
    rm_isr_write_byte(m, v, false);
    rm_isr_stop(m);
}
static uint8_t rm_get(uint16_t a)
{
    rm_cursor_t c = { a, 0u, 0u };
    return rm_read_at(rf_core1_rm(), &c);
}
static uint16_t rm_get16(uint16_t a) { return (uint16_t)(rm_get(a) | (rm_get((uint16_t)(a + 1u)) << 8)); }
static void rm_read(uint16_t a, uint8_t *b, uint16_t n)
{
    rm_cursor_t c = { a, 0u, 0u };
    for (uint16_t i = 0; i < n; i++) b[i] = rm_read_at(rf_core1_rm(), &c);
}
static uint16_t status_now(void) { return rm_get16(RM_A_NFCSTATUS); }
static void status_clear(void) { rm_put16(RM_A_NFCSTATUS, 0u); run(2u); }

/* until core1 has nothing pending, the lanes are empty and BUSY is off (bounded) */
static void settle(void)
{
    for (unsigned i = 0; i < 400u; i++) {
        run(1u);
        if (rm_idle(rf_core1_rm()) && rf_mb_req_count(RF_LANE_FLASH) == 0u &&
            rf_mb_req_count(RF_LANE_REQ) == 0u && rf_mb_inflight() == 0u && (status_now() & RM_ST_BUSY) == 0u)
            return;
    }
}

/* a request pushed as core1 would, answered without running core1 (the test pops the response) */
static int32_t direct(uint8_t op, uint32_t a0, void *p)
{
    rf_req_t rq = { op, (uint8_t)RF_SRC_BOOT, rf_mb_next_seq(RF_SRC_BOOT), { a0, 0u, 0u }, p };
    CHECK(rf_mb_req_push(rf_mb_lane_for_op(op), &rq), "push op %u", op);
    g_rsp_got = false;
    for (unsigned i = 0; i < 20u && !g_rsp_got; i++) {
        (void)rf_dispatch_iter();
        rf_rsp_t rs;
        while (rf_mb_rsp_pop(&rs)) {
            if (rs.seq == rq.seq && rs.src == rq.src) { g_rsp = rs; g_rsp_got = true; }
        }
    }
    CHECK(g_rsp_got, "response op %u", op);
    return g_rsp_got ? g_rsp.rc : -99;
}

static uint32_t g_rng = 0x2468ACE1u;
static uint32_t rnd(void)
{
    uint32_t x = g_rng;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    return g_rng = x;
}
static void fill_rand(uint8_t *p, uint32_t n) { for (uint32_t i = 0; i < n; i++) p[i] = (uint8_t)rnd(); }

static uint8_t g_base[RF_FLASH_SIZE_MIN];   /* flash snapshot a scenario restarts from */
static void snap(void) { memcpy(g_base, g_fl, sizeof g_fl); }
static void restore(void) { memcpy(g_fl, g_base, sizeof g_fl); }

/* cut byte variants of one primitive: before anything, 1 byte, one page - 1, half a sector, all but one */
static const uint32_t g_cut_bytes[] = { 0u, 1u, 255u, 2048u, 4095u };
#define N_CUT_BYTES (sizeof g_cut_bytes / sizeof g_cut_bytes[0])

/* ================================================================ 1. §4.1 rules */
static void test_rules(void)
{
    static uint8_t buf[4096];
    memset(g_fl, 0xFF, sizeof g_fl);
    memset(buf, 0x5A, sizeof buf);
    rf_flash_lane(true);
    CHECK(!rf_flash_core1_ready() && rf_flash_write_sector(RF_FLASH_SLOTS_OFF, buf) == RF_FL_NOT_READY &&
          g_fl[RF_FLASH_SLOTS_OFF] == 0xFFu, "start gate: no write before core1's park init (rule 6)");
    rf_flash_lane(false);
    power_on();                                   /* park init (lockout fallback) + first boot */
    CHECK(rf_flash_core1_ready(), "core1 ready after its park init");
    CHECK(rf_core1_storage_ready() && rf_vol_valid((fat12_bpb_t *)0), "first boot: storage ready, volume valid");
    CHECK(rf_store_last_boot()->formatted, "first boot formatted the blank volume");
    CHECK(rf_flash_write_sector(RF_FLASH_SLOTS_OFF, buf) == RF_FL_NOT_READY, "lane closed: refused (rule 4)");
    rf_flash_lane(true);
    g_masked = true;
    CHECK(rf_flash_write_sector(RF_FLASH_SLOTS_OFF, buf) == RF_FL_NOT_READY, "IRQs masked: refused (rule 4)");
    g_masked = false;
    CHECK(rf_flash_write_sector(RF_FLASH_SLOTS_OFF, g_fl + 0x1000u) == RF_FL_RANGE, "XIP source refused (rule 2)");
    CHECK(rf_flash_write_sector(RF_FLASH_SLOTS_OFF - RF_FLASH_SECTOR, buf) == RF_FL_RANGE, "code area refused");
    CHECK(rf_flash_write_sector(RF_FLASH_SLOTS_OFF + 0x100u, buf) == RF_FL_RANGE, "unaligned refused");
    CHECK(rf_flash_write_sector(RF_FLASH_SIZE_MIN, buf) == RF_FL_RANGE, "past 2 MB refused");
    CHECK(g_fl[RF_FLASH_SLOTS_OFF] == 0xFFu, "nothing written by the refusals");
    const unsigned calls0 = mock_flash_safe_calls;
    mock_flash_enter_fail = 2u;
    CHECK(rf_flash_write_sector(RF_FLASH_SLOTS_OFF, buf) == RF_FL_OK && g_fl[RF_FLASH_SLOTS_OFF] == 0x5Au &&
          mock_flash_safe_calls == calls0 + 3u, "two lockouts retried, the third attempt writes");
    memset(buf, 0x33, sizeof buf);
    mock_flash_enter_fail = 3u;
    CHECK(rf_flash_write_sector(RF_FLASH_SLOTS_OFF, buf) == RF_FL_LOCKOUT && g_fl[RF_FLASH_SLOTS_OFF] == 0x5Au,
          "three lockouts: RF_FL_LOCKOUT, nothing written");
    mock_flash_enter_fail = 0u;
    M.stuck_off = (int32_t)(RF_FLASH_SLOTS_OFF + 77u);
    buf[77] = 0x32u;
    CHECK(rf_flash_write_sector(RF_FLASH_SLOTS_OFF, buf) == RF_FL_VERIFY, "a stuck bit: RF_FL_VERIFY");
    M.stuck_off = -1;
    /* §4.1 log wrappers */
    rf_fl_rec_t r = { 0u, 0u, 9u, 0xCAFEF00Du, 0u }, o;
    CHECK(rf_flash_log_append(RF_FLASH_SLOTLOG_OFF, &r) == RF_FL_OK, "rf_flash_log_append");
    CHECK(rf_flash_log_last(RF_FLASH_SLOTLOG_OFF, 9u, &o) && o.crc_data == 0xCAFEF00Du && o.magic == RF_FL_MAGIC_SLOG,
          "rf_flash_log_last");
    CHECK(rf_flash_log_append(0x1D5000u, &r) == RF_FL_RANGE && !rf_flash_log_last(0x1D5000u, 9u, &o), "unknown log");
    r.target = 16u;
    CHECK(rf_flash_log_append(RF_FLASH_SLOTLOG_OFF, &r) == RF_FL_RANGE, "slot log target range");
    rf_flash_lane(false);
    CHECK(M.outside == 0u && M.bad_src == 0u, "every primitive inside flash_safe_execute, SRAM sources (%u/%u)",
          M.outside, M.bad_src);
    /* FILE_PROGRAM runs since M3-S5 (fwtest_usb_msc covers it end to end): Mode 0 is not a FILE mode */
    CHECK(direct(RF_OP_FILE_PROGRAM, 0u, buf) == (int32_t)RF_FL_RANGE, "FILE_PROGRAM, Mode 0: RF_FL_RANGE (S5)");
}

/* ================================================================ 2. core1 start gate (rule 6) */
static void test_start_gate(void)
{
    memset(g_fl, 0xFF, sizeof g_fl);
    g_gate_force = false;
    power_on();                                   /* core1 init at t0: allowed from t0 + 2 s */
    static uint8_t img[4096];
    fill_rand(img, sizeof img);
    rm_put(RM_WINDOW, img, 4096u);
    rm_put16(RM_A_TAGADDR, 0x2000u);
    bus_put8(RM_A_EPWRITE, 1u);
    run(500u);
    CHECK(rf_mb_req_count(RF_LANE_FLASH) == 0u && rm_get(RM_A_EPWRITE) == 1u && (status_now() & RM_ST_BUSY) != 0u,
          "EpWrite held before the gate opens: nothing posted, BUSY on, EpWrite 1 (%u %u %04x)",
          rf_mb_req_count(RF_LANE_FLASH), rm_get(RM_A_EPWRITE), status_now());
    CHECK(memcmp(g_fl + RF_FLASH_SLOTS_OFF + 0x2000u, img, 16) != 0, "not written yet");
    run(1600u);                                   /* past 2 s since core1 init */
    settle();
    CHECK(rm_get(RM_A_EPWRITE) == 0u && (status_now() & RM_ST_BUSY) == 0u &&
          memcmp(g_fl + RF_FLASH_SLOTS_OFF + 0x2000u, img, 4096) == 0, "EpWrite runs once the gate opens");

    /* review fix: the gate's ms clock wraps at 2^32 ms, not with the 32-bit us timer. core1 init at 1.5 s;
     * cross the us wrap (core1 stepping on the way) and land at time_us_32() / 1000 = ~2.1 s, inside
     * [1.5 s, 3.5 s): the pre-fix expression saw "2 s since init" not yet elapsed and held the EpWrite. */
    memset(g_fl, 0xFF, sizeof g_fl);
    g_now = 1500000u;
    power_on();
    run(2100u);
    const uint64_t target = (1ull << 32) + 2100000u;
    for (int i = 0; i < 4; i++) {
        g_now += (target - g_now) / (uint64_t)(4 - i);
        run(1u);
    }
    CHECK(g_now > (1ull << 32) && (uint32_t)g_now / 1000u >= 1500u && (uint32_t)g_now / 1000u < 3500u,
          "past the us wrap, inside the old re-close window (%u ms)", (uint32_t)g_now / 1000u);
    fill_rand(img, sizeof img);
    rm_put(RM_WINDOW, img, 4096u);
    rm_put16(RM_A_TAGADDR, 0x4000u);
    bus_put8(RM_A_EPWRITE, 1u);
    run(30u);
    settle();
    CHECK(rm_get(RM_A_EPWRITE) == 0u && (status_now() & RM_ST_BUSY) == 0u &&
          memcmp(g_fl + RF_FLASH_SLOTS_OFF + 0x4000u, img, 4096) == 0,
          "after the us-timer wrap the gate stays open: EpWrite runs at once (EpWrite %u, %04x)", rm_get(RM_A_EPWRITE),
          status_now());
    g_now = 1000u;
    g_gate_force = true;
}

/* ================================================================ 3. EpWrite */
#define EP_TAG   0x3000u
#define EP_OTHER 0x5000u

static void host_epwrite1(uint16_t tag, const uint8_t *img)
{
    rm_put(RM_WINDOW, img, 4096u);
    rm_put16(RM_A_TAGADDR, tag);
    rm_put8(RM_A_EPWRITE, 1u);
    settle();
}

/* EpWrite 2 into a cleared window: returns NFCStatus, *win = window */
static uint16_t host_epwrite2(uint16_t tag, uint8_t *win)
{
    static uint8_t zero[4096];
    rm_put(RM_WINDOW, zero, 4096u);
    status_clear();
    rm_put16(RM_A_TAGADDR, tag);
    rm_put8(RM_A_EPWRITE, 2u);
    settle();
    rm_read(RM_WINDOW, win, 4096u);
    CHECK(rm_get(RM_A_EPWRITE) == 2u, "EpWrite 2 stays 2");
    return (uint16_t)(status_now() & 0x7FFFu);
}

/* TAG_START from a slot (NTAG215, Mode 0x0002): returns NFCStatus; *started = a session began */
static uint16_t host_tag_start(uint16_t tag, bool *started)
{
    const unsigned s0 = g_pers_start;
    status_clear();
    rm_put16(RM_A_TAGADDR, tag);
    rm_put16(RM_A_MODE, 0x0002u);
    settle();
    *started = g_pers_start != s0;
    const uint16_t st = (uint16_t)(status_now() & 0x7FFFu);
    rm_put16(RM_A_MODE, 0x0000u);                 /* stop */
    settle();
    return st;
}

static void slot_state(uint16_t tag, uint8_t *dst, rf_slot_state_t *st)
{
    CHECK(rf_slot_load(tag, dst, st) == RF_FL_OK, "rf_slot_load %04x", tag);
}

static unsigned g_ep_cases, g_ep_old, g_ep_new, g_ep_torn, g_ep_unknown_old;

/* mode 0: slot committed before (plain record append); 1: the same with a full commit log (the EpWrite
 * rolls it over, through the spare); 2: FIRST write to a slot that has no record (a raw image A from other
 * firmware: review fix, intent record first). */
static void epwrite_cut_scenario(const char *name, int mode)
{
    const bool full_log = mode == 1;
    static uint8_t A[4096], B[4096], C[4096], win[4096], tmp[4096];
    fill_rand(A, sizeof A);
    fill_rand(B, sizeof B);
    fill_rand(C, sizeof C);
    memset(g_fl, 0xFF, sizeof g_fl);
    power_on();
    if (mode == 2) memcpy(g_fl + RF_FLASH_SLOTS_OFF + EP_TAG, A, 4096);   /* raw, no record */
    else host_epwrite1(EP_TAG, A);
    host_epwrite1(EP_OTHER, C);
    if (full_log) {
        /* fill the commit log to the last free record: the EpWrite under test rolls it over */
        rf_fl_scan_t sc;
        rf_flash_lane(true);
        for (;;) {
            rf_fl_log_scan(rf_flash_ptr(RF_FLASH_SLOTLOG_OFF), &rf_fl_slog, &sc);
            if (sc.n_used >= RF_FL_LOG_RECS) break;
            rf_fl_rec_t r = { 0u, 0u, 7u, 0x12345678u, 0u };
            CHECK(rf_flash_log_append(RF_FLASH_SLOTLOG_OFF, &r) == RF_FL_OK, "fill log");
        }
        rf_flash_lane(false);
    }
    rf_slot_state_t st;
    slot_state(EP_TAG, tmp, &st);
    CHECK(st == (mode == 2 ? RF_SLOT_UNKNOWN : RF_SLOT_OK) && memcmp(tmp, A, 4096) == 0, "%s: setup slot A", name);
    snap();

    /* dry run: how many flash primitives the EpWrite takes */
    power_on();
    model_reset_counters();
    host_epwrite1(EP_TAG, B);
    const uint32_t nprim = M.prims;
    CHECK(rm_get(RM_A_EPWRITE) == 0u && (status_now() & RM_ST_NOTEXEC) == 0u, "%s: dry EpWrite OK", name);
    /* intent record first (page; rollover through the spare: R1 erase + page, R2 marker page, R3 erase +
     * page, R4 erase), then the slot erase + program */
    CHECK(nprim == (full_log ? 8u : 3u), "%s: %u primitives (record%s, erase + program slot)", name, nprim,
          full_log ? " rollover through the spare" : " page");
    if (full_log) {
        /* a beat before every flash op (review fix: the longest beat gap is one op): ops = {0,1} R1, {2} R2,
         * {3,4} R3, {5} R4, {6,7} the slot; none inside one op */
        CHECK(g_prim_hb[0] == g_prim_hb[1] && g_prim_hb[2] != g_prim_hb[1] && g_prim_hb[3] != g_prim_hb[2] &&
              g_prim_hb[4] == g_prim_hb[3] && g_prim_hb[5] != g_prim_hb[4] && g_prim_hb[6] != g_prim_hb[5] &&
              g_prim_hb[7] == g_prim_hb[6], "%s: a beat between the flash ops (%u %u %u %u %u %u %u %u)", name,
              g_prim_hb[0], g_prim_hb[1], g_prim_hb[2], g_prim_hb[3], g_prim_hb[4], g_prim_hb[5], g_prim_hb[6],
              g_prim_hb[7]);
    }
    CHECK(host_epwrite2(EP_TAG, win) == 0u && memcmp(win, B, 4096) == 0, "%s: EpWrite 2 round trip", name);

    for (uint32_t k = 1; k <= nprim + 1u; k++) {
        for (uint32_t bi = 0; bi < N_CUT_BYTES; bi++) {
            if (k == nprim + 1u && bi > 0u) break;     /* "after the last step": one case */
            restore();
            power_on();
            model_reset_counters();
            M.cut_at = k;
            M.cut_bytes = g_cut_bytes[bi];
            host_epwrite1(EP_TAG, B);
            const bool hit = M.cut_hit;
            /* power cut: everything in RAM is lost */
            model_reset_counters();
            power_on();
            g_ep_cases++;
            const uint16_t s2 = host_epwrite2(EP_TAG, win);
            slot_state(EP_TAG, tmp, &st);
            const bool isA = memcmp(win, A, 4096) == 0, isB = memcmp(win, B, 4096) == 0;
            CHECK(memcmp(tmp, win, 4096) == 0, "%s k%u b%u: EpWrite 2 delivers the slot", name, k, g_cut_bytes[bi]);
            if (st == RF_SLOT_TORN) {
                g_ep_torn++;
                CHECK(s2 == RM_ST_NOTEXEC, "%s k%u b%u: TORN -> EpWrite 2 0x0040 (got %04x)", name, k,
                      g_cut_bytes[bi], s2);
                bool started;
                CHECK(host_tag_start(EP_TAG, &started) == RM_ST_NOTEXEC && !started,
                      "%s k%u b%u: TORN -> TAG_START 0x0040, no session", name, k, g_cut_bytes[bi]);
            } else {
                CHECK(s2 == 0u, "%s k%u b%u: OK/UNKNOWN -> EpWrite 2 status 0 (%04x)", name, k, g_cut_bytes[bi], s2);
                CHECK(isA || isB, "%s k%u b%u: state %u but neither the old nor the new image", name, k,
                      g_cut_bytes[bi], st);
                if (st == RF_SLOT_UNKNOWN) {
                    g_ep_unknown_old++;
                    CHECK(mode == 2 && isA, "%s k%u b%u: UNKNOWN only for a first write, with the old data", name,
                          k, g_cut_bytes[bi]);
                }
                if (isA) g_ep_old++;
                if (isB) g_ep_new++;
                bool started;
                CHECK(host_tag_start(EP_TAG, &started) == 0u && started, "%s k%u b%u: TAG_START runs", name, k,
                      g_cut_bytes[bi]);
            }
            if (!hit) CHECK(isB && st == RF_SLOT_OK, "%s k%u: no cut -> new image OK", name, k);
            /* the other slot keeps its data and its record (the rollover goes through the spare: no cut
             * loses a carried record, review fix) */
            slot_state(EP_OTHER, tmp, &st);
            CHECK(memcmp(tmp, C, 4096) == 0 && st == RF_SLOT_OK, "%s k%u b%u: other slot intact (state %u)", name, k,
                  g_cut_bytes[bi], st);
            /* retry heals */
            host_epwrite1(EP_TAG, B);
            CHECK(rm_get(RM_A_EPWRITE) == 0u && (status_now() & RM_ST_NOTEXEC) == 0u, "%s k%u: retry OK", name, k);
            slot_state(EP_TAG, tmp, &st);
            CHECK(st == RF_SLOT_OK && memcmp(tmp, B, 4096) == 0, "%s k%u b%u: retry heals (state %u)", name, k,
                  g_cut_bytes[bi], st);
        }
    }
}

static void test_epwrite(void)
{
    g_gate_force = true;
    epwrite_cut_scenario("epwrite", 0);
    epwrite_cut_scenario("epwrite-rollover", 1);
    epwrite_cut_scenario("epwrite-first", 2);
    CHECK(g_ep_old > 0u && g_ep_new > 0u && g_ep_torn > 0u && g_ep_unknown_old > 0u,
          "outcomes seen: old %u new %u torn %u unknown-old %u", g_ep_old, g_ep_new, g_ep_torn, g_ep_unknown_old);
    /* misaligned TagAddr: 0x0040, EpWrite 0, nothing posted (§5.8 step 1) */
    static uint8_t img[4096];
    fill_rand(img, sizeof img);
    status_clear();
    host_epwrite1(0x3010u, img);
    CHECK(rm_get(RM_A_EPWRITE) == 0u && (status_now() & 0x7FFFu) == RM_ST_NOTEXEC, "misaligned TagAddr -> 0x0040");
    /* a flash failure: EpWrite 0 + 0x0040 (§5.8 step 5) */
    status_clear();
    mock_flash_enter_fail = 3u;
    host_epwrite1(0x6000u, img);
    mock_flash_enter_fail = 0u;
    CHECK(rm_get(RM_A_EPWRITE) == 0u && (status_now() & 0x7FFFu) == RM_ST_NOTEXEC &&
          (status_now() & RM_ST_BUSY) == 0u, "lockout -> EpWrite 0, 0x0040, BUSY off");
    /* same image again: nothing written (identical slot + matching record) */
    host_epwrite1(0x6000u, img);
    model_reset_counters();
    host_epwrite1(0x6000u, img);
    CHECK(M.prims == 0u, "identical EpWrite writes nothing (%u)", M.prims);
}

/* ================================================================ 4. settings */
static void shadow_put(const rf_settings_t *s)
{
    uint8_t rec[RF_SET_REC_SIZE];
    rf_settings_encode(s, rec);
    rm_put(RM_A_SET, rec, RF_SET_REC_SIZE);
}
static void shadow_get(rf_settings_t *s)
{
    uint8_t rec[RF_SET_REC_SIZE];
    rm_read(RM_A_SET, rec, RF_SET_REC_SIZE);
    rf_settings_decode(rec, s);
}
static uint16_t host_settings_save(const rf_settings_t *content)
{
    shadow_put(content);
    status_clear();
    rm_put8(RM_A_SETCTL, 1u);
    settle();
    return (uint16_t)(status_now() & 0x7FFFu);
}
static bool same_content(const rf_settings_t *a, const rf_settings_t *b)
{
    return a->transport == b->transport && a->uart_baud == b->uart_baud && a->diag == b->diag &&
           a->led_level == b->led_level && a->boot_mode == b->boot_mode && a->boot_rfconfig == b->boot_rfconfig &&
           a->boot_tag_addr == b->boot_tag_addr;
}

static unsigned g_set_cases, g_set_old, g_set_new;

static void test_settings(void)
{
    g_gate_force = true;
    memset(g_fl, 0xFF, sizeof g_fl);
    power_on();
    rf_settings_t def;
    rf_settings_defaults(&def);
    CHECK(same_content(&g_boot_settings, &def) && g_boot_settings.seq == 0u, "blank: defaults at boot");
    rf_settings_t X0 = def, X1 = def, got;
    X0.uart_baud = RF_SET_BAUD_115200;
    X0.led_level = 40u;
    X0.magic = 0xDEADBEEFu;          /* host junk in the non-content fields: re-sealed by the save */
    X0.crc32 = 0u;
    X1.transport = RF_SET_TRANSPORT_I2C;
    X1.diag = RF_SET_DIAG_NEVER;
    X1.led_level = 200u;
    CHECK(host_settings_save(&X0) == RM_ST_DONE, "SettingsCtl 1 -> DONE");
    shadow_get(&got);
    CHECK(rf_settings_valid(&got) && got.seq == 1u && same_content(&got, &X0), "shadow sealed with seq 1");
    CHECK(rf_settings_valid((const rf_settings_t *)(const void *)(g_fl + RF_FLASH_SET_A_OFF)), "first save -> copy A");
    power_on();
    CHECK(same_content(&g_boot_settings, &X0) && g_boot_settings.seq == 1u, "reboot loads the saved record");
    rm_put8(RM_A_SETCTL, 3u);                     /* defaults (RAM) then reload (flash) */
    run(2u);
    rm_put8(RM_A_SETCTL, 2u);
    run(2u);
    shadow_get(&got);
    CHECK(same_content(&got, &X0) && got.seq == 1u, "SettingsCtl 2 reloads the record from flash");
    snap();

    model_reset_counters();
    CHECK(host_settings_save(&X1) == RM_ST_DONE, "dry save");
    const uint32_t nprim = M.prims;
    CHECK(nprim == 2u, "settings save = erase + one page (%u)", nprim);
    CHECK(rf_settings_valid((const rf_settings_t *)(const void *)(g_fl + RF_FLASH_SET_B_OFF)), "second save -> copy B");

    for (uint32_t k = 1; k <= nprim + 1u; k++) {
        for (uint32_t bi = 0; bi < N_CUT_BYTES; bi++) {
            if (k == nprim + 1u && bi > 0u) break;
            restore();
            power_on();
            model_reset_counters();
            M.cut_at = k;
            M.cut_bytes = g_cut_bytes[bi];
            (void)host_settings_save(&X1);
            const bool hit = M.cut_hit;
            model_reset_counters();
            power_on();
            g_set_cases++;
            const bool old = same_content(&g_boot_settings, &X0) && g_boot_settings.seq == 1u;
            const bool nw = same_content(&g_boot_settings, &X1) && g_boot_settings.seq == 2u;
            CHECK(old || nw, "settings k%u b%u: boot loads old or new (seq %u)", k, g_cut_bytes[bi],
                  g_boot_settings.seq);
            CHECK(hit || nw, "settings k%u: no cut -> new", k);
            if (old) g_set_old++;
            if (nw) g_set_new++;
            /* the next save goes to the copy that is not the winner, and wins */
            const uint32_t wseq = g_boot_settings.seq;
            const uint8_t wcopy = rf_settings_pick_copy(
                (const rf_settings_t *)(const void *)(g_fl + RF_FLASH_SET_A_OFF),
                (const rf_settings_t *)(const void *)(g_fl + RF_FLASH_SET_B_OFF));
            rf_settings_t X2 = X1;
            X2.boot_rfconfig = 0x0101u;
            CHECK(host_settings_save(&X2) == RM_ST_DONE, "settings k%u: next save OK", k);
            const uint8_t ncopy = rf_settings_pick_copy(
                (const rf_settings_t *)(const void *)(g_fl + RF_FLASH_SET_A_OFF),
                (const rf_settings_t *)(const void *)(g_fl + RF_FLASH_SET_B_OFF));
            CHECK(ncopy != wcopy && ncopy != RF_SET_COPY_NONE, "settings k%u b%u: written to the other copy", k,
                  g_cut_bytes[bi]);
            power_on();
            CHECK(same_content(&g_boot_settings, &X2) && g_boot_settings.seq == wseq + 1u,
                  "settings k%u b%u: the new save wins after a reboot (seq %u)", k, g_cut_bytes[bi],
                  g_boot_settings.seq);
        }
    }
    CHECK(g_set_old > 0u && g_set_new > 0u, "settings outcomes: old %u new %u", g_set_old, g_set_new);
}

/* ================================================================ 5. journalled block-0 flush */
static uint8_t g_old0[4096], g_new0[4096];
static unsigned g_j_cases, g_j_old, g_j_new, g_j_replays;

static bool block0_is(const uint8_t *img) { return memcmp(g_fl + RF_FLASH_FAT_OFF, img, 4096) == 0; }

static bool new_committed(void)
{
    rf_fl_rec_t r;
    return rf_flash_log_last(RF_FLASH_JLOG_OFF, RF_FL_TARGET_FAT0, &r) &&
           r.crc_data == rf_crc32(g_new0, 4096u);
}

static void jflush_cut_scenario(const char *name, bool full_log)
{
    memset(g_fl, 0xFF, sizeof g_fl);
    power_on();                                    /* formats the volume (journalled) */
    memcpy(g_old0, g_fl + RF_FLASH_FAT_OFF, 4096);
    memcpy(g_new0, g_old0, 4096);
    for (uint32_t i = 0; i < 300u; i++) g_new0[3u * 512u + 16u + i] = (uint8_t)('a' + (rnd() % 26u));  /* README text */
    g_new0[2u * 512u + 0u + 1u] ^= 0x01u;          /* root dir entry 0 (the label) */
    if (full_log) {
        rf_flash_lane(true);
        rf_fl_scan_t sc;
        for (;;) {
            rf_fl_log_scan(rf_flash_ptr(RF_FLASH_JLOG_OFF), &rf_fl_jlog, &sc);
            if (sc.n_used >= RF_FL_LOG_RECS) break;
            rf_fl_rec_t r = { 0u, 0u, RF_FL_TARGET_FAT0, rf_crc32(g_old0, 4096u), 0u };
            CHECK(rf_flash_log_append(RF_FLASH_JLOG_OFF, &r) == RF_FL_OK, "fill jlog");
        }
        rf_flash_lane(false);
    }
    CHECK(rf_vol_valid((fat12_bpb_t *)0), "%s: volume valid", name);
    snap();

    static uint8_t buf[4096];
    power_on();
    model_reset_counters();
    memcpy(buf, g_new0, 4096);
    CHECK(direct(RF_OP_FAT_FLUSH, 0u, buf) == RF_FL_OK, "%s: dry flush", name);
    const uint32_t nprim = M.prims;
    CHECK(nprim == (full_log ? 6u : 5u), "%s: %u primitives (journal erase + program, record%s, target erase + program)",
          name, nprim, full_log ? " rollover" : "");
    /* primitives: [0,1] journal erase + program, [2] record (rollover: [2,3] erase + page), then the
     * target erase + program: a beat after the journal and after the record, none inside one sector op */
    const uint32_t rec = 2u, tgt = full_log ? 4u : 3u;
    CHECK(g_prim_hb[1] == g_prim_hb[0] && g_prim_hb[rec] != g_prim_hb[1] && g_prim_hb[tgt] != g_prim_hb[tgt - 1u] &&
          g_prim_hb[tgt + 1u] == g_prim_hb[tgt], "%s: beats between the journal steps (%u %u %u %u %u)", name,
          g_prim_hb[0], g_prim_hb[1], g_prim_hb[2], g_prim_hb[3], g_prim_hb[4]);
    CHECK(block0_is(g_new0) && rf_vol_valid((fat12_bpb_t *)0), "%s: block 0 written", name);
    power_on();
    CHECK(rf_store_last_boot()->log.jr == RF_JR_APPLIED && !rf_store_last_boot()->formatted && block0_is(g_new0),
          "%s: boot after a complete flush: applied, nothing replayed", name);

    for (uint32_t k = 1; k <= nprim + 1u; k++) {
        for (uint32_t bi = 0; bi < N_CUT_BYTES; bi++) {
            if (k == nprim + 1u && bi > 0u) break;
            restore();
            power_on();
            model_reset_counters();
            M.cut_at = k;
            M.cut_bytes = g_cut_bytes[bi];
            memcpy(buf, g_new0, 4096);
            (void)direct(RF_OP_FAT_FLUSH, 0u, buf);
            const bool committed = new_committed();
            model_reset_counters();
            power_on();
            g_j_cases++;
            const rf_store_boot_report_t *rep = rf_store_last_boot();
            CHECK(rf_core1_storage_ready() && !rep->formatted && rep->vol_ok,
                  "%s k%u b%u: storage ready, not reformatted, volume valid", name, k, g_cut_bytes[bi]);
            if (committed) {
                CHECK(block0_is(g_new0), "%s k%u b%u: record committed -> new block 0 (jr %u)", name, k,
                      g_cut_bytes[bi], rep->log.jr);
                g_j_new++;
                if (rep->log.jr == RF_JR_REPLAY) g_j_replays++;
            } else {
                CHECK(block0_is(g_old0), "%s k%u b%u: not committed -> old block 0 (jr %u)", name, k,
                      g_cut_bytes[bi], rep->log.jr);
                g_j_old++;
            }
            /* a cut inside the target write, then a second cut inside the boot replay */
            if (committed && rep->log.jr == RF_JR_REPLAY && bi < 2u) {
                for (uint32_t k2 = 1; k2 <= 2u; k2++) {
                    restore();
                    power_on();
                    model_reset_counters();
                    M.cut_at = k;
                    M.cut_bytes = g_cut_bytes[bi];
                    memcpy(buf, g_new0, 4096);
                    (void)direct(RF_OP_FAT_FLUSH, 0u, buf);
                    model_reset_counters();
                    M.cut_at = k2;                 /* inside the replay (target erase / program) */
                    M.cut_bytes = 2048u;
                    power_on();
                    model_reset_counters();
                    power_on();
                    CHECK(block0_is(g_new0) && rf_store_last_boot()->vol_ok && !rf_store_last_boot()->formatted,
                          "%s k%u: cut replay (k2 %u) replayed at the next boot", name, k, k2);
                }
            }
            /* the next flush works, and the boot after it replays nothing */
            static uint8_t nx[4096];
            memcpy(nx, g_new0, 4096);
            nx[3u * 512u + 400u] ^= 0x20u;
            CHECK(direct(RF_OP_FAT_FLUSH, 0u, nx) == RF_FL_OK && block0_is(nx), "%s k%u: next flush", name, k);
            power_on();
            CHECK(rf_store_last_boot()->log.jr == RF_JR_APPLIED && block0_is(nx), "%s k%u b%u: then applied",
                  name, k, g_cut_bytes[bi]);
        }
    }
}

static void test_jflush(void)
{
    g_gate_force = true;
    jflush_cut_scenario("jflush", false);
    jflush_cut_scenario("jflush-rollover", true);
    CHECK(g_j_old > 0u && g_j_new > 0u && g_j_replays > 0u, "block-0 outcomes: old %u new %u (replayed %u)", g_j_old,
          g_j_new, g_j_replays);

    /* a direct (non-block-0) sector flush, its cut, FAT_FORMAT, range */
    memset(g_fl, 0xFF, sizeof g_fl);
    power_on();
    static uint8_t s5[4096], blk0[4096];
    memcpy(blk0, g_fl + RF_FLASH_FAT_OFF, 4096);
    fill_rand(s5, sizeof s5);
    model_reset_counters();
    CHECK(direct(RF_OP_FAT_FLUSH, 5u, s5) == RF_FL_OK && memcmp(g_fl + RF_FLASH_FAT_OFF + 5u * 4096u, s5, 4096) == 0 &&
          M.prims == 2u, "sector 5 flushed directly (2 primitives, no journal)");
    model_reset_counters();
    CHECK(direct(RF_OP_FAT_FLUSH, 5u, s5) == RF_FL_OK && M.prims == 0u, "identical sector: nothing written");
    fill_rand(s5, sizeof s5);
    model_reset_counters();
    M.cut_at = 2u;
    M.cut_bytes = 1000u;
    (void)direct(RF_OP_FAT_FLUSH, 5u, s5);
    model_reset_counters();
    power_on();
    CHECK(block0_is(blk0) && rf_store_last_boot()->vol_ok && !rf_store_last_boot()->formatted,
          "a cut direct flush damages only its sector");
    CHECK(direct(RF_OP_FAT_FLUSH, 32u, s5) == RF_FL_RANGE && direct(RF_OP_FAT_FLUSH, 1u, (void *)0) == RF_FL_RANGE,
          "flush range");
    memset(g_fl + RF_FLASH_FAT_OFF, 0, 512);       /* host trashed the boot sector */
    CHECK(!rf_vol_valid((fat12_bpb_t *)0), "boot sector invalid");
    CHECK(direct(RF_OP_FAT_FORMAT, 0u, (void *)0) == RF_FL_OK && rf_vol_valid((fat12_bpb_t *)0), "FAT_FORMAT");
    /* rule 8: FAT damage alone (valid boot sector, FAT sector trashed) is never reformatted at boot */
    static uint8_t dmg[4096];
    memcpy(dmg, g_fl + RF_FLASH_FAT_OFF, 4096);
    memset(dmg + 512u + 3u, 0x00, 64u);
    CHECK(direct(RF_OP_FAT_FLUSH, 0u, dmg) == RF_FL_OK, "flush a damaged FAT");
    power_on();
    CHECK(!rf_store_last_boot()->formatted && block0_is(dmg), "FAT damage alone: not reformatted (rule 8)");
}

/* ================================================================ 6. first boot (blank / stale) */
static void stale_fill(uint32_t off)
{
    for (uint32_t i = 0; i < 540u; i++) g_fl[off + i] = (uint8_t)(i * 7u + 3u);   /* S11 slot image bytes */
}

static unsigned g_fb_cases;

static void first_boot_scenario(const char *name, bool stale)
{
    memset(g_fl, 0xFF, sizeof g_fl);
    /* LBA 255 now holds the new directory. Neighbouring sectors in the same
     * erase block must survive the read-modify-write, including a torn one. */
    static uint8_t tail[RF_FLASH_SECTOR];
    uint8_t *on_disk = g_fl + RF_FLASH_FAT_OFF + RF_FLASH_FAT_SIZE - sizeof tail;
    memset(tail, 0xFF, sizeof tail);
    if (stale) {
        stale_fill(RF_FLASH_SLOTLOG_OFF);
        stale_fill(RF_FLASH_SLOTLOG_SPARE_OFF);   /* S11 slot 5: never taken for a committed rollover */
        stale_fill(RF_FLASH_JLOG_OFF);
        stale_fill(RF_FLASH_SET_A_OFF);
        fill_rand(tail, sizeof tail);
        memcpy(on_disk, tail, sizeof tail);
    }
    fat12_format_felica_dir(tail + sizeof tail - FAT12_SECTOR);
    snap();
    model_reset_counters();
    power_on();
    const uint32_t nprim = M.prims;
    const rf_store_boot_report_t *rep = rf_store_last_boot();
    CHECK(rep->formatted && rep->vol_ok && rf_core1_storage_ready(), "%s: formatted at the first boot", name);
    CHECK(rep->log.slog_rewritten == stale && rep->log.jlog_rewritten == stale, "%s: stale logs erased", name);
    CHECK(nprim == (stale ? 12u : 10u), "%s: %u primitives", name, nprim);
    static uint8_t fmt[4096];
    (void)fat12_format(fmt);
    CHECK(block0_is(fmt), "%s: block 0 = the format image", name);
    CHECK(!memcmp(on_disk, tail, sizeof tail), "%s: complete Lite-S directory, LBAs 248..254 preserved", name);
    rf_settings_t def;
    rf_settings_defaults(&def);
    CHECK(same_content(&g_boot_settings, &def), "%s: stale settings copy rejected -> defaults", name);
    for (uint32_t k = 1; k <= nprim; k++) {
        for (uint32_t bi = 0; bi < N_CUT_BYTES; bi++) {
            restore();
            model_reset_counters();
            M.cut_at = k;
            M.cut_bytes = g_cut_bytes[bi];
            power_on();
            model_reset_counters();
            power_on();
            g_fb_cases++;
            rep = rf_store_last_boot();
            CHECK(rf_core1_storage_ready() && rep->vol_ok && block0_is(fmt),
                  "%s k%u b%u: recovered at the next boot", name, k, g_cut_bytes[bi]);
            CHECK(!memcmp(on_disk, tail, sizeof tail),
                  "%s k%u b%u: Lite-S directory and adjacent data recovered", name, k, g_cut_bytes[bi]);
            CHECK(!rf_fl_log_stale(rf_flash_ptr(RF_FLASH_SLOTLOG_OFF), &rf_fl_slog) &&
                  !rf_fl_log_stale(rf_flash_ptr(RF_FLASH_JLOG_OFF), &rf_fl_jlog), "%s k%u: logs clean", name, k);
            power_on();
            CHECK(!rf_store_last_boot()->formatted && rf_store_last_boot()->log.jr == RF_JR_APPLIED,
                  "%s k%u b%u: third boot: nothing to do", name, k, g_cut_bytes[bi]);
        }
    }
}

static void test_first_boot(void)
{
    g_gate_force = true;
    first_boot_scenario("blank", false);
    first_boot_scenario("stale", true);

    /* A pre-Lite-S volume can legitimately have user data in cluster 254.
     * Booting the new firmware must never create a folder over it. */
    static uint8_t legacy[RF_FLASH_SECTOR], data[RF_FLASH_SECTOR];
    memcpy(legacy, g_fl + RF_FLASH_FAT_OFF, sizeof legacy);
    uint8_t *entry = legacy + 2u * FAT12_SECTOR + 7u * 32u;
    memset(entry, 0, 64);
    memcpy(entry, "LEGACY  BIN", 11);
    entry[11] = FAT12_ATTR_ARCHIVE;
    entry[26] = 254u;
    entry[29] = 2u;  /* length 512 */
    fill_rand(data, sizeof data);
    CHECK(direct(RF_OP_FAT_FLUSH, 0u, legacy) == RF_FL_OK &&
          direct(RF_OP_FAT_FLUSH, 31u, data) == RF_FL_OK, "simulate a pre-existing volume");
    model_reset_counters();
    power_on();
    CHECK(!rf_store_last_boot()->formatted && !M.prims && block0_is(legacy) &&
          !memcmp(g_fl + RF_FLASH_FAT_OFF + RF_FLASH_FAT_SIZE - sizeof data, data, sizeof data),
          "valid older volume without Lite-S folder boots without writes");
}

/* ================================================================ 7. review fixes (§15.9 "Review fixes") */
/* A host-formatted volume (fat12_check accepts any sane BPB): 1 reserved sector, 2 FATs of 1 sector,
 * 512 root entries (32 sectors), 256 sectors: root directory LBAs 3..34 = erase blocks 0..4, data from 35. */
static void host_format_block0(uint8_t *b0)
{
    memset(b0, 0, 4096);
    b0[0] = 0xEB; b0[1] = 0x3C; b0[2] = 0x90;
    memcpy(b0 + 3, "MSDOS5.0", 8);
    b0[11] = 0; b0[12] = 2; b0[13] = 1; b0[14] = 1; b0[15] = 0; b0[16] = 2; b0[17] = 0; b0[18] = 2;
    b0[19] = 0; b0[20] = 1; b0[21] = 0xF8; b0[22] = 1; b0[23] = 0;
    b0[510] = 0x55; b0[511] = 0xAA;
    b0[512] = 0xF8; b0[513] = 0xFF; b0[514] = 0xFF;      /* FAT 1 */
    b0[1024] = 0xF8; b0[1025] = 0xFF; b0[1026] = 0xFF;   /* FAT 2 */
}

static bool vol_block_is(uint32_t blk, const uint8_t *img)
{
    return memcmp(g_fl + RF_FLASH_FAT_OFF + blk * 4096u, img, 4096) == 0;
}

static void test_review_fixes(void)
{
    g_gate_force = true;
    static uint8_t b0[4096], r_old[4096], r_new[4096], d5[4096], buf[4096];
    fat12_bpb_t bp;

    /* (a) finding "only block 0 journalled": the root directory of a host format spans blocks 0..4 */
    memset(g_fl, 0xFF, sizeof g_fl);
    power_on();
    host_format_block0(b0);
    CHECK(direct(RF_OP_FAT_FLUSH, 0u, b0) == RF_FL_OK && rf_vol_valid(&bp) && bp.data_lba == 35u && bp.nfats == 2u,
          "host format: valid, data area from LBA 35 (%u)", bp.data_lba);
    memset(r_old, 0, sizeof r_old);
    for (uint32_t e = 0; e < 128u; e++) {           /* block 2 = root LBAs 16..23: 128 directory entries */
        memcpy(r_old + e * 32u, "OLDFILE BIN", 11);
        r_old[e * 32u + 11u] = 0x20;
    }
    CHECK(direct(RF_OP_FAT_FLUSH, 2u, r_old) == RF_FL_OK && vol_block_is(2u, r_old), "root block 2 written");
    memcpy(r_new, r_old, sizeof r_new);
    for (uint32_t e = 0; e < 128u; e += 3u) memcpy(r_new + e * 32u, "NEWFILE TXT", 11);
    fill_rand(d5, sizeof d5);
    model_reset_counters();
    CHECK(direct(RF_OP_FAT_FLUSH, 5u, d5) == RF_FL_OK && M.prims == 2u, "data block 5 (LBA 40..47): direct");
    snap();
    power_on();
    model_reset_counters();
    memcpy(buf, r_new, sizeof buf);
    CHECK(direct(RF_OP_FAT_FLUSH, 2u, buf) == RF_FL_OK && vol_block_is(2u, r_new), "dry flush of root block 2");
    const uint32_t nprim = M.prims;
    CHECK(nprim == 5u, "root block 2 journalled: %u primitives (journal 2, record 1, target 2)", nprim);
    unsigned old_n = 0, new_n = 0;
    for (uint32_t k = 1; k <= nprim; k++) {
        for (uint32_t bi = 0; bi < N_CUT_BYTES; bi++) {
            restore();
            power_on();
            model_reset_counters();
            M.cut_at = k;
            M.cut_bytes = g_cut_bytes[bi];
            memcpy(buf, r_new, sizeof buf);
            (void)direct(RF_OP_FAT_FLUSH, 2u, buf);
            model_reset_counters();
            power_on();
            const rf_store_boot_report_t *rep = rf_store_last_boot();
            const bool isn = vol_block_is(2u, r_new), iso = vol_block_is(2u, r_old);
            old_n += iso;
            new_n += isn;
            CHECK((isn || iso) && rep->vol_ok && !rep->formatted && vol_block_is(0u, b0) && vol_block_is(5u, d5),
                  "host geometry k%u b%u: root block 2 old or new, never torn (old %d new %d, jr %u)", k,
                  g_cut_bytes[bi], iso, isn, rep->log.jr);
        }
    }
    CHECK(old_n > 0u && new_n > 0u, "host geometry outcomes: old %u new %u", old_n, new_n);

    /* (b) a replay armed for block 0 (its flush abandoned after the record: the target write failed its
     * verify) is applied before a journalled flush of another block overwrites the journal */
    restore();
    power_on();
    static uint8_t b0n[4096];
    memcpy(b0n, b0, sizeof b0n);
    b0n[1024u + 7u] = 0x5Au;                           /* FAT 2 entry change */
    M.stuck_off = (int32_t)(RF_FLASH_FAT_OFF + 1024u + 7u);
    CHECK(direct(RF_OP_FAT_FLUSH, 0u, b0n) == RF_FL_VERIFY, "block 0 target write fails its verify");
    M.stuck_off = -1;
    CHECK(!vol_block_is(0u, b0n), "block 0 not the new image: replay armed");
    memcpy(buf, r_new, sizeof buf);
    CHECK(direct(RF_OP_FAT_FLUSH, 2u, buf) == RF_FL_OK && vol_block_is(2u, r_new) && vol_block_is(0u, b0n) &&
          rf_store_stats()->replays >= 1u, "the armed block-0 replay applied before the block-2 flush");
    power_on();
    CHECK(vol_block_is(0u, b0n) && vol_block_is(2u, r_new) && rf_store_last_boot()->log.jr == RF_JR_APPLIED,
          "both blocks kept across a reboot");

    /* (c) rule 8 guard (review test gap): a failed boot replay must not lead to a format, which would
     * rewrite the journal and lose the committed image the next boot replays */
    memset(g_fl, 0xFF, sizeof g_fl);
    power_on();
    static uint8_t nb0[4096];
    memcpy(nb0, g_fl + RF_FLASH_FAT_OFF, 4096);
    nb0[3u * 512u + 40u] ^= 0x11u;
    model_reset_counters();
    M.cut_at = 4u;                                     /* journal erase + program, record, TARGET ERASE */
    M.cut_bytes = 4096u;                               /* erase complete, nothing programmed: boot sector gone */
    memcpy(buf, nb0, sizeof buf);
    (void)direct(RF_OP_FAT_FLUSH, 0u, buf);
    model_reset_counters();
    static uint8_t jr_before[4096];
    memcpy(jr_before, g_fl + RF_FLASH_JRNL_OFF, 4096);
    CHECK(!rf_vol_valid((fat12_bpb_t *)0) && memcmp(jr_before, nb0, 4096) == 0, "torn block 0, journal holds the image");
    mock_flash_enter_fail = 3u;                        /* the boot replay's write: three lockouts */
    power_on();
    mock_flash_enter_fail = 0u;
    const rf_store_boot_report_t *rp = rf_store_last_boot();
    CHECK(rp->log.jr == RF_JR_REPLAY && rp->log.e_jr == RF_FL_LOCKOUT && !rp->formatted && !rp->vol_ok,
          "replay LOCKOUT: no format (jr %u e_jr %u formatted %d)", rp->log.jr, rp->log.e_jr, rp->formatted);
    CHECK(memcmp(g_fl + RF_FLASH_JRNL_OFF, jr_before, 4096) == 0, "journal sector unchanged");
    power_on();
    CHECK(rf_store_last_boot()->log.jr == RF_JR_REPLAY && block0_is(nb0) && !rf_store_last_boot()->formatted &&
          rf_store_last_boot()->vol_ok, "the next clean boot replays the committed image");

    /* (d) D-S2.6 (review test gap): while a sniff session owns the arena, FAT_FORMAT / STORE_BOOT refuse
     * (RF_FL_NOT_READY, 0x0040) and leave the arena (the live DMA ring) and the volume alone */
    static uint8_t vol_before[RF_FLASH_FAT_SIZE];
    memcpy(vol_before, g_fl + RF_FLASH_FAT_OFF, sizeof vol_before);
    CHECK(rf_arena_claim(RF_ARENA_SNIFF), "sniff claims the arena");
    uint8_t *ar = (uint8_t *)&rf_arena;
    for (uint32_t i = 0; i < sizeof rf_arena; i++) ar[i] = (uint8_t)(i * 13u + 5u);
    memset(g_fl + RF_FLASH_FAT_OFF, 0, 512);           /* boot sector invalid: a format would write */
    memcpy(vol_before, g_fl + RF_FLASH_FAT_OFF, sizeof vol_before);
    CHECK(direct(RF_OP_FAT_FORMAT, 0u, (void *)0) == RF_FL_NOT_READY && g_rsp.nfc_status == RM_ST_NOTEXEC,
          "FAT_FORMAT refused while sniffing (rc %d, st %04x)", (int)g_rsp.rc, g_rsp.nfc_status);
    CHECK(direct(RF_OP_STORE_BOOT, 0u, (void *)0) == RF_FL_NOT_READY && !rf_store_last_boot()->formatted,
          "STORE_BOOT refused while sniffing, no format");
    int intact = 1;
    for (uint32_t i = 0; i < sizeof rf_arena; i++) if (ar[i] != (uint8_t)(i * 13u + 5u)) { intact = 0; break; }
    CHECK(intact && rf_arena_owner() == RF_ARENA_SNIFF, "sniff arena untouched, still owned");
    CHECK(memcmp(g_fl + RF_FLASH_FAT_OFF, vol_before, sizeof vol_before) == 0, "volume untouched");
    rf_arena_release(RF_ARENA_SNIFF);
    CHECK(direct(RF_OP_FAT_FORMAT, 0u, (void *)0) == RF_FL_OK && rf_vol_valid((fat12_bpb_t *)0),
          "FAT_FORMAT works once the arena is free");

    /* (e) STORE_BOOT steps are independent (review finding): a slot-log stale rewrite that fails its verify
     * (worn cell) must not skip the journal replay of a torn block 0 in the same boot */
    memset(g_fl, 0xFF, sizeof g_fl);
    power_on();
    host_epwrite1(0x1000u, nb0);                     /* a few slot-log records */
    host_epwrite1(0x2000u, b0);
    memcpy(nb0, g_fl + RF_FLASH_FAT_OFF, 4096);
    nb0[3u * 512u + 60u] ^= 0x22u;
    model_reset_counters();
    M.cut_at = 5u;                                     /* the target PROGRAM, half way: block 0 torn */
    M.cut_bytes = 2048u;
    memcpy(buf, nb0, sizeof buf);
    (void)direct(RF_OP_FAT_FLUSH, 0u, buf);
    model_reset_counters();
    CHECK(!block0_is(nb0), "block 0 torn, replay armed");
    rf_fl_scan_t sc;
    rf_fl_log_scan(g_fl + RF_FLASH_SLOTLOG_OFF, &rf_fl_slog, &sc);
    fill_rand(g_fl + RF_FLASH_SLOTLOG_OFF + (uint32_t)sc.n_used * 16u, 16u);   /* a BAD record: stale rule */
    M.stuck_off = (int32_t)RF_FLASH_SLOTLOG_OFF;      /* ... whose rewrite fails its verify */
    power_on();
    M.stuck_off = -1;
    rp = rf_store_last_boot();
    CHECK(rp->log.e_slog == RF_FL_VERIFY && rp->log.e_jr == RF_FL_OK && rp->log.jr == RF_JR_REPLAY && block0_is(nb0) &&
          rp->vol_ok && !rp->formatted, "slot-log rewrite failure: the replay still ran in the same boot (e_slog %u "
          "e_jr %u jr %u)", rp->log.e_slog, rp->log.e_jr, rp->log.jr);
    power_on();
    rf_slot_state_t st;
    static uint8_t tmp[4096];
    slot_state(0x2000u, tmp, &st);
    CHECK(rf_store_last_boot()->log.e_slog == RF_FL_OK && st == RF_SLOT_OK && memcmp(tmp, b0, 4096) == 0,
          "next boot settles the slot log, records kept");

    /* (e) M3-S5 FILE_PROGRAM over a journalled block with a replay armed for another one (§7.3; rf_store.c
     * file_program): host geometry, ISO15/ISO15.BIN (2 records of 512 B) in clusters 3-4 = LBA 36-37,
     * i.e. in journalled block 4; a replay armed for root block 2. The replay must be applied before the
     * record's block is read into the arena: rf_vol_flush_sector's own settle step would reuse the arena
     * that holds the patched image (the mutant without the pre-settle writes the replay's scratch into
     * block 4). */
    memset(g_fl, 0xFF, sizeof g_fl);
    power_on();
    host_format_block0(b0);
    for (uint32_t f = 0; f < 2u; f++) {               /* FAT 1 and 2: 2 = EOF (dir), 3 -> 4, 4 = EOF */
        uint8_t *fat = b0 + 512u + f * 512u;
        fat[3] = 0xFFu; fat[4] = 0x4Fu; fat[5] = 0x00u; fat[6] = 0xFFu; fat[7] = 0x0Fu;
    }
    memcpy(b0 + 1536u, "ISO15      ", 11);            /* root entry 0 (LBA 3): directory, cluster 2 */
    b0[1536u + 11u] = 0x10u;
    b0[1536u + 26u] = 2u;
    CHECK(direct(RF_OP_FAT_FLUSH, 0u, b0) == RF_FL_OK && rf_vol_valid(&bp) && bp.data_lba == 35u,
          "FILE_PROGRAM / replay: host volume with ISO15/ISO15.BIN");
    static uint8_t b4[4096], b4n[4096], rec[4096], r2[4096];
    fill_rand(b4, sizeof b4);
    uint8_t *dir = b4 + 3u * 512u;                    /* LBA 35 = cluster 2: the ISO15 directory */
    memset(dir, 0, 512u);
    memcpy(dir, ".          ", 11);
    dir[11] = 0x10u;
    dir[26] = 2u;
    memcpy(dir + 32u, "..         ", 11);
    dir[32u + 11u] = 0x10u;
    memcpy(dir + 64u, "ISO15   BIN", 11);
    dir[64u + 11u] = 0x20u;
    dir[64u + 26u] = 3u;                              /* first cluster 3, size 1024 */
    dir[64u + 29u] = 0x04u;
    CHECK(direct(RF_OP_FAT_FLUSH, 4u, b4) == RF_FL_OK && vol_block_is(4u, b4), "block 4 (LBA 32..39) written");
    fill_rand(r2, sizeof r2);
    M.stuck_off = (int32_t)(RF_FLASH_FAT_OFF + 2u * 4096u + 9u);
    r2[9] &= 0xFEu;                                   /* a 0 bit where the cell is stuck at 1 */
    CHECK(direct(RF_OP_FAT_FLUSH, 2u, r2) == RF_FL_VERIFY, "root block 2 target write fails: replay armed");
    M.stuck_off = -1;
    CHECK(!vol_block_is(2u, r2), "block 2 not the new image yet");
    fill_rand(rec, sizeof rec);                       /* staging: record 0 = its first 512 bytes */
    {
        rf_req_t rq = { (uint8_t)RF_OP_FILE_PROGRAM, (uint8_t)RF_SRC_BOOT, rf_mb_next_seq(RF_SRC_BOOT),
                        { 0x040Fu, 0u, 0u }, rec };
        CHECK(rf_mb_req_push(RF_LANE_FLASH, &rq), "push FILE_PROGRAM");
        g_rsp_got = false;
        for (unsigned i = 0; i < 20u && !g_rsp_got; i++) {
            (void)rf_dispatch_iter();
            rf_rsp_t rs;
            while (rf_mb_rsp_pop(&rs)) {
                if (rs.seq == rq.seq && rs.src == rq.src) { g_rsp = rs; g_rsp_got = true; }
            }
        }
    }
    memcpy(b4n, b4, sizeof b4n);
    memcpy(b4n + 4u * 512u, rec, 512u);               /* LBA 36 = record 0 */
    CHECK(g_rsp_got && g_rsp.rc == (int32_t)RF_FL_OK, "FILE_PROGRAM over journalled block 4: OK (rc %d)",
          g_rsp_got ? (int)g_rsp.rc : -99);
    CHECK(vol_block_is(4u, b4n), "block 4: record 0 patched, the directory and record 1 unchanged");
    CHECK(vol_block_is(2u, r2) && vol_block_is(0u, b0), "the armed block-2 replay applied first, block 0 kept");
    power_on();
    CHECK(vol_block_is(4u, b4n) && vol_block_is(2u, r2) && rf_vol_valid(&bp), "all kept across a reboot");
}

/* A torn directory write can point at a DIFFERENT, valid file cluster. Ensure
 * FILE_PROGRAM resolves the record after journal recovery, not before it. */
static void test_felica_replay(void)
{
    memset(g_fl, 0xFF, sizeof g_fl);
    power_on();
    static uint8_t blk[4096], record[4096];
    const uint8_t *vol = g_fl + RF_FLASH_FAT_OFF;
    memcpy(blk, vol, sizeof blk);
    /* Simulate an upgrade from the original lowercase directory. Its short
     * alias and hence its LFN checksum are identical. Reboot must leave the
     * spelling alone and FILE_PROGRAM below must still resolve that name. */
    uint8_t *lfn = blk + 2u * FAT12_SECTOR + 7u * 32u;
    static const uint8_t pos[] = { 1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30 };
    for (size_t i = 0; i < sizeof pos; i++) {
        CHECK(lfn[pos[i]] == "FeliCa Lite-S"[i] && lfn[pos[i] + 1u] == 0u,
              "first boot writes mixed-case UTF-16 code unit %zu", i);
        lfn[pos[i]] = (uint8_t)"felica lite-s"[i];
    }
    CHECK(direct(RF_OP_FAT_FLUSH, 0u, blk) == RF_FL_OK, "simulate lowercase volume");
    model_reset_counters();
    power_on();
    CHECK(!rf_store_last_boot()->formatted && !M.prims && block0_is(blk),
          "older lowercase directory survives reboot without writes");
    memset(blk + 512 + 12, 0xFF, 3);   /* FAT entries 8 and 9 are both single-cluster files */
    CHECK(direct(RF_OP_FAT_FLUSH, 0u, blk) == RF_FL_OK, "Lite-S replay: allocate clusters");
    memcpy(blk, vol + 31u * 4096u, sizeof blk);
    uint8_t *file = blk + 7u * 512u + 64u;
    memcpy(file, "FELICA  BIN", 11);
    file[11] = FAT12_ATTR_ARCHIVE;
    file[26] = 8u;
    file[28] = 0x92u; file[29] = 1u;  /* 402 bytes */
    M.stuck_off = (int32_t)(RF_FLASH_FAT_OFF + 255u * 512u + 64u + 26u);
    CHECK(direct(RF_OP_FAT_FLUSH, 31u, blk) == RF_FL_VERIFY && g_fl[M.stuck_off] == 9u,
          "Lite-S replay: directory target failed verify and points at cluster 9");
    M.stuck_off = -1;
    fill_rand(record, sizeof record);
    CHECK(direct(RF_OP_FILE_PROGRAM, 0x0430u, record) == RF_FL_OK && vol_block_is(31u, blk),
          "Lite-S replay: directory recovered before save");
    memset(blk, 0xFF, sizeof blk);
    memcpy(blk + 512u, record, 402u);  /* cluster 8 = LBA 9 */
    CHECK(vol_block_is(1u, blk), "Lite-S replay: only the intended record changed");
}


/* Final-review fix 3 (§15.20): FAT_FORMAT while a journal replay is armed for a block other than 0 (a
 * flush of block 2, journalled while the volume is invalid, abandoned at a verify failure of its target
 * write). rf_vol_format built the formatted image in the arena scratch and jflush's settle step replayed
 * the block-2 journal into the same buffer: block 0 got block 2's image and rc was OK. Now the replay is
 * settled first: block 2 gets its image, block 0 the formatted one. */
static uint8_t g_rx_img[4096], g_rx_zero[4096], g_rx_ref[4096];
static void test_format_replay(void)
{
    memset(g_fl, 0xFF, sizeof g_fl);
    power_on();
    settle();
    CHECK(rf_vol_valid((fat12_bpb_t *)0), "format/replay: first boot formatted the volume");
    memset(g_rx_zero, 0, sizeof g_rx_zero);
    int32_t rc = direct(RF_OP_FAT_FLUSH, 0u, g_rx_zero);          /* volume invalid: every block journalled */
    CHECK(rc == 0 && !rf_vol_valid((fat12_bpb_t *)0), "format/replay: block 0 = zeros (volume invalid)");
    for (uint32_t i = 0; i < 4096u; i++) g_rx_img[i] = (uint8_t)(0xA0u + (i & 0x0Fu));   /* bit0 = 0 at i even */
    M.stuck_off = (int32_t)(RF_FLASH_FAT_OFF + 2u * 4096u + 16u);  /* block 2 target write fails verify */
    rc = direct(RF_OP_FAT_FLUSH, 2u, g_rx_img);
    M.stuck_off = -1;
    uint16_t b = 0xFFFFu;
    rf_jr_decision_t d = rf_fl_jrnl_decide(g_fl + RF_FLASH_JLOG_OFF, g_fl + RF_FLASH_JRNL_OFF, g_fl + RF_FLASH_FAT_OFF, &b);
    CHECK(rc != 0 && d == RF_JR_REPLAY && b == 2u, "format/replay: block 2 flush abandoned, replay armed (rc %d, %d, %u)",
          (int)rc, (int)d, (unsigned)b);
    rc = direct(RF_OP_FAT_FORMAT, 0u, (void *)0);
    (void)fat12_format(g_rx_ref);
    const bool b0_fmt = memcmp(g_fl + RF_FLASH_FAT_OFF, g_rx_ref, 4096) == 0;
    const bool b0_img = memcmp(g_fl + RF_FLASH_FAT_OFF, g_rx_img, 4096) == 0;
    CHECK(rc == 0 && b0_fmt && !b0_img && rf_vol_valid((fat12_bpb_t *)0),
          "format/replay: FAT_FORMAT writes the formatted block 0 (rc %d, fmt %d, block-2 image %d)", (int)rc,
          (int)b0_fmt, (int)b0_img);
    CHECK(memcmp(g_fl + RF_FLASH_FAT_OFF + 2u * 4096u, g_rx_img, 4096) == 0, "format/replay: block 2 replayed first");
    d = rf_fl_jrnl_decide(g_fl + RF_FLASH_JLOG_OFF, g_fl + RF_FLASH_JRNL_OFF, g_fl + RF_FLASH_FAT_OFF, &b);
    CHECK(d != RF_JR_REPLAY, "format/replay: no replay left armed (%d)", (int)d);
    /* and across a reboot */
    power_on();
    settle();
    CHECK(memcmp(g_fl + RF_FLASH_FAT_OFF, g_rx_ref, 4096) == 0 && rf_vol_valid((fat12_bpb_t *)0) &&
          memcmp(g_fl + RF_FLASH_FAT_OFF + 2u * 4096u, g_rx_img, 4096) == 0, "format/replay: kept across a reboot");
}

/* Final-review finding 6 (§15.20): the longest STORE_BOOT (a stale slot log with records, rewritten through
 * its spare: 3 erases + 3 pages; a stale journal log: 1 + 1; a replay: 1 + 16; a format: 4 + 66) at the
 * datasheet worst (erase 400 ms, page 3 ms) is 3.86 s of back-to-back flash ops in ONE dispatcher op. This
 * harness runs core1 only between dispatcher iterations and inside core0's busy waits, the worst case of
 * the target, where core1's thread runs only in the gaps between the parks. Without the pacing the
 * watchdog is fed once before and once after: a 3.86 s gap (3 s watchdog). With it core0 waits for a
 * feed whenever the last one is RF_APP_WDT_PACE_MS old: the gap stays <= PACE + one op + the wait. */
static void wd_boot_setup(void)
{
    static uint8_t img[4096], img2[4096];
    g_erase_us = g_page_us = 0u;
    g_c1_runs_in_wait = true;
    g_gate_force = true;
    memset(g_fl, 0xFF, sizeof g_fl);
    power_on();
    fill_rand(img, sizeof img);
    host_epwrite1(0x1000u, img);                       /* slot-log records (carried through the spare) */
    fill_rand(img, sizeof img);
    host_epwrite1(0x2000u, img);
    memset(img2, 0, sizeof img2);
    CHECK(direct(RF_OP_FAT_FLUSH, 0u, img2) == 0, "wd: block 0 = zeros (volume invalid)");
    g_fl[RF_FLASH_FAT_OFF + FAT12_FELICA_DIR_LBA * FAT12_SECTOR] = 0;   /* both format blocks need writing */
    for (uint32_t i = 0; i < 4096u; i++) img[i] = (uint8_t)(0xA0u + (i & 0x0Fu));
    M.stuck_off = (int32_t)(RF_FLASH_FAT_OFF + 2u * 4096u + 16u);
    (void)direct(RF_OP_FAT_FLUSH, 2u, img);             /* abandoned: replay armed for block 2 */
    M.stuck_off = -1;
    rf_fl_scan_t sc;
    rf_fl_log_scan(g_fl + RF_FLASH_SLOTLOG_OFF, &rf_fl_slog, &sc);
    fill_rand(g_fl + RF_FLASH_SLOTLOG_OFF + (uint32_t)sc.n_used * 16u, 16u);   /* stale: rewrite with records */
    rf_fl_log_scan(g_fl + RF_FLASH_JLOG_OFF, &rf_fl_jlog, &sc);
    fill_rand(g_fl + RF_FLASH_JLOG_OFF + (uint32_t)sc.n_used * 16u, 16u);
}
static void wd_boot(uint32_t erase_us, uint32_t page_us, bool c1_runs, uint32_t *paces, uint64_t *gap,
                    uint64_t *dur)
{
    wd_boot_setup();
    g_erase_us = erase_us;
    g_page_us = page_us;
    g_c1_runs_in_wait = c1_runs;
    const uint32_t p0 = rf_store_wd_paces();
    model_reset_counters();
    g_last_feed = g_now;
    g_max_feed_gap = 0u;
    const uint64_t t0 = g_now;
    power_on();
    *dur = g_now - t0;
    *paces = rf_store_wd_paces() - p0;
    *gap = g_max_feed_gap;
    g_erase_us = g_page_us = 0u;
    g_c1_runs_in_wait = true;
    const rf_store_boot_report_t *rp = rf_store_last_boot();
    CHECK(rp->log.slog_rewritten && rp->log.jlog_rewritten && rp->log.jr == RF_JR_REPLAY && rp->formatted &&
          rp->vol_ok && rf_core1_storage_ready(), "wd: the long STORE_BOOT ran every step (prims %u)", M.prims);
}
static void test_wd_pace(void)
{
    uint32_t paces;
    uint64_t gap, dur;
    /* typical times (erase 45 ms, page 0.4 ms): no pacing, the gap is the op */
    wd_boot(45000u, 400u, true, &paces, &gap, &dur);
    printf("  wd: typical: STORE_BOOT %llu ms, feed gap %llu ms, paces %u\n", (unsigned long long)(dur / 1000u),
           (unsigned long long)(gap / 1000u), paces);
    CHECK(paces == 0u && gap < 1000000u, "wd typical: no pacing (paces %u, gap %llu us)", paces, (unsigned long long)gap);
    /* datasheet worst: the op is ~3.86 s; the feed gap stays within the pacing bound */
    wd_boot(400000u, 3000u, true, &paces, &gap, &dur);
    printf("  wd: worst: STORE_BOOT %llu ms, feed gap %llu ms, paces %u\n", (unsigned long long)(dur / 1000u),
           (unsigned long long)(gap / 1000u), paces);
    const uint64_t bound = (uint64_t)(RF_APP_WDT_PACE_MS + 448u + RF_APP_WDT_PACE_WAIT_MS + 2u) * 1000u;
    CHECK(dur > 3800000u, "wd worst: STORE_BOOT is %llu ms (> 3.8 s)", (unsigned long long)(dur / 1000u));
    CHECK(paces >= 1u && gap <= bound && gap < (uint64_t)RF_APP_WDT_MS * 1000u,
          "wd worst: feed gap %llu ms <= %llu ms (paces %u)", (unsigned long long)(gap / 1000u),
          (unsigned long long)(bound / 1000u), paces);
    /* a hung core1: core0 waits at most RF_APP_WDT_PACE_WAIT_MS per op, then goes on (the watchdog fires) */
    wd_boot(400000u, 3000u, false, &paces, &gap, &dur);
    printf("  wd: hung core1: STORE_BOOT %llu ms, paces %u\n", (unsigned long long)(dur / 1000u), paces);
    CHECK(paces >= 1u && dur <= 3860000u + (uint64_t)paces * (RF_APP_WDT_PACE_WAIT_MS * 1000u + RF_APP_WDT_PACE_POLL_US) + 20000u,
          "wd hung core1: bounded waits only (%u paces, %llu ms)", paces, (unsigned long long)(dur / 1000u));
}

int main(void)
{
    M.stuck_off = -1;
    test_rules();
    test_start_gate();
    test_epwrite();
    test_settings();
    test_jflush();
    test_first_boot();
    test_review_fixes();
    test_felica_replay();
    test_format_replay();
    test_wd_pace();
    CHECK(M.outside == 0u && M.bad_src == 0u, "all primitives inside flash_safe_execute with SRAM sources");
    printf("fwtest_store: %d checks, %d failures; cut cases: EpWrite %u (old %u, new %u, torn %u, unknown-old %u), "
           "settings %u (old %u, new %u), block 0 %u (old %u, new %u, replayed %u), first boot %u\n",
           g_checks, g_fail, g_ep_cases, g_ep_old, g_ep_new, g_ep_torn, g_ep_unknown_old, g_set_cases, g_set_old,
           g_set_new, g_j_cases, g_j_old, g_j_new, g_j_replays, g_fb_cases);
    return g_fail ? EXIT_FAILURE : EXIT_SUCCESS;
}

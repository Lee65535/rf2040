// SPDX-License-Identifier: MIT
/* fwtest_usb_msc (docs/m3-design.md §7.1-§7.3, §11 S5 "done when", §12.2; M3-S5).
 *
 * MSC over the FAT12 volume through the REAL runtime: src/host/usb_app.c, usb_msc.c, usb_desc.c,
 * usb_cdc.c (linked, idle here) over the mock TinyUSB (mock_tusb.c: the real TinyUSB headers, a scripted
 * host), src/app/rf_core1.c (wait, response routing, the FAT pre-flush hold), rf_dispatch.c, and the S2
 * store (rf_store.c incl. S5's FILE_PROGRAM / FILE reads, rf_flash.c, rf_flash_park.c with
 * RF_APP_FLASH_PARK = 0, rf_tagstore.c, rf_settings_flash.c, rf_arena.c) over a 2 MB NOR model; regmap,
 * mailbox, status slot, fat12, rf_filerec, rf_flash_allow from M3_PURE. Mocked: the RF layer, the
 * personality runtime (a start records the image it got), the other slices' hooks.
 * One virtual clock: core1 runs a tick + rf_core1_step per 0.5 ms; inside a TinyUSB callback core1
 * waits in rf_core1_wait, whose WFE (rf_core1_host_wfe) lets 100 us pass, runs core0 (unless the test
 * holds it) and raises core1's tick on each ms boundary. A flash erase can take g_erase_us.
 *
 * Proves:
 *   gate       usb_msc_flash_allowed from bus events (§7.1): no host / charger / never configured (2 s
 *              after init), mounted (>= 1 s), unmounted (>= 2 s), suspended (at once); the regmap
 *              backend's stale step clock does not open it early (D-S5.6); no flush is posted while it
 *              is closed, the dirty buffer is posted once it opens
 *   boot       blank flash: TEST UNIT READY 02/3A/00 until STORE_BOOT is answered (the first-boot format
 *              through the journalled flush), then ready; INQUIRY / READ CAPACITY; the image passes
 *              tools/fat12_check.py
 *   dbuf       double buffer: a 16-sector write over two erase blocks posts the first block when the
 *              second starts and never stalls; idle flush after 1 s; reads overlay DIRTY and LENT data;
 *              a re-write of a block whose flush is in flight starts from the in-flight copy
 *   stall      both buffers busy (core0 held): write10 returns 0 at most once per core1 tick (each 0 is a
 *              wait of >= 1 tick), the watchdog is fed meanwhile, the write completes once core0 runs
 *   sync       SYNCHRONIZE CACHE and eject complete only after the flush responses (core0 held: the
 *              command stays open); power cut right after: the data is on flash (and is lost without
 *              the sync: the control); eject -> NOT READY until load / a new mount; a failing flush ->
 *              03/0C/00 once (3 tries, then dropped); a sync that cannot finish -> 03/0C/00; unknown
 *              command -> 05/20/00; out-of-range LBA fails
 *   file       FILE_TAG records end to end (§7.3): a host writes ISO14A/MF1_4B4K.BIN (2 records of 4 KB,
 *              fragmented over 4 erase blocks) through MSC; I2C Mode 0x0406 TAG_START and EpWrite 2 read
 *              record 1; EpWrite 1 (FILE_PROGRAM) writes a new record 1 back (3 erase blocks, metadata
 *              untouched), MSC reads it, UNIT ATTENTION 06/28/00 once, the image passes fat12_check.py;
 *              coherence: a host write still in the cache is flushed before a FILE TAG_START (be_post
 *              hold; with core0 busy the TAG_START is posted right behind the flush, D-S5.3) and the session
 *              gets the new bytes; core0's defence: a FILE read / FILE_PROGRAM with
 *              msc_dirty set -> 0x0040; a record past EOF -> 0x0040
 *   felica     USB CDC WriteRegister starts a packed, fragmented Lite-S record created over MSC.
 *              Explicit save changes only that record. Restart loads the saved bytes.
 *   ftype      (review round 2, D-S5.11) a FILE session of type 0x06 runs while Mode names 0x07 (stored
 *              by a write from 0x0000, no TAG_START): EpWrite 1 writes the window into MF1_7B4K.BIN, the
 *              session is stopped, not exported; MF1_4B4K.BIN unchanged
 *   format     console format rule (§7.1): refused while mounted, allowed after an eject >= 1 s or with
 *              no host; the volume is formatted again, UNIT ATTENTION once; (review round 2, D-S5.10)
 *              a /format that gave up waiting: a host write into block 0 waits for the queued FAT_FORMAT
 *              and lands on the formatted image
 *   tagoff     (final-review fix 4, §15.20) the tag-off sniff start reads ISO14A/MF1_4B1K.BIN: held for a
 *              cached host write to it (flush first), fenced (D-S5.10) until core0 answered, core0 reads
 *              the host's bytes (before the fix: refused, default card)
 *   park       no TinyUSB callback and no tud_task while core1 is parked for a flash op (all scenarios) */
#define _DEFAULT_SOURCE
#include "hal/rf_leds.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>

#include "pico/stdlib.h"
#include "pico/flash.h"
#include "hardware/flash.h"

#include "mock_tusb.h"
#include "usb_app.h"
#include "usb_desc.h"
#include "rf_app_cfg.h"
#include "rf_app_hooks.h"
#include "rf_stats.h"
#include "rf_dispatch.h"
#include "rf_core1.h"
#include "rf_status.h"
#include "rf_mailbox.h"
#include "rf_log.h"
#include "rf_pers.h"
#include "rf_reader.h"
#include "rf_settings.h"
#include "rf_flash.h"
#include "rf_flash_allow.h"
#include "rf_store.h"
#include "rf_filerec.h"
#include "host_link.h"
#include "nfcstatus.h"
#include "regmap.h"
#include "fat12.h"
#include "pn532_frame.h"

int g_irq_depth, g_irq_errors;   /* hardware/sync.h mock */

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 80) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

/* ---------------------------------------------------------------- clock / the two cores */
static uint64_t g_now = 1000u;
static uint64_t g_tick_at = 2000u;
static uint64_t g_c0_hold_until;     /* core0 does not run before this time (a long op elsewhere) */
static uint32_t g_feeds, g_wfe, g_erase_us;
uint32_t time_us_32(void) { return (uint32_t)g_now; }
uint64_t time_us_64(void) { return g_now; }
void busy_wait_us_32(uint32_t us) { g_now += us; }
bool rf_dispatch_host_alarm_armed(void) { return false; }
void rf_dispatch_host_wfe(void) {}
void rf_core1_host_feed(void) { g_feeds++; }
volatile bool rf_core1_host_stop;
static bool c0_held(void) { return g_now < g_c0_hold_until; }
static void tick_due(void)
{
    if (g_now >= g_tick_at) {
        rf_core1_tick();
        g_tick_at = g_now - g_now % 1000u + 1000u;
    }
}
/* core1 asleep (rf_core1_wait inside a TinyUSB callback, or the idle loop): time passes, core0 runs */
void rf_core1_host_wfe(void)
{
    g_wfe++;
    if (!c0_held()) (void)rf_dispatch_iter();
    g_now += 100u;
    tick_due();
}
static void run(unsigned ms)
{
    const uint64_t end = g_now + (uint64_t)ms * 1000u;
    while (g_now < end) {
        if (!c0_held()) (void)rf_dispatch_iter();
        tick_due();
        (void)rf_core1_step((uint32_t)g_now);
        g_now += 500u;
    }
}
static uint32_t now_ms(void) { return rf_fa_ms(g_now); }

/* ---------------------------------------------------------------- flash model (2 MB NOR) */
static uint8_t g_fl[RF_FLASH_SIZE_MIN];
uint8_t *rf_flash_host_mem = g_fl;
bool rf_flash_host_masked(void) { return false; }
static int32_t g_stuck_off = -1;     /* a bit stuck at 1 (verify failure), -1 none */
static uint32_t g_erases, g_programs, g_outside;
void flash_range_erase(uint32_t off, size_t count)
{
    if (!mock_flash_parked) g_outside++;
    CHECK(off % FLASH_SECTOR_SIZE == 0u && count == FLASH_SECTOR_SIZE && off + count <= sizeof g_fl, "erase %06x", off);
    g_erases++;
    g_now += g_erase_us;
    memset(g_fl + off, 0xFF, count);
}
void flash_range_program(uint32_t off, const uint8_t *data, size_t count)
{
    if (!mock_flash_parked) g_outside++;
    CHECK(off % FLASH_PAGE_SIZE == 0u && count % FLASH_PAGE_SIZE == 0u && off + count <= sizeof g_fl, "program %06x", off);
    g_programs++;
    for (size_t i = 0; i < count; i++) {
        uint8_t v = data[i];
        if (g_stuck_off >= 0 && off + i == (uint32_t)g_stuck_off) v |= 1u;
        g_fl[off + i] &= v;
    }
}
static uint8_t *vol(uint32_t lba) { return g_fl + RF_FLASH_FAT_OFF + lba * 512u; }
static bool parked(void) { return mock_flash_parked; }

/* ---------------------------------------------------------------- RF layer / personality mocks */
static unsigned g_pers_start, g_pers_export;
static rf_pers_kind_t g_started_kind;
static uint8_t g_pers_img[4096];          /* the live tag image: a test changes it as a reader write would */
static uint32_t g_pers_len;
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
    g_started_kind = d->kind;
    g_pers_start++;
    g_pers_len = len < sizeof g_pers_img ? len : sizeof g_pers_img;
    memcpy(g_pers_img, img, g_pers_len);
    g_pers_running = true;
    return RF_OK;
}
rf_status_t rf_pers_run(uint32_t chunk_us, rf_pers_stats_t *acc) { (void)chunk_us; (void)acc; return RF_OK; }
void rf_pers_stop(void) { g_pers_running = false; }
rf_status_t rf_pers_resume(void) { g_pers_running = true; return RF_OK; }
uint32_t rf_pers_export(uint8_t *img, uint32_t max)
{
    if (img == (uint8_t *)0 || max < g_pers_len) return 0u;
    g_pers_export++;
    memcpy(img, g_pers_img, g_pers_len);
    return g_pers_len;
}
rf_pers_kind_t rf_pers_loaded(void) { return RF_PERS_NONE; }
bool rf_pers_running(void) { return g_pers_running; }
void rf_pers_set_cal_cancel(bool (*cancel)(void)) { (void)cancel; }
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

/* ---------------------------------------------------------------- the other slices' hooks */
int32_t rf_hook_mf1_exec(rf_mf1_job_t *j, uint16_t *nfc_status, uint16_t *rx_len)
{
    (void)j; *nfc_status = 0u; *rx_len = 0u;
    return (int32_t)RF_RC_REJECTED;
}
const void *rf_hook_pn532_be(void **ctx) { *ctx = (void *)0; return (const void *)0; }
/* final-review fix 4 (§15.20): the tag-off sniff start's FAT read, as sniff14a.c tagoff_start does it
 * (ISO14A/MF1_4B1K.BIN record TagAddr through the real rf_store rf_hook_file_read); its default-card
 * fallback is what a failed read leads to (g_sniff_file_ok not counted) */
static unsigned g_sniff_starts, g_sniff_file_ok;
static uint8_t g_sniff_img[4096];
int32_t rf_hook_sniff_start(const rf_req_t *rq)
{
    if (rq->a[0] != 0x0006u) return (int32_t)RF_RC_REJECTED;
    rf_pers_desc_t d;
    g_sniff_starts++;
    if (rf_pers_lookup(0x0404u, 0u, &d) && rf_hook_file_read(&d, rq->a[1], g_sniff_img, 4096u)) g_sniff_file_ok++;
    return (int32_t)RF_RC_OK;
}
void rf_hook_sniff_stop(void) {}
bool rf_hook_sniff_active(void) { return false; }
void rf_hook_sniff_step(uint32_t chunk_us) { (void)chunk_us; }
uint32_t rf_hook_stats_c0(void *dst, uint32_t max) { (void)dst; (void)max; return 0u; }   /* M3-S7c /stats (rf_stats_c0.c in the app) */
/* M3-S7c: usb_cdc.c's /stats needs the core1 groups (rf_stats_c1.c) and S7b's hook: none here */
bool rf_stats_c1_group(uint32_t i, rf_stats_vals_t *out) { (void)i; (void)out; return false; }
bool rf_hook_stats_more(uint32_t i, struct rf_stats_vals *out) { (void)i; (void)out; return false; }
void rf_hook_i2c_init(void *rm) { (void)rm; }
void rf_hook_i2c_poll(void) {}
void rf_hook_host_init(const void *settings) { (void)settings; }
void rf_hook_host_poll(uint32_t now_us) { (void)now_us; }
bool rf_hook_host_rsp(const rf_rsp_t *rs) { (void)rs; return true; }
uint32_t rf_hook_log_sink(const uint8_t *b, uint32_t n) { (void)b; return n; }
bool rf_hook_log_sink_on(void) { return false; }
bool rf_hook_settings_read(void *out) { (void)out; return false; }
static hl_lock_t g_hl;
const hl_lock_t *host_link_lock(void) { return &g_hl; }
static unsigned g_reboots;
void usb_cdc_host_reboot(bool bootsel) { (void)bootsel; g_reboots++; }

/* ---------------------------------------------------------------- harness */
static void power_on(void)
{
    mtu_reset();
    mtu_parked = parked;
    rf_mb_init();
    rf_status_init(-1);
    rf_log_reset();
    rf_dispatch_init();
    rf_core1_boot_args.settings = rf_settings_load();
    rf_core1_boot_args.usb_serial = "0011223344556677";
    rf_hook_core1_park_init();
    rf_core1_init();
    g_c0_hold_until = 0u;
    run(5u);
}
static void blank(void) { memset(g_fl, 0xFF, sizeof g_fl); }
static void mount_open(void)          /* configured and the gate open (>= 1 s) */
{
    mtu_plug_mount();
    run(1100u);
    CHECK(usb_msc_flash_allowed(), "gate open 1.1 s after the mount");
}
static int scsi_wait(unsigned max_ms)
{
    for (unsigned i = 0; i < max_ms * 2u && mtu.status == MTU_BUSY; i++) run(1u);
    return mtu.status;
}
static int w10(uint32_t lba, uint32_t n, const uint8_t *b) { mtu_scsi_write(lba, n, b); return scsi_wait(10000u); }
static int r10(uint32_t lba, uint32_t n, uint8_t *b) { mtu_scsi_read(lba, n, b); return scsi_wait(1000u); }
static int tur(void) { mtu_scsi_simple(MTU_TUR); return scsi_wait(100u); }
static int sync_(void) { mtu_scsi_simple(MTU_SYNC); return scsi_wait(5000u); }
static bool sense(uint8_t k, uint8_t asc, uint8_t ascq) { return mtu.sense_key == k && mtu.asc == asc && mtu.ascq == ascq; }
static uint8_t msc_dirty_slot(void)
{
    rf_status_slot_t sl;
    rf_status_get(&sl);
    return sl.msc_dirty;
}
static void pattern(uint8_t *b, uint32_t n, uint32_t seed)
{
    for (uint32_t i = 0; i < n; i++) b[i] = (uint8_t)((i * 31u + seed * 17u + (i >> 9) * 7u) ^ (seed >> 3));
}

static char g_dir[512];
static const char *g_py;
static int py_check(const char *tag)
{
    char path[700], cmd[2048];
    snprintf(path, sizeof path, "%s/%s", g_dir, tag);
    FILE *f = fopen(path, "wb");
    if (f == (FILE *)0) return -1;
    const size_t w = fwrite(vol(0), 1, RF_FLASH_FAT_SIZE, f);
    if (fclose(f) != 0 || w != RF_FLASH_FAT_SIZE) return -1;
    snprintf(cmd, sizeof cmd, "\"%s\" -I ../../tools/fat12_check.py -q \"%s\" > \"%s.log\" 2>&1", g_py, path, path);
    const int rc = system(cmd);
    return rc == -1 ? -1 : WEXITSTATUS(rc);
}

/* regmap access as the I2C slave would commit it */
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
static uint8_t rm_get(uint16_t a)
{
    rm_cursor_t c = { a, 0u, 0u };
    return rm_read_at(rf_core1_rm(), &c);
}
static uint16_t rm_get16(uint16_t a) { return (uint16_t)(rm_get(a) | (rm_get((uint16_t)(a + 1u)) << 8)); }
static void rm_read(uint16_t a, uint8_t *b, uint32_t n)
{
    rm_cursor_t c = { a, 0u, 0u };
    for (uint32_t i = 0; i < n; i++) b[i] = rm_read_at(rf_core1_rm(), &c);
}
static uint16_t status_now(void) { return rm_get16(RM_A_NFCSTATUS); }
static bool settle(void)
{
    for (unsigned i = 0; i < 4000u; i++) {
        run(1u);
        if (rm_idle(rf_core1_rm()) && rf_mb_req_count(RF_LANE_FLASH) == 0u && rf_mb_req_count(RF_LANE_REQ) == 0u &&
            rf_mb_inflight() == 0u && (status_now() & RM_ST_BUSY) == 0u)
            return true;
    }
    return false;
}

/* ================================================================ gate */
static void test_gate(void)
{
    blank();
    power_on();                                   /* usb_app_init at ~t0 */
    const uint32_t t0 = now_ms();
    CHECK(!usb_msc_flash_allowed(), "no host yet, < 2 s: closed");
    while (now_ms() - t0 < 1900u) run(10u);
    CHECK(!usb_msc_flash_allowed(), "1.9 s without a mount: closed");
    run(200u);
    CHECK(usb_msc_flash_allowed(), "no mount within 2 s (no host / charger / never configured): open");
    /* mounted: closed for 1 s */
    mtu_plug_mount();
    run(1u);
    const uint32_t tm = now_ms();
    CHECK(!usb_msc_flash_allowed(), "mounted < 1 s: closed");
    CHECK(mtu.led_mounted && !mtu.led_suspended, "status LED follows USB state");
    /* D-S5.6: the regmap backend passes core1's step clock, which may lag the mount stamp */
    CHECK(!rf_hook_flash_allowed(tm - 1u) && !rf_hook_flash_allowed(tm - 5u),
          "a step clock behind the mount stamp does not open the gate");
    /* a host write while closed: stays in the cache (no flush posted) */
    static uint8_t b[512];
    pattern(b, sizeof b, 3u);
    CHECK(w10(40u, 1u, b) == MTU_PASS, "write while the gate is closed");
    const uint32_t posts0 = usb_msc_stats()->flush_posts;
    while (now_ms() - tm < 950u) run(10u);
    CHECK(usb_msc_stats()->flush_posts == posts0 && msc_dirty_slot() == 1u && !usb_msc_flash_allowed(),
          "no flush while closed (posts %u, dirty %u)", usb_msc_stats()->flush_posts, msc_dirty_slot());
    CHECK(memcmp(vol(40), b, 512) != 0, "not on flash yet");
    while (now_ms() - tm < 1100u) run(10u);
    CHECK(usb_msc_flash_allowed(), "mounted >= 1 s: open");
    run(50u);
    CHECK(usb_msc_stats()->flush_posts == posts0 + 1u && msc_dirty_slot() == 0u && memcmp(vol(40), b, 512) == 0,
          "the dirty buffer is posted once the gate opens (idle >= 1 s) and lands on flash");
    /* suspended: open at once; resume: the mounted rule again */
    mtu_plug_mount();                             /* a re-enumeration: mount stamp now */
    run(1u);
    CHECK(!usb_msc_flash_allowed(), "re-mount: closed");
    mtu_suspend(true);
    run(1u);
    CHECK(usb_msc_flash_allowed(), "suspended: open");
    CHECK(mtu.led_suspended, "status LED follows USB state");
    mtu_suspend(false);
    run(1u);
    CHECK(!usb_msc_flash_allowed(), "resumed within 1 s of the mount: closed");
    CHECK(mtu.led_mounted && !mtu.led_suspended, "status LED follows USB state");
    run(1000u);
    CHECK(usb_msc_flash_allowed(), "resumed, mounted >= 1 s: open");
    /* unmounted: closed for 2 s */
    mtu_unplug();
    run(1u);
    const uint32_t tu = now_ms();
    CHECK(!usb_msc_flash_allowed(), "unmounted < 2 s: closed");
    while (now_ms() - tu < 1950u) run(10u);
    CHECK(!usb_msc_flash_allowed(), "unmounted 1.95 s: closed");
    run(100u);
    CHECK(usb_msc_flash_allowed(), "unmounted >= 2 s: open");
    /* EpWrite 1 waits for the gate (regmap flash_allowed = usb_msc_flash_allowed) */
    mtu_plug_mount();
    run(1u);
    static uint8_t img[4096];
    memset(img, 0xA5, sizeof img);
    rm_put16(RM_A_TAGADDR, 0x1000u);
    rm_put(RM_WINDOW, img, 64u);
    rm_put8(RM_A_EPWRITE, 1u);
    run(300u);
    CHECK(rm_get(RM_A_EPWRITE) == 1u && rf_store_stats()->slot_programs == 0u, "EpWrite 1 waits while closed");
    run(900u);
    CHECK(settle() && rm_get(RM_A_EPWRITE) == 0u && rf_store_stats()->slot_programs == 1u,
          "EpWrite 1 runs once the gate opens");
    /* review fix (D-S5.13): a bus reset reaches no callback in TinyUSB 0.18 (mtu_bus_reset) */
    run(1100u);
    CHECK(usb_msc_flash_allowed(), "mounted >= 1 s: open (before the resets)");
    mtu_suspend(true);                            /* the host goes away: bus idle -> suspend */
    run(1u);
    CHECK(usb_msc_flash_allowed(), "suspended: open");
    mtu_bus_reset();                              /* replugged (the board kept power): reset, no callback */
    run(1u);
    CHECK(!usb_msc_flash_allowed(), "suspend -> bus reset: closed while the host re-enumerates");
    CHECK(!mtu.led_mounted && !mtu.led_suspended, "status LED follows USB state");
    run(50u);
    mtu_plug_mount();
    run(50u);
    CHECK(!usb_msc_flash_allowed(), "mounted 50 ms after the reset: closed");
    run(1000u);
    CHECK(usb_msc_flash_allowed(), "mounted >= 1 s after the reset: open");
    static uint8_t rb[512];
    pattern(rb, sizeof rb, 4u);
    CHECK(w10(41u, 1u, rb) == MTU_PASS, "write before a reset while configured");
    const uint32_t posts1 = usb_msc_stats()->flush_posts;
    mtu_bus_reset();                              /* a host port reset, no suspend */
    run(1u);
    const uint32_t tr = now_ms();
    CHECK(!usb_msc_flash_allowed(), "bus reset while configured: closed");
    while (now_ms() - tr < 1950u) run(10u);
    CHECK(!usb_msc_flash_allowed() && usb_msc_stats()->flush_posts == posts1 && msc_dirty_slot() == 1u,
          "no mount within 1.95 s of the reset: closed, nothing flushed");
    run(100u);
    CHECK(usb_msc_flash_allowed(), "no mount 2 s after the reset: open (the unmounted rule)");
    run(50u);
    CHECK(usb_msc_stats()->flush_posts == posts1 + 1u && memcmp(vol(41), rb, 512) == 0,
          "the cached write is flushed once the gate opens");
}

/* ================================================================ boot */
static void test_boot(void)
{
    blank();
    mtu_reset();
    mtu_parked = parked;
    rf_mb_init();
    rf_status_init(-1);
    rf_log_reset();
    rf_dispatch_init();
    rf_core1_boot_args.settings = rf_settings_load();
    rf_core1_boot_args.usb_serial = "0011223344556677";
    rf_hook_core1_park_init();
    g_c0_hold_until = g_now + 200000u;            /* core0 still booting: STORE_BOOT not answered */
    rf_core1_init();
    mtu_plug_mount();
    run(20u);
    CHECK(tur() == MTU_FAIL && sense(SCSI_SENSE_NOT_READY, 0x3A, 0x00), "TUR before STORE_BOOT: 02/3A/00");
    static uint8_t b[512];
    CHECK(r10(0u, 1u, b) == MTU_FAIL, "READ10 before STORE_BOOT fails");
    CHECK(w10(9u, 1u, b) == MTU_FAIL, "WRITE10 before STORE_BOOT fails");
    run(300u);
    CHECK(rf_core1_storage_ready() && rf_store_last_boot()->formatted && rf_store_stats()->flushes_jrnl >= 1u,
          "first boot: formatted through the journalled flush (jrnl %u)", rf_store_stats()->flushes_jrnl);
    CHECK(tur() == MTU_PASS, "TUR after STORE_BOOT: ready");
    CHECK(r10(0u, 1u, b) == MTU_PASS && b[510] == 0x55u && b[511] == 0xAAu && memcmp(b + 3, "MSDOS5.0", 8) == 0,
          "READ10 LBA 0: the boot sector");
    mtu_scsi_simple(MTU_INQUIRY);
    CHECK(scsi_wait(10u) == MTU_PASS, "INQUIRY");
#if RF2040_USB_COMPAT_STRINGS
    CHECK(memcmp(mtu_inq, "TinyUSB Mass Storage    1.0 ", 28) == 0, "INQUIRY compat strings");
#else
    CHECK(memcmp(mtu_inq, "rf2040  NFC Storage     1.0 ", 28) == 0, "INQUIRY default strings '%.28s'", mtu_inq);
#endif
    mtu_scsi_simple(MTU_CAPACITY);
    CHECK(scsi_wait(10u) == MTU_PASS && mtu_cap_blocks == 256u && mtu_cap_size == 512u, "READ CAPACITY 256 x 512");
    const int rc = py_check("usb_msc_boot.img");
    CHECK(rc == 0, "fat12_check.py on the first-boot volume: rc %d", rc);
}

/* ================================================================ dbuf */
static void test_dbuf(void)
{
    blank();
    power_on();
    mount_open();
    static uint8_t w[16 * 512], r[16 * 512];
    pattern(w, sizeof w, 11u);
    const usb_msc_stats_t s0 = *usb_msc_stats();
    mtu_scsi_write(8u, 16u, w);                   /* LBA 8..23 = erase blocks 1 and 2 */
    CHECK(scsi_wait(1000u) == MTU_PASS, "16-sector write");
    const usb_msc_stats_t *s = usb_msc_stats();
    CHECK(s->flush_posts == s0.flush_posts + 1u, "block 1 posted when block 2 started (%u)", s->flush_posts - s0.flush_posts);
    CHECK(mtu.w10_zero == 0u && s->write_waits == s0.write_waits, "no stall with core0 keeping up");
    CHECK(memcmp(vol(8), w, 8 * 512) == 0 && memcmp(vol(16), w + 8 * 512, 8 * 512) != 0,
          "block 1 on flash, block 2 still cached");
    CHECK(msc_dirty_slot() == 1u, "msc_dirty while block 2 is unposted");
    CHECK(r10(8u, 16u, r) == MTU_PASS && memcmp(r, w, sizeof w) == 0, "read back overlays the dirty buffer");
    run(1100u);
    CHECK(memcmp(vol(16), w + 8 * 512, 8 * 512) == 0 && usb_msc_stats()->idle_flushes > s0.idle_flushes &&
          msc_dirty_slot() == 0u, "idle flush after 1 s");
    /* LENT overlay and a re-write while the flush is in flight */
    static uint8_t a[512], c[512];
    pattern(a, 512u, 21u);
    pattern(c, 512u, 22u);
    g_c0_hold_until = g_now + 50000u;            /* core0 busy for 50 ms */
    CHECK(w10(24u, 1u, a) == MTU_PASS, "write block 3");
    CHECK(w10(32u, 1u, c) == MTU_PASS, "write block 4 (posts block 3, core0 busy: lent)");
    CHECK(memcmp(vol(24), a, 512) != 0, "block 3 not on flash yet (lent)");
    CHECK(r10(24u, 1u, r) == MTU_PASS && memcmp(r, a, 512) == 0, "read of block 3 overlays the lent copy");
    static uint8_t a2[512];
    pattern(a2, 512u, 23u);
    CHECK(w10(25u, 1u, a2) == MTU_PASS, "re-write block 3 while its flush is in flight");
    run(60u);
    CHECK(sync_() == MTU_PASS, "sync");
    CHECK(memcmp(vol(24), a, 512) == 0 && memcmp(vol(25), a2, 512) == 0 && memcmp(vol(32), c, 512) == 0,
          "flash: the first write of block 3 kept, the re-write added, block 4");
    /* review (test adequacy): a block both LENT and DIRTY, then two LENT copies of it; reads take the
     * DIRTY copy, else the newest LENT one, in either buffer order. core0 held throughout. */
    static uint8_t b6[512], b6n[512], b7[512], b7n[512];
    pattern(b6, 512u, 24u);
    pattern(b6n, 512u, 25u);
    g_c0_hold_until = g_now + 30000000u;
    CHECK(w10(48u, 1u, b6) == MTU_PASS, "block 6 into buffer 0");
    run(USB_MSC_IDLE_MS + 100u);                  /* idle flush: buffer 0 LENT (core0 held) */
    CHECK(usb_msc_dirty() && msc_dirty_slot() == 0u, "block 6 lent");
    CHECK(w10(49u, 1u, b6n) == MTU_PASS, "re-write of block 6 into buffer 1 from the lent copy");
    CHECK(r10(48u, 1u, r) == MTU_PASS && memcmp(r, b6, 512) == 0, "LBA 48 (both copies) = the first write");
    CHECK(r10(49u, 1u, r) == MTU_PASS && memcmp(r, b6n, 512) == 0, "LBA 49: the DIRTY copy, not the LENT one");
    run(USB_MSC_IDLE_MS + 100u);                  /* buffer 1 LENT too: two lent copies, the newer in 1 */
    CHECK(r10(48u, 2u, r) == MTU_PASS && memcmp(r, b6, 512) == 0 && memcmp(r + 512, b6n, 512) == 0,
          "two lent copies (newer in buffer 1): reads take the newer");
    g_c0_hold_until = 0u;
    CHECK(sync_() == MTU_PASS && memcmp(vol(48), b6, 512) == 0 && memcmp(vol(49), b6n, 512) == 0, "block 6 on flash");
    /* the other order: the newer copy in buffer 0 */
    pattern(b7, 512u, 26u);
    pattern(b7n, 512u, 27u);
    static uint8_t b5[512];
    pattern(b5, 512u, 28u);
    g_c0_hold_until = g_now + 30000000u;
    CHECK(w10(40u, 1u, b5) == MTU_PASS, "block 5 into buffer 0");
    CHECK(w10(56u, 1u, b7) == MTU_PASS, "block 7 into buffer 1 (block 5 posted)");
    run(USB_MSC_IDLE_MS + 100u);                  /* block 7 lent too */
    g_c0_hold_until = 0u;
    (void)rf_dispatch_iter();                     /* core0 runs one flush: block 5 (buffer 0) */
    g_c0_hold_until = g_now + 30000000u;
    run(1u);                                      /* its response frees buffer 0 */
    CHECK(w10(57u, 1u, b7n) == MTU_PASS, "re-write of block 7 into buffer 0 from the lent copy in buffer 1");
    CHECK(r10(57u, 1u, r) == MTU_PASS && memcmp(r, b7n, 512) == 0, "LBA 57: the DIRTY copy (buffer 0)");
    run(USB_MSC_IDLE_MS + 100u);
    CHECK(r10(56u, 2u, r) == MTU_PASS && memcmp(r, b7, 512) == 0 && memcmp(r + 512, b7n, 512) == 0,
          "two lent copies (newer in buffer 0): reads take the newer");
    g_c0_hold_until = 0u;
    CHECK(sync_() == MTU_PASS && memcmp(vol(56), b7, 512) == 0 && memcmp(vol(57), b7n, 512) == 0 &&
          memcmp(vol(40), b5, 512) == 0, "blocks 5 and 7 on flash, the newer copy last");
}

/* ================================================================ stall */
static void test_stall(void)
{
    blank();
    power_on();
    mount_open();
    static uint8_t w[24 * 512];
    pattern(w, sizeof w, 31u);
    g_c0_hold_until = g_now + 80000u;            /* core0 busy 80 ms */
    const uint32_t ticks0 = rf_core1_stats()->ticks, feeds0 = g_feeds;
    const uint64_t t0 = g_now;
    mtu.w10_zero = 0u;
    mtu.w10_zero_gap_min = UINT64_MAX;
    mtu_scsi_write(8u, 24u, w);                   /* blocks 1, 2, 3: the third finds no free buffer */
    run(40u);
    CHECK(mtu.status == MTU_BUSY && mtu.w10_zero >= 10u, "stalled while core0 is busy (%u zero returns)", mtu.w10_zero);
    const uint32_t ticks = rf_core1_stats()->ticks - ticks0;
    CHECK(mtu.w10_zero <= ticks + 1u, "at most one retry per core1 tick (%u zero returns, %u ticks)", mtu.w10_zero, ticks);
    CHECK(mtu.w10_zero_gap_min >= 100u, "each zero return slept in WFE first (min gap %llu us)",
          (unsigned long long)mtu.w10_zero_gap_min);
    CHECK(usb_msc_stats()->write_waits == mtu.w10_zero, "every zero return is a write_wait");
    CHECK(g_feeds > feeds0 + 20u, "the watchdog is fed during the stall (%u feeds)", g_feeds - feeds0);
    CHECK(scsi_wait(500u) == MTU_PASS && g_now >= g_c0_hold_until, "the write completes once core0 runs");
    CHECK(sync_() == MTU_PASS && memcmp(vol(8), w, sizeof w) == 0, "all 24 sectors on flash");
    (void)t0;
    /* slow flash (45 ms per erase): write a long run, sustained; never more retries than ticks */
    g_erase_us = 45000u;
    static uint8_t w2[64 * 512];
    pattern(w2, sizeof w2, 32u);
    const uint32_t tk0 = rf_core1_stats()->ticks, z0 = mtu.w10_zero;
    CHECK(w10(64u, 64u, w2) == MTU_PASS, "64 sectors with 45 ms erases");
    CHECK(mtu.w10_zero - z0 <= rf_core1_stats()->ticks - tk0 + 1u, "slow flash: retries <= ticks (%u / %u)",
          mtu.w10_zero - z0, rf_core1_stats()->ticks - tk0);
    CHECK(sync_() == MTU_PASS && memcmp(vol(64), w2, sizeof w2) == 0, "slow flash: data on flash after sync");
    g_erase_us = 0u;
}

/* ================================================================ sync / eject */
static void test_sync(void)
{
    blank();
    power_on();
    mount_open();
    static uint8_t a[512], r[512];
    pattern(a, 512u, 41u);
    /* SYNC completes only after the flush response: core0 held for 30 ms */
    CHECK(w10(50u, 1u, a) == MTU_PASS, "write");
    g_c0_hold_until = g_now + 30000u;
    const uint64_t hold_end = g_c0_hold_until;
    mtu_scsi_simple(MTU_SYNC);
    run(1u);                                      /* the callback blocks inside this step until done */
    CHECK(mtu.status == MTU_PASS && g_now >= hold_end && memcmp(vol(50), a, 512) == 0 && !usb_msc_dirty(),
          "SYNC done only after core0 wrote the data (status %d)", mtu.status);
    /* durability: power cut right after the sync */
    pattern(a, 512u, 42u);
    CHECK(w10(51u, 1u, a) == MTU_PASS && sync_() == MTU_PASS, "write + sync");
    power_on();                                   /* power cut and reboot (RAM lost) */
    CHECK(memcmp(vol(51), a, 512) == 0, "synced data survives a power cut");
    mount_open();
    static uint8_t lost[512];
    pattern(lost, 512u, 43u);
    CHECK(w10(52u, 1u, lost) == MTU_PASS, "write without sync");
    run(100u);
    power_on();
    CHECK(memcmp(vol(52), lost, 512) != 0, "control: unsynced data within the idle time is lost at a power cut");
    /* review fix (D-S5.12): durability without SYNCHRONIZE CACHE (a host that assumes write-through) */
    mount_open();
    pattern(a, 512u, 47u);
    CHECK(w10(70u, 1u, a) == MTU_PASS, "write");
    mtu_scsi_startstop(false, false);             /* a stop (Start 0, LoEj 0), e.g. sg_start --stop */
    CHECK(scsi_wait(100u) == MTU_PASS && tur() == MTU_PASS, "stop: passes, no eject");
    power_on();
    CHECK(memcmp(vol(70), a, 512) == 0, "a stop syncs: the data survives a power cut");
    mount_open();
    pattern(a, 512u, 48u);
    CHECK(w10(71u, 1u, a) == MTU_PASS, "write");
    mtu_suspend(true);                            /* the host suspends (unplug of a self-powered board) */
    run(100u);
    power_on();
    CHECK(memcmp(vol(71), a, 512) == 0, "a suspend flushes at once: the data survives a power cut 100 ms later");
    mount_open();
    pattern(a, 512u, 49u);
    CHECK(w10(72u, 1u, a) == MTU_PASS, "write");
    run(350u);                                    /* a Linux `sync` returns; the user unplugs */
    power_on();
    CHECK(memcmp(vol(72), a, 512) == 0, "idle flush: on flash 350 ms after the last write without a SYNC");
    /* eject */
    mount_open();
    pattern(a, 512u, 44u);
    CHECK(w10(53u, 1u, a) == MTU_PASS, "write");
    g_c0_hold_until = g_now + 20000u;
    mtu_scsi_startstop(false, true);
    run(1u);
    CHECK(mtu.status == MTU_PASS && memcmp(vol(53), a, 512) == 0, "eject completes after the flush");
    CHECK(tur() == MTU_FAIL && sense(SCSI_SENSE_NOT_READY, 0x3A, 0x00), "ejected: NOT READY 02/3A/00");
    CHECK(r10(53u, 1u, r) == MTU_FAIL, "ejected: READ10 fails");
    mtu_scsi_startstop(true, true);
    CHECK(scsi_wait(10u) == MTU_PASS && tur() == MTU_PASS, "load: ready again");
    mtu_scsi_startstop(false, true);
    CHECK(scsi_wait(100u) == MTU_PASS && tur() == MTU_FAIL, "ejected again");
    mtu_plug_mount();
    run(2u);
    CHECK(tur() == MTU_PASS, "a new mount reloads the medium");
    mtu_scsi_startstop(false, false);
    CHECK(scsi_wait(10u) == MTU_PASS && tur() == MTU_PASS, "START STOP without LoEj: no eject");
    /* a failing flush: 3 tries, dropped, the next SYNC reports 03/0C/00 once */
    run(1100u);
    g_stuck_off = (int32_t)(RF_FLASH_FAT_OFF + 7u * 4096u + 100u);
    pattern(a, 512u, 45u);
    a[100] &= 0xFEu;                              /* needs bit 0 low where it sticks at 1 */
    CHECK(w10(56u, 1u, a) == MTU_PASS, "write into the failing block");
    const uint32_t e0 = usb_msc_stats()->flush_err;
    CHECK(sync_() == MTU_FAIL && sense(SCSI_SENSE_MEDIUM_ERROR, 0x0C, 0x00), "SYNC with a failing flush: 03/0C/00");
    CHECK(usb_msc_stats()->flush_err - e0 == USB_MSC_FLUSH_TRIES && !usb_msc_dirty(),
          "3 tries, then dropped (%u errors)", usb_msc_stats()->flush_err - e0);
    g_stuck_off = -1;
    CHECK(sync_() == MTU_PASS, "the error is reported once");
    /* review (test adequacy): a failing flush of an older copy while a newer copy of the same block is
     * DIRTY, the older one in the higher buffer index: the older is dropped (no write error), the newer
     * lands last */
    static uint8_t o56[512], o57[512], n57[512];
    pattern(o56, 512u, 50u);
    pattern(o57, 512u, 51u);
    pattern(n57, 512u, 52u);
    o57[100] &= 0xFEu;                            /* the older copy needs bit 0 low where it sticks */
    n57[100] |= 0x01u;                            /* the newer one does not */
    static uint8_t b48[512];
    pattern(b48, 512u, 53u);
    run(USB_MSC_IDLE_MS + 100u);                  /* both buffers free */
    g_c0_hold_until = g_now + 30000000u;
    CHECK(w10(48u, 1u, b48) == MTU_PASS, "block 6 into buffer 0");
    static uint8_t two[1024];
    memcpy(two, o56, 512);
    memcpy(two + 512, o57, 512);
    CHECK(w10(56u, 2u, two) == MTU_PASS, "block 7 (older copy) into buffer 1, block 6 posted");
    run(USB_MSC_IDLE_MS + 100u);                  /* block 7 lent too */
    g_stuck_off = (int32_t)(RF_FLASH_FAT_OFF + 7u * 4096u + 512u + 100u);
    const usb_msc_stats_t sn = *usb_msc_stats();
    const uint32_t zn = mtu.w10_zero;
    g_c0_hold_until = g_now + 20000u;             /* 20 ms more, then block 6 OK (buffer 0 free), block 7 fails */
    mtu_scsi_write(57u, 1u, n57);                 /* both buffers lent: waits (inside tud_task) */
    for (unsigned i = 0; i < 2000u && (mtu.status == MTU_BUSY || usb_msc_stats()->flush_err == sn.flush_err); i++)
        run(1u);
    CHECK(mtu.status == MTU_PASS && mtu.w10_zero > zn && usb_msc_stats()->flush_err == sn.flush_err + 1u,
          "the re-write waited, then done; the older copy's flush failed (%u)",
          usb_msc_stats()->flush_err - sn.flush_err);
    g_stuck_off = -1;
    CHECK(sync_() == MTU_PASS, "SYNC passes: a superseded copy's failure is no write error");
    CHECK(memcmp(vol(56), o56, 512) == 0 && memcmp(vol(57), n57, 512) == 0 && memcmp(vol(48), b48, 512) == 0,
          "flash: LBA 56 kept, LBA 57 the newer data");
    CHECK(usb_msc_stats()->flush_drop == sn.flush_drop + 1u, "the superseded copy dropped (%u)",
          usb_msc_stats()->flush_drop - sn.flush_drop);
    CHECK(sync_() == MTU_PASS, "the next SYNC passes too");
    /* review check (D-S5.5 bound): a SYNC that needs a 200 ms chunk plus two journalled block-0 flushes at
     * D-S2.3's worst (1.35 s each, 2.9 s wall) completes: the parked flash time raises no core1 tick */
    static uint8_t f1[512], f2[512];
    CHECK(r10(1u, 1u, f1) == MTU_PASS, "read FAT sector 1");
    memcpy(f2, f1, 512);
    f1[511] ^= 0x5Au;                             /* unused tail of the FAT: harmless */
    f2[511] ^= 0xA5u;
    const uint32_t er0 = g_erases, jr0 = rf_store_stats()->flushes_jrnl;
    g_c0_hold_until = g_now + 30000000u;
    CHECK(w10(1u, 1u, f1) == MTU_PASS, "block 0 written");
    run(USB_MSC_IDLE_MS + 100u);                  /* lent */
    CHECK(w10(2u, 1u, f2) == MTU_PASS, "block 0 re-written while its flush waits (a second copy)");
    g_erase_us = 675000u;                         /* 2 erases (programs take no time here) = D-S2.3's 1.35 s */
    g_c0_hold_until = g_now + 200000u;            /* a 200 ms tag chunk first */
    const uint64_t tj = g_now;
    mtu_scsi_simple(MTU_SYNC);
    run(1u);
    const uint64_t dt = g_now - tj;
    CHECK(mtu.status == MTU_PASS, "SYNC over two worst-case journalled block-0 flushes passes (%llu ms)",
          (unsigned long long)(dt / 1000u));
    CHECK(rf_store_stats()->flushes_jrnl == jr0 + 2u, "two journalled flushes (%u, %u erases)",
          rf_store_stats()->flushes_jrnl - jr0, g_erases - er0);
    CHECK(dt > 2600000u, "the case is longer than USB_MSC_SYNC_TICKS ms of wall time (%llu ms)",
          (unsigned long long)(dt / 1000u));
    g_erase_us = 0u;
    CHECK(memcmp(vol(1), f1, 512) == 0 && memcmp(vol(2), f2, 512) == 0, "both FAT sectors on flash");
    /* a sync that cannot finish (core0 stuck 5 s) fails after USB_MSC_SYNC_TICKS; the stuck op then completes */
    pattern(a, 512u, 46u);
    CHECK(w10(60u, 1u, a) == MTU_PASS, "write");
    g_c0_hold_until = g_now + 5000000u;
    const uint64_t ts = g_now;
    mtu_scsi_simple(MTU_SYNC);
    run(1u);
    CHECK(mtu.status == MTU_FAIL && sense(SCSI_SENSE_MEDIUM_ERROR, 0x0C, 0x00) &&
          g_now - ts <= (uint64_t)USB_MSC_SYNC_TICKS * 1000u + 200000u &&
          g_now - ts >= (uint64_t)USB_MSC_SYNC_TICKS * 1000u - 100000u,
          "SYNC times out after USB_MSC_SYNC_TICKS ms with 03/0C/00 (%llu ms)",
          (unsigned long long)((g_now - ts) / 1000u));
    run(1200u);
    CHECK(sync_() == MTU_PASS && memcmp(vol(60), a, 512) == 0, "then the flush completes");
    /* other commands */
    mtu_scsi_other(0x5Au);                        /* MODE SENSE (10): not handled */
    CHECK(scsi_wait(10u) == MTU_FAIL && sense(SCSI_SENSE_ILLEGAL_REQUEST, 0x20, 0x00), "unknown command: 05/20/00");
    CHECK(r10(256u, 1u, r) == MTU_FAIL, "READ10 past the end fails");
    CHECK(w10(255u, 2u, (const uint8_t *)vol(0)) == MTU_FAIL, "WRITE10 past the end fails");
}

/* ================================================================ file */
/* host side: ISO14A/MF1_4B4K.BIN, 8192 B = 16 clusters; record 0 = clusters 7..14 (LBA 8..15, block 1),
 * record 1 = clusters 20..23 (LBA 21..24, blocks 2 and 3) + 40..43 (LBA 41..44, block 5) */
static const uint16_t g_chain[16] = { 7, 8, 9, 10, 11, 12, 13, 14, 20, 21, 22, 23, 40, 41, 42, 43 };
static void fat_set(uint8_t *fat, uint16_t n, uint16_t v)
{
    const uint32_t o = n + n / 2u;
    if (n & 1u) {
        fat[o] = (uint8_t)((fat[o] & 0x0Fu) | ((v & 0x0Fu) << 4));
        fat[o + 1u] = (uint8_t)(v >> 4);
    } else {
        fat[o] = (uint8_t)v;
        fat[o + 1u] = (uint8_t)((fat[o + 1u] & 0xF0u) | ((v >> 8) & 0x0Fu));
    }
}
static uint8_t g_rec[2][4096];
static void host_write_file(void)
{
    for (unsigned r = 0; r < 2u; r++) pattern(g_rec[r], 4096u, 100u + r);
    for (unsigned i = 0; i < 16u; i++)
        CHECK(w10((uint32_t)g_chain[i] + 1u, 1u, &g_rec[i / 8u][(i % 8u) * 512u]) == MTU_PASS, "data cluster %u", g_chain[i]);
    static uint8_t fat[512], dir[512];
    CHECK(r10(1u, 1u, fat) == MTU_PASS && r10(4u, 1u, dir) == MTU_PASS, "read FAT + ISO14A dir");
    for (unsigned i = 0; i < 16u; i++) fat_set(fat, g_chain[i], i < 15u ? g_chain[i + 1u] : 0xFFFu);
    unsigned k = 0;
    while (k < 16u && dir[k * 32u] != 0u && dir[k * 32u] != 0xE5u) k++;
    CHECK(k < 16u, "free ISO14A entry");
    uint8_t *e = dir + k * 32u;
    memset(e, 0, 32);
    memcpy(e, "MF1_4B4KBIN", 11);
    e[11] = 0x20u;
    e[26] = (uint8_t)g_chain[0];
    e[27] = (uint8_t)(g_chain[0] >> 8);
    e[28] = 0x00u; e[29] = 0x20u; e[30] = 0u; e[31] = 0u;   /* 8192 */
    CHECK(w10(4u, 1u, dir) == MTU_PASS && w10(1u, 1u, fat) == MTU_PASS, "write dir + FAT");
}
static void flash_rec(unsigned r, uint8_t *dst)
{
    for (unsigned i = 0; i < 8u; i++) memcpy(dst + i * 512u, vol((uint32_t)g_chain[r * 8u + i] + 1u), 512u);
}
static void test_file(void)
{
    blank();
    power_on();
    mount_open();
    host_write_file();
    CHECK(sync_() == MTU_PASS, "sync");
    static uint8_t got[4096];
    flash_rec(1u, got);
    CHECK(memcmp(got, g_rec[1], 4096) == 0, "record 1 on flash");
    CHECK(py_check("usb_msc_file.img") == 0, "fat12_check.py on the host-written volume");
    /* TAG_START Mode 0x0406 record 1 */
    rm_put16(RM_A_TAGADDR, 1u);
    rm_put16(RM_A_MODE, 0x0406u);
    CHECK(settle(), "TAG_START settles");
    CHECK(g_pers_start == 1u && memcmp(g_pers_img, g_rec[1], 4096) == 0, "the session got record 1 (%u)", g_pers_start);
    /* EpWrite 2: record 1 into the window */
    rm_put8(RM_A_EPWRITE, 2u);
    CHECK(settle(), "EpWrite 2 settles");
    static uint8_t win[4096];
    rm_read(RM_WINDOW, win, 4096u);
    CHECK(memcmp(win, g_rec[1], 4096) == 0, "EpWrite 2 (FILE): window = record 1");
    /* EpWrite 1: FILE_PROGRAM a new record 1. The session of record 1 runs, and a reader rewrote the tag
     * (g_pers_img): review fix D-S5.11, the FILE session is exported into staging first, as a flash-slot
     * one (§5.8 step 2), so the reader's writes reach the file (the window still holds the old record) */
    static uint8_t nrec[4096];
    pattern(nrec, 4096u, 200u);
    memcpy(g_pers_img, nrec, sizeof nrec);
    static uint8_t before[RF_FLASH_FAT_SIZE];
    memcpy(before, vol(0), sizeof before);
    const uint32_t fp0 = rf_store_stats()->file_programs, ex0 = g_pers_export;
    rm_put8(RM_A_EPWRITE, 1u);
    CHECK(settle(), "EpWrite 1 settles");
    CHECK(rm_get(RM_A_EPWRITE) == 0u && (status_now() & 0x7FFFu) != RM_ST_NOTEXEC &&
          rf_store_stats()->file_programs == fp0 + 1u, "FILE_PROGRAM ran (status %04x)", status_now());
    CHECK(g_pers_export == ex0 + 1u && !g_pers_running, "the FILE session was exported and stopped");
    flash_rec(1u, got);
    CHECK(memcmp(got, nrec, 4096) == 0, "record 1 replaced on flash by the session's (reader-written) image");
    flash_rec(0u, got);
    CHECK(memcmp(got, g_rec[0], 4096) == 0, "record 0 unchanged");
    unsigned changed = 0, outside = 0;
    for (uint32_t blk = 0; blk < 32u; blk++) {
        const bool ch = memcmp(before + blk * 4096u, vol(blk * 8u), 4096) != 0;
        if (ch) changed++;
        if (ch && blk != 2u && blk != 3u && blk != 5u) outside++;
    }
    CHECK(changed == 3u && outside == 0u, "exactly erase blocks 2, 3, 5 changed (%u, %u outside)", changed, outside);
    CHECK(py_check("usb_msc_fileprog.img") == 0, "fat12_check.py after FILE_PROGRAM");
    /* the host sees it: UNIT ATTENTION once, then the new data */
    int t1 = tur();
    CHECK(t1 == MTU_FAIL && sense(SCSI_SENSE_UNIT_ATTENTION, 0x28, 0x00), "UNIT ATTENTION 06/28/00 (%d %02x/%02x/%02x gen %u)",
          t1, mtu.sense_key, mtu.asc, mtu.ascq, rf_core1_fat_gen());
    t1 = tur();
    CHECK(t1 == MTU_PASS, "then ready (%d %02x/%02x/%02x)", t1, mtu.sense_key, mtu.asc, mtu.ascq);
    static uint8_t r[512];
    CHECK(r10(21u, 1u, r) == MTU_PASS && memcmp(r, nrec, 512) == 0, "MSC reads the new record");
    /* a record past EOF -> 0x0040 */
    rm_put16(RM_A_TAGADDR, 2u);
    rm_put8(RM_A_EPWRITE, 1u);
    CHECK(settle() && (status_now() & 0x7FFFu) == RM_ST_NOTEXEC, "FILE_PROGRAM record 2 (past EOF): 0x0040");
    /* review (test adequacy): EpWrite 1 and EpWrite 2 in FILE mode with a host write still cached are held
     * for the flush (be_post), never refused by core0 */
    static uint8_t nrec2[4096], hw8[512], hw41[512];
    pattern(nrec2, 4096u, 201u);
    pattern(hw8, 512u, 301u);
    pattern(hw41, 512u, 302u);
    rm_put16(RM_A_TAGADDR, 1u);
    rm_put(RM_WINDOW, nrec2, 2048u);              /* no session now: the window is the record */
    rm_put((uint16_t)(RM_WINDOW + 2048u), nrec2 + 2048, 2048u);
    CHECK(w10(8u, 1u, hw8) == MTU_PASS && msc_dirty_slot() == 1u, "host write to record 0 (cached)");
    uint32_t h0 = rf_core1_stats()->fat_holds, fdx = rf_store_stats()->file_dirty;
    const uint32_t fp2 = rf_store_stats()->file_programs, ex2 = g_pers_export;
    rm_put8(RM_A_EPWRITE, 1u);
    CHECK(settle(), "EpWrite 1 settles");
    CHECK(rf_core1_stats()->fat_holds > h0 && rf_store_stats()->file_dirty == fdx &&
          rf_store_stats()->file_programs == fp2 + 1u && g_pers_export == ex2,
          "EpWrite 1 (FILE, no session) held for the cached write, then ran (holds %u, dirty %u)",
          rf_core1_stats()->fat_holds - h0, rf_store_stats()->file_dirty - fdx);
    flash_rec(1u, got);
    CHECK(memcmp(got, nrec2, 4096) == 0 && memcmp(vol(8), hw8, 512) == 0, "record 1 = the window, LBA 8 = the host's");
    CHECK(w10(41u, 1u, hw41) == MTU_PASS && msc_dirty_slot() == 1u, "host write into record 1 (cached)");
    h0 = rf_core1_stats()->fat_holds;
    fdx = rf_store_stats()->file_dirty;
    rm_put8(RM_A_EPWRITE, 2u);
    CHECK(settle(), "EpWrite 2 settles");
    rm_read(RM_WINDOW, win, 4096u);
    CHECK(rf_core1_stats()->fat_holds > h0 && rf_store_stats()->file_dirty == fdx,
          "EpWrite 2 (FILE) held for the cached write, then ran");
    CHECK(memcmp(win, nrec2, 2048) == 0 && memcmp(win + 2048, hw41, 512) == 0 &&
          memcmp(win + 2560, nrec2 + 2560, 4096 - 2560) == 0, "EpWrite 2: the window has the host's sector");
    /* coherence: a host write still in the cache is flushed before a FILE TAG_START */
    static uint8_t hw[512];
    pattern(hw, 512u, 300u);
    CHECK(w10(8u, 1u, hw) == MTU_PASS && msc_dirty_slot() == 1u, "host write to record 0 (cached)");
    const uint32_t holds0 = rf_core1_stats()->fat_holds, st0 = g_pers_start;
    g_c0_hold_until = g_now + 20000u;             /* core0 busy 20 ms: the flush stays in flight */
    rm_put16(RM_A_TAGADDR, 0u);
    rm_put16(RM_A_MODE, 0x0406u);
    run(10u);
    /* D-S5.3: msc_dirty drops once the flush is posted (LENT), so the TAG_START follows it into the
     * mailbox at once, behind it (flash lane first), not after its response */
    CHECK(c0_held() && msc_dirty_slot() == 0u && rf_mb_req_count(RF_LANE_FLASH) == 1u &&
          rf_mb_req_count(RF_LANE_REQ) == 1u,
          "TAG_START posted behind the in-flight flush (flash %u req %u dirty %u)",
          rf_mb_req_count(RF_LANE_FLASH), rf_mb_req_count(RF_LANE_REQ), msc_dirty_slot());
    CHECK(settle(), "TAG_START settles");
    CHECK(rf_core1_stats()->fat_holds > holds0 && g_pers_start == st0 + 1u && memcmp(g_pers_img, hw, 512) == 0 &&
          memcmp(g_pers_img + 512, g_rec[0] + 512, 512) == 0,
          "TAG_START held for the flush, then the session got the host's bytes (holds %u)",
          rf_core1_stats()->fat_holds - holds0);
    /* review fix (D-S5.10): an unrelated host write while the flush and the FILE TAG_START are in flight
     * waits (no buffer filled during a FAT op), so core0 does not refuse the TAG_START with 0x0040 */
    static uint8_t hw2[512], hw3[512];
    pattern(hw2, 512u, 303u);
    pattern(hw3, 512u, 304u);
    CHECK(w10(8u, 1u, hw2) == MTU_PASS && msc_dirty_slot() == 1u, "host write to record 0 (cached)");
    const uint32_t fd1 = rf_store_stats()->file_dirty, st1 = g_pers_start, fe0 = usb_msc_stats()->fenced;
    g_c0_hold_until = g_now + 20000u;
    rm_put16(RM_A_TAGADDR, 0u);
    rm_put16(RM_A_MODE, 0x0406u);
    run(5u);
    CHECK(c0_held() && rf_mb_req_count(RF_LANE_REQ) == 1u && msc_dirty_slot() == 0u, "flush and TAG_START posted");
    mtu_scsi_write(200u, 1u, hw3);                /* an unrelated LBA (cluster 199) */
    CHECK(scsi_wait(1000u) == MTU_PASS && usb_msc_stats()->fenced > fe0 && !c0_held(),
          "the unrelated write waited for the FAT op (inside tud_task), then completed (fenced +%u)",
          usb_msc_stats()->fenced - fe0);
    CHECK(settle(), "TAG_START settles");
    CHECK(rf_store_stats()->file_dirty == fd1 && g_pers_start == st1 + 1u && memcmp(g_pers_img, hw2, 512) == 0,
          "TAG_START not refused (file_dirty +%u, starts +%u)", rf_store_stats()->file_dirty - fd1,
          g_pers_start - st1);
    CHECK(sync_() == MTU_PASS && memcmp(vol(200), hw3, 512) == 0, "the unrelated write on flash");
    /* review fix (D-S5.10): a host write into an erase block a FILE_PROGRAM patches (LBA 16: block 2,
     * not the record), while it is in flight, waits and starts from the patched block: no rollback */
    static uint8_t nrec3[4096], hw4[512];
    pattern(nrec3, 4096u, 202u);
    pattern(hw4, 512u, 305u);
    memcpy(g_pers_img, nrec3, sizeof nrec3);      /* the running session's image (exported) */
    rm_put16(RM_A_TAGADDR, 1u);
    const uint32_t fp3 = rf_store_stats()->file_programs, fe1 = usb_msc_stats()->fenced;
    g_c0_hold_until = g_now + 20000u;
    rm_put8(RM_A_EPWRITE, 1u);
    run(3u);
    CHECK(c0_held() && rf_mb_req_count(RF_LANE_FLASH) == 1u, "FILE_PROGRAM posted, core0 busy");
    mtu_scsi_write(16u, 1u, hw4);
    CHECK(scsi_wait(1000u) == MTU_PASS && usb_msc_stats()->fenced > fe1 && !c0_held(),
          "the write into block 2 waited for the FILE_PROGRAM, then completed (fenced +%u)",
          usb_msc_stats()->fenced - fe1);
    CHECK(settle() && rf_store_stats()->file_programs == fp3 + 1u, "FILE_PROGRAM ran");
    CHECK(sync_() == MTU_PASS, "sync");
    flash_rec(1u, got);
    CHECK(memcmp(got, nrec3, 4096) == 0 && memcmp(vol(16), hw4, 512) == 0,
          "record 1 kept (no rollback by the host's block), LBA 16 written");
    /* review fix follow-up (D-S5.10): the fence is released when the FAT op's response is routed, so it
     * cannot go stale across an I2C seq wrap (rf_seq_ge reads a seq 32768+ behind seq_done as ahead):
     * 40000 I2C seqs later (a Mode 0 reset completes the newest) a host write still fills a buffer */
    for (unsigned k = 0; k < 40000u; k++) (void)rf_mb_next_seq(RF_SRC_I2C);
    rm_put16(RM_A_MODE, RM_MODE_DEFAULT);
    CHECK(settle(), "Mode 0 settles 40000 I2C seqs later");
    const uint32_t fe2 = usb_msc_stats()->fenced;
    CHECK(!rf_core1_fat_busy(), "no FAT op in flight after the seq wrap");
    CHECK(w10(201u, 1u, hw4) == MTU_PASS && usb_msc_stats()->fenced == fe2 && sync_() == MTU_PASS &&
          memcmp(vol(201), hw4, 512) == 0, "a host write after the seq wrap is not fenced (fenced +%u)",
          usb_msc_stats()->fenced - fe2);
    /* core0's defence: msc_dirty set (gate closed by a re-mount) -> FILE read / FILE_PROGRAM refused */
    mtu_plug_mount();
    run(2u);
    CHECK(w10(9u, 1u, hw) == MTU_PASS && msc_dirty_slot() == 1u, "a cached write with the gate closed");
    static uint8_t img[4096];
    rf_req_t rq = { RF_OP_SLOT_LOAD, (uint8_t)RF_SRC_BOOT, rf_mb_next_seq(RF_SRC_BOOT), { 0u, 0x0406u, 0u }, img };
    const uint32_t fd0 = rf_store_stats()->file_dirty;
    CHECK(rf_mb_req_push(RF_LANE_REQ, &rq), "direct SLOT_LOAD (bypassing be_post)");
    rf_req_t fp = { RF_OP_FILE_PROGRAM, (uint8_t)RF_SRC_BOOT, rf_mb_next_seq(RF_SRC_BOOT), { 0x0406u, 0u, 0u }, nrec };
    CHECK(rf_mb_req_push(RF_LANE_FLASH, &fp), "direct FILE_PROGRAM");
    run(20u);
    CHECK(rf_store_stats()->file_dirty == fd0 + 2u, "both refused while msc_dirty (%u)", rf_store_stats()->file_dirty - fd0);
    flash_rec(0u, got);
    CHECK(memcmp(got + 512, g_rec[0] + 512, 512) == 0, "FILE_PROGRAM did not write");
    run(1100u);
    CHECK(msc_dirty_slot() == 0u, "flushed once the gate opened");
}

/* ================================================================ CDC tag selection */
static void console_reply(const char *line, const char *expected)
{
    const uint32_t from = mtu.host_in_n;
    mtu_cdc_host_write(line, (uint32_t)strlen(line));
    run(75u);
    run(5u);  /* collect the last IN even if a blocking command advanced the clock */
    const uint32_t got = mtu.host_in_n - from;
    CHECK(got == strlen(expected) && !memcmp(mtu.host_in + from, expected, got),
          "CDC %s returned [%.*s]", line, (int)got, mtu.host_in + from);
}

static void test_rgb_save(void)
{
    blank();
    power_on();
    mount_open();
    mtu_dtr(true);
    run(5u);
    console_reply("rgb wave #12aB34\n", "rgb wave #12aB34\r\nrgb wave #12aB34\r\n");
    console_reply("rgb level 57\n", "rgb level 57\r\nrgb level=57\r\n");
    console_reply("rgb speed 0\n", "rgb speed 0\r\nrgb speed=0\r\n");
    console_reply("rgb save\n", "rgb save\r\nrgb saved\r\n");
    CHECK(!mtu.disconnects && usb_desc_msc_enabled() && rm_get(RM_A_SET + 15u) == 57u &&
          rm_get(RM_A_SET + 26u) == 0xabu, "save updates settings shadow without USB reconnect");
    CHECK(usb_msc_switch(false) == 0, "a later MSC save keeps RGB");
    rf_leds_panel(0, 0, 0);
    rf_leds_set_speed(100);
    power_on();
    CHECK(!usb_desc_msc_enabled() && g_effect == RF_LED_WAVE && g_led_speed == 0 && g_led_level == 57 &&
          g_rgb[0] == 18 && g_rgb[1] == 171 && g_rgb[2] == 52, "boot restores the paused wave");
    mount_open();
    mtu_dtr(true);
    run(5u);
    console_reply("rgb off\n", "rgb off\r\nrgb off\r\n");
    console_reply("/rgb save\n", "/rgb save\r\nrgb saved\r\n");
    rf_leds_panel(1, 2, 3);
    power_on();
    CHECK(!usb_desc_msc_enabled() && g_effect == RF_LED_STATIC && !g_rgb[0] && !g_rgb[1] && !g_rgb[2],
          "saving off preserves MSC off");

    blank();
    power_on();
    mount_open();
    mtu_dtr(true);
    run(5u);
    g_stuck_off = RF_FLASH_SET_A_OFF;
    console_reply("rgb save\n", "rgb save\r\nerr save\r\n");
    g_stuck_off = -1;
    CHECK(!rm_get(RM_A_SET + 22u) && !mtu.disconnects, "failed write leaves shadow and USB alone");
    rf_leds_panel(7, 8, 9);
    g_c0_hold_until = g_now + 4000000u;
    CHECK(usb_rgb_save() == USB_RGB_PENDING, "posted snapshot outlives wait");
    rf_leds_panel(10, 11, 12);
    CHECK(usb_rgb_save() == USB_RGB_BUSY, "pending snapshot cannot be replaced");
    g_c0_hold_until = 0u;
    run(200u);
    CHECK(!usb_msc_pending() && !mtu.disconnects && rm_get(RM_A_SET + 25u) == 7u, "late save completes");
    power_on();
    CHECK(g_rgb[0] == 7 && g_rgb[1] == 8 && g_rgb[2] == 9, "boot restores original snapshot");
}

static void test_console_tag(void)
{
    blank();
    power_on();
    mount_open();
    mtu_dtr(true);
    run(5u);
    console_reply("/tag\n", "/tag\r\ntag mode=0x0000 record=0 active=0 busy=0\r\n");
    console_reply("/tag start ntag -1\n/tag start ntag 65536\n/tag start ntag 1 2\n/tag stop now\n",
                  "/tag start ntag -1\r\nerr\r\n/tag start ntag 65536\r\nerr\r\n"
                  "/tag start ntag 1 2\r\nerr\r\n/tag stop now\r\nerr\r\n");
    console_reply("/tag start ntag 0\n", "/tag start ntag 0\r\ntag eject\r\n");
    console_reply("/tag start n 0\n/tag start ntag\n/tag start felica 0x1\n/tag start mf1 0\n",
                  "/tag start n 0\r\nerr\r\n/tag start ntag\r\nerr\r\n"
                  "/tag start felica 0x1\r\nerr\r\n/tag start mf1 0\r\nerr\r\n");
    console_reply("/tag start iso14b 0\n/tag start mf1-4b1k 0\n/tag start mf1-7b1k 0\n",
                  "/tag start iso14b 0\r\ntag eject\r\n/tag start mf1-4b1k 0\r\ntag eject\r\n"
                  "/tag start mf1-7b1k 0\r\ntag eject\r\n");
#if RF2040_HAVE_ISO15693
    console_reply("/tag start iso15693 0\n", "/tag start iso15693 0\r\ntag eject\r\n");
#else
    console_reply("/tag start iso15693 0\n", "/tag start iso15693 0\r\nerr\r\n");
#endif

    /* A synthetic 1024-byte NTAG record on two noncontiguous clusters. */
    static uint8_t data[1024], dir[512], fat[512];
    pattern(data, sizeof data, 73u);
    data[14] = 0x3Eu;
    CHECK(r10(1u, 1u, fat) == MTU_PASS && r10(4u, 1u, dir) == MTU_PASS && dir[64] == 0u,
          "empty ISO14A directory");
    fat_set(fat, 50u, 91u);
    fat_set(fat, 91u, 0xFFFu);
    memcpy(dir + 64, "NTAG21X BIN", 11);
    dir[64 + 11] = 0x20;
    dir[64 + 26] = 50u;
    dir[64 + 29] = 4u;
    CHECK(w10(51u, 1u, data) == MTU_PASS && w10(92u, 1u, data + 512u) == MTU_PASS &&
          w10(1u, 1u, fat) == MTU_PASS && w10(4u, 1u, dir) == MTU_PASS, "installed fixture");
    mtu_scsi_startstop(false, true);
    CHECK(scsi_wait(100u) == MTU_PASS, "eject before selecting a record");
    const uint32_t programs = rf_store_stats()->file_programs;
    const unsigned starts = g_pers_start;
    rm_t *m = rf_core1_rm();
    rm_isr_start(m);
    rm_isr_write_byte(m, 0u, true);
    console_reply("/tag start ntag 0\n", "/tag start ntag 0\r\ntag busy\r\n");
    rm_isr_stop(m);
    CHECK(!rm_try_mode(m, 0x403u, 0u, 0x430u, 1u) && !rm_try_mode(m, 0u, 7u, 0x430u, 1u) &&
          rm_idle(m) && !rm_reg16(m, RM_A_MODE) && !rm_reg16(m, RM_A_TAGADDR),
          "a stale Mode or TagAddr snapshot cannot overwrite a newer host's state");
    console_reply("/tag start ntag 1\n", "/tag start ntag 1\r\ntag failed\r\n");
    CHECK(g_pers_start == starts && !g_pers_running, "missing record never starts or falls back");
    console_reply("/tag stop\n", "/tag stop\r\ntag stopped\r\n");
    g_hl.t = RF_TRANSPORT_UART;
    console_reply("/tag start ntag 0\n", "/tag start ntag 0\r\ntag busy\r\n");
    console_reply("tag start ntag 0\n", "tag start ntag 0\r\ntag busy\r\n");
    g_hl.t = RF_TRANSPORT_NONE;
    g_c0_hold_until = g_now + 25000u;
    console_reply("tag start ntag 0\n/tag status\n",
                  "tag start ntag 0\r\ntag started type=ntag record=0\r\n"
                  "/tag status\r\ntag mode=0x0403 record=0 active=1 busy=0\r\n");
    CHECK(g_pers_running && g_pers_start == starts + 1u && g_started_kind == RF_PERS_NTAG &&
          !memcmp(g_pers_img, data, sizeof data), "regmap and file fence loaded the selected image");
    console_reply("/tag start felica 2\n", "/tag start felica 2\r\ntag busy\r\n");
    mtu_dtr(false);
    run(5u);
    CHECK(g_pers_running, "closing CDC keeps the selected tag active");
    mtu_dtr(true);
    run(5u);
    g_pers_img[24] ^= 0x11u;
    console_reply("tag stop\n/tag\n",
                  "tag stop\r\ntag stopped\r\n/tag\r\ntag mode=0x0000 record=0 active=0 busy=0\r\n");
    CHECK(!g_pers_running && programs == rf_store_stats()->file_programs && !memcmp(vol(51u), data, 512u),
          "stop changes no file data");

    /* A late completion is still a real operation. Never report success early,
     * block the console indefinitely or replay the result after reopening. */
    g_c0_hold_until = g_now + 3000000u;
    const uint32_t from = mtu.host_in_n;
    static const char req[] = "/tag start ntag 0\nping\n";
    static const char result[] = "/tag start ntag 0\r\ntag pending\r\nping\r\nok pong\r\n";
    mtu_cdc_host_write(req, sizeof req - 1u);
    run(2600u);
    CHECK(mtu.host_in_n - from == sizeof result - 1u && !memcmp(mtu.host_in + from, result, sizeof result - 1u)
          && !g_pers_running, "late start is pending and the next line can run [%.*s]",
          (int)(mtu.host_in_n - from), mtu.host_in + from);
    console_reply("/tag stop\n", "/tag stop\r\ntag busy\r\n");
    run(400u);
    console_reply("/tag\n", "/tag\r\ntag mode=0x0403 record=0 active=1 busy=0\r\n");
    g_c0_hold_until = g_now + 80000u;
    mtu_cdc_host_write("/tag stop\n", 10u);
    run(5u);
    CHECK(g_pers_running, "stop hasn't completed before disconnect");
    mtu_dtr(false);
    run(5u);
    mtu_dtr(true);
    run(100u);
    CHECK(!g_pers_running && g_pers_start == starts + 2u && programs == rf_store_stats()->file_programs,
          "late stop survives disconnect and writes no file");
    console_reply("ping\n", "ping\r\nok pong\r\n");

    /* Register contents can change independently of a posted operation. */
    g_c0_hold_until = g_now + 25000u;
    const uint32_t first = mtu.host_in_n;
    static const char start[] = "/tag start ntag 0\n";
    mtu_cdc_host_write(start, sizeof start - 1u);
    run(5u);
    CHECK(m->console_seq && m->session && !g_pers_running, "TAG_START in flight");
    rm_put16(RM_A_TAGADDR, 1u);
    run(30u);
    static const char started[] = "/tag start ntag 0\r\ntag started type=ntag record=0\r\n";
    CHECK(mtu.host_in_n - first == sizeof started - 1u && !memcmp(mtu.host_in + first, started, sizeof started - 1u)
          && g_pers_running && !memcmp(g_pers_img, data, sizeof data), "ACK identifies the record actually loaded");
    console_reply("/tag status\n", "/tag status\r\ntag mode=0x0403 record=1 active=1 busy=0"
                  " session_mode=0x0403 session_record=0\r\n");
    g_c0_hold_until = g_now + 25000u;
    const uint32_t last = mtu.host_in_n;
    mtu_cdc_host_write("/tag stop\n", 10u);
    run(5u);
    CHECK(m->console_seq && g_pers_running, "RESET in flight");
    rm_put16(RM_A_TAGADDR, 7u);
    run(30u);
    static const char stopped[] = "/tag stop\r\ntag stopped\r\n";
    CHECK(mtu.host_in_n - last == sizeof stopped - 1u && !memcmp(mtu.host_in + last, stopped, sizeof stopped - 1u)
          && !g_pers_running && rm_get16(RM_A_TAGADDR) == 7u, "late address does not turn stop into an error");
}

/* ================================================================ felica */
/* Fresh format + scripted host writes. The middle 402-byte record has 110 bytes
 * on LBA 92 and 292 on LBA 51, sharing both sectors with adjacent records. */
static void test_felica(void)
{
    static const uint8_t chain[] = { 91, 50, 100 };
    static uint8_t expected[RF_FLASH_FAT_SIZE], data[3 * 512], fat[512], dir[512], win[4096];
    blank();
    power_on();
    mount_open();
    host_write_file();  /* unrelated MF1 file */
    CHECK(r10(255, 1, dir) == MTU_PASS && dir[0] == '.' && dir[26] == 254 && dir[64] == 0,
          "fresh FeliCa Lite-S directory");
    CHECK(r10(1, 1, fat) == MTU_PASS, "read FAT");
    memset(data, 0xED, sizeof data);
    for (unsigned i = 0; i < 3; i++) {
        uint8_t *p = data + i * 402;
        memset(p, 0, 402);
        memcpy(p, "\x02RF204", 6);
        p[7] = (uint8_t)(i + 1);
        p[9] = 0xF1; p[13] = 1; p[14] = 0x43; p[16] = 0x88; p[17] = 0xB4;
        memcpy(p + 18, "RF2040 TEST 0001", 16);
        p[33] += (uint8_t)i;
        fat_set(fat, chain[i], i == 2 ? 0xFFF : chain[i + 1]);
    }
    for (unsigned i = 0; i < 3; i++)
        CHECK(w10(chain[i] + 1u, 1, data + 512 * i) == MTU_PASS, "write Lite-S cluster %u", chain[i]);
    uint8_t *e = dir + 64;
    memcpy(e, "FELICA  BIN", 11);
    e[11] = 0x20; e[26] = chain[0]; e[28] = 0xB6; e[29] = 4;   /* 1206 bytes */
    CHECK(w10(1, 1, fat) == MTU_PASS && w10(255, 1, dir) == MTU_PASS && sync_() == MTU_PASS,
          "sync FELICA.BIN data, FAT and directory");
    CHECK(py_check("usb_msc_felica.img") == 0, "valid volume with both tag types");
    mtu_scsi_startstop(false, true);
    CHECK(scsi_wait(100) == MTU_PASS, "host eject");
    mtu_dtr(true);
    run(5u);
    console_reply("/tag start felica 2\n", "/tag start felica 2\r\ntag started type=felica record=2\r\n");
    CHECK(g_started_kind == RF_PERS_FELICA && g_pers_running && !memcmp(g_pers_img, data + 804, 402u),
          "console selected the third Lite-S image");
    console_reply("/tag stop\n", "/tag stop\r\ntag stopped\r\n");
    mtu_dtr(false);
    run(5u);
    mtu.host_in_n = 0u;
    /* Same WriteRegister as the laptop helper, Mode 0x0430 and TagAddr 1 in one transaction. */
    const uint8_t body[] = { 0xD4, 8, 0, 4, 0x30, 0, 5, 4, 0, 6, 1, 0, 7, 0 };
    const uint8_t reply[] = { 0, 0, 0xFF, 0, 0xFF, 0, 0, 0, 0xFF, 2, 0xFE, 0xD5, 9, 0x22, 0 };
    uint8_t frame[PN532_FRAME_MAX];
    mtu_dtr(true);
    run(5);
    const unsigned starts = g_pers_start;
    mtu_cdc_host_write(frame, pn_build_frame(frame, body, sizeof body));
    run(20);
    CHECK(settle() && mtu.host_in_n == sizeof reply && !memcmp(mtu.host_in, reply, sizeof reply),
          "CDC ACK and WriteRegister response only");
    mtu_dtr(false);
    run(5);
    CHECK(g_started_kind == RF_PERS_FELICA && g_pers_running && g_pers_start == starts + 1 &&
          !memcmp(g_pers_img, data + 402, 402) && g_pers_img[402] == 0xFF,
          "session survives CDC close with record 1 and erased tail");
    rm_put8(RM_A_EPWRITE, 2);
    CHECK(settle(), "load Lite-S staging");
    rm_read(RM_WINDOW, win, sizeof win);
    CHECK(!memcmp(win, data + 402, 402) && win[402] == 0xFF && win[4095] == 0xFF,
          "EpWrite 2 returns only the chosen record");
    /* Two simulated reader changes, one in each sector. Compare *all* flash
     * volume bytes so this catches rounded writes or a rollback of adjacent data. */
    memcpy(expected, vol(0), sizeof expected);
    g_pers_img[18] ^= 0x55;
    g_pers_img[200] ^= 0xAA;
    expected[92 * 512 + 402 + 18] ^= 0x55;
    expected[51 * 512 + 200 - 110] ^= 0xAA;
    const uint32_t saves = rf_store_stats()->file_programs;
    rm_put8(RM_A_EPWRITE, 1);
    CHECK(settle() && !g_pers_running && rf_store_stats()->file_programs == saves + 1,
          "EpWrite 1 exports Lite-S and stops emulation");
    CHECK(!memcmp(vol(0), expected, sizeof expected), "only the two changed bytes differ");
    power_on();
    mount_open();
    CHECK(!memcmp(vol(0), expected, sizeof expected) && py_check("usb_msc_felica_saved.img") == 0,
          "saved volume survives restart");
    for (unsigned i = 0; i < 3; i++)
        CHECK(r10(chain[i] + 1u, 1, data + 512 * i) == MTU_PASS &&
              !memcmp(data + 512 * i, expected + (chain[i] + 1u) * 512, 512), "MSC reload sector %u", i);
    for (unsigned i = 0; i < 3; i++) {
        rm_put16(RM_A_TAGADDR, (uint16_t)i);
        rm_put16(RM_A_MODE, 0x0430);
        CHECK(settle() && g_pers_running && !memcmp(g_pers_img, data + 402 * i, 402),
              "restart Lite-S record %u", i);
    }
    rm_put16(RM_A_TAGADDR, 3);
    rm_put16(RM_A_MODE, 0x0430);
    CHECK(settle() && !g_pers_running && status_now() == RM_ST_NOTEXEC,
          "record 3 past EOF rejected");
}

/* ================================================================ ftype */
/* review round 2 (D-S5.11 type guard): a FILE session of one tag type is exported before a FILE_PROGRAM of
 * the SAME type only. The Mode register can name another type with no TAG_START: a write that starts below
 * Mode (here at HwVer 0x0000) stores it, and the regmap decodes a trigger by its start address only (S11).
 * Without the guard the running 0x06 session would be exported over the host's window and written as the
 * record of the 0x07 file. */
static const uint16_t g_chain7[8] = { 60, 61, 62, 63, 64, 65, 66, 67 };
static void test_ftype(void)
{
    blank();
    power_on();
    mount_open();
    host_write_file();                            /* ISO14A/MF1_4B4K.BIN, records g_rec[0], g_rec[1] */
    static uint8_t rec7[4096], fat[512], dir[512];
    pattern(rec7, 4096u, 400u);
    for (unsigned i = 0; i < 8u; i++)
        CHECK(w10((uint32_t)g_chain7[i] + 1u, 1u, rec7 + i * 512u) == MTU_PASS, "7B4K data cluster %u", g_chain7[i]);
    CHECK(r10(1u, 1u, fat) == MTU_PASS && r10(4u, 1u, dir) == MTU_PASS, "read FAT + ISO14A dir");
    for (unsigned i = 0; i < 8u; i++) fat_set(fat, g_chain7[i], i < 7u ? g_chain7[i + 1u] : 0xFFFu);
    unsigned k = 0;
    while (k < 16u && dir[k * 32u] != 0u && dir[k * 32u] != 0xE5u) k++;
    CHECK(k < 16u, "free ISO14A entry");
    uint8_t *e = dir + k * 32u;
    memset(e, 0, 32);
    memcpy(e, "MF1_7B4KBIN", 11);
    e[11] = 0x20u;
    e[26] = (uint8_t)g_chain7[0];
    e[27] = (uint8_t)(g_chain7[0] >> 8);
    e[28] = 0x00u; e[29] = 0x10u; e[30] = 0u; e[31] = 0u;   /* 4096: one record */
    CHECK(w10(4u, 1u, dir) == MTU_PASS && w10(1u, 1u, fat) == MTU_PASS, "write dir + FAT");
    CHECK(sync_() == MTU_PASS, "sync");
    CHECK(py_check("usb_msc_ftype.img") == 0, "fat12_check.py with both files");
    mtu_scsi_startstop(false, true);
    CHECK(scsi_wait(100u) == MTU_PASS, "eject both files");
    mtu_dtr(true);
    run(5u);
    console_reply("/tag start mf1-4b4k 1\n", "/tag start mf1-4b4k 1\r\ntag started type=mf1-4b4k record=1\r\n");
    CHECK(g_pers_running && g_started_kind == RF_PERS_MF1 && !memcmp(g_pers_img, g_rec[1], 4096u),
          "console selects the second fragmented 4K record");
    console_reply("/tag stop\n/tag start mf1-7b4k 0\n", "/tag stop\r\ntag stopped\r\n"
                  "/tag start mf1-7b4k 0\r\ntag started type=mf1-7b4k record=0\r\n");
    CHECK(g_pers_running && g_started_kind == RF_PERS_MF1 && !memcmp(g_pers_img, rec7, 4096u),
          "console selects the other 4K file");
    console_reply("/tag stop\n", "/tag stop\r\ntag stopped\r\n");
    mtu_dtr(false);
    run(5u);
    /* a FILE session of type 0x06 (record 1); a reader then rewrites the running tag */
    const unsigned st0 = g_pers_start;
    rm_put16(RM_A_TAGADDR, 1u);
    rm_put16(RM_A_MODE, 0x0406u);
    CHECK(settle() && g_pers_start == st0 + 1u && g_pers_running && memcmp(g_pers_img, g_rec[1], 4096) == 0,
          "TAG_START 0x0406 record 1: the session runs (starts +%u)", g_pers_start - st0);
    pattern(g_pers_img, 4096u, 401u);
    /* the host: a new MF1_7B4K record 0 into the window, then Mode 0x0407 / TagAddr 0 by a write from 0x0000 */
    static uint8_t win7[4096], win[4096], got[4096];
    pattern(win7, 4096u, 402u);
    rm_put(RM_WINDOW, win7, 2048u);
    rm_put((uint16_t)(RM_WINDOW + 2048u), win7 + 2048, 2048u);
    const uint8_t w8[8] = { 0u, 0u, 0u, 0u, 0x07u, 0x04u, 0x00u, 0x00u };   /* HwVer, FwVer (RO), Mode, TagAddr */
    rm_put(RM_A_HWVER, w8, 8u);
    CHECK(settle(), "the write from 0x0000 settles");
    CHECK(rm_get16(RM_A_MODE) == 0x0407u && rm_get16(RM_A_TAGADDR) == 0u && g_pers_start == st0 + 1u &&
          g_pers_running, "Mode 0x0407 stored, no TAG_START, the 0x06 session still runs (Mode %04x starts +%u)",
          rm_get16(RM_A_MODE), g_pers_start - st0);
    const uint32_t fp0 = rf_store_stats()->file_programs, ex0 = g_pers_export;
    rm_put8(RM_A_EPWRITE, 1u);
    CHECK(settle(), "EpWrite 1 settles");
    CHECK(rm_get(RM_A_EPWRITE) == 0u && (status_now() & 0x7FFFu) != RM_ST_NOTEXEC &&
          rf_store_stats()->file_programs == fp0 + 1u, "FILE_PROGRAM 0x0407 ran (status %04x)", status_now());
    CHECK(g_pers_export == ex0 && !g_pers_running, "the 0x06 session stopped, not exported (exports +%u)",
          g_pers_export - ex0);
    rm_read(RM_WINDOW, win, 4096u);
    CHECK(memcmp(win, win7, 4096) == 0, "the window still holds the host's record");
    for (unsigned i = 0; i < 8u; i++) memcpy(got + i * 512u, vol((uint32_t)g_chain7[i] + 1u), 512u);
    CHECK(memcmp(got, win7, 4096) == 0, "MF1_7B4K record 0 = the window, not the 0x06 session's image");
    flash_rec(0u, got);
    CHECK(memcmp(got, g_rec[0], 4096) == 0, "MF1_4B4K record 0 unchanged");
    flash_rec(1u, got);
    CHECK(memcmp(got, g_rec[1], 4096) == 0, "MF1_4B4K record 1 unchanged");
    CHECK(py_check("usb_msc_ftype2.img") == 0, "fat12_check.py after the FILE_PROGRAM");
}

/* ================================================================ tagoff (final-review fix 4, §15.20) */
/* The tag-off sniff (Shortcut 0x0006) reads ISO14A/MF1_4B1K.BIN on core0 (sniff14a.c tagoff_start). It is a
 * FAT op for core1's be_post: with a host write to that record still in the MSC cache it is held until
 * the flush is posted (rf_core1 fat_holds), the D-S5.10 fence covers it while core0 has not answered, and
 * core0's read sees the host's bytes. Before the fix it was posted at once and core0 refused the read
 * (msc_dirty, rf_store file_dirty): the sniff emulated the default card silently. */
static const uint16_t g_chain1k[2] = { 80, 81 };          /* LBA 81, 82: erase block 10 */
static void test_tagoff(void)
{
    blank();
    power_on();
    mount_open();
    static uint8_t rec[1024], fat[512], dir[512], hw[512];
    pattern(rec, 1024u, 500u);
    pattern(hw, 512u, 501u);
    for (unsigned i = 0; i < 2u; i++)
        CHECK(w10((uint32_t)g_chain1k[i] + 1u, 1u, rec + i * 512u) == MTU_PASS, "1K data cluster %u", g_chain1k[i]);
    CHECK(r10(1u, 1u, fat) == MTU_PASS && r10(4u, 1u, dir) == MTU_PASS, "read FAT + ISO14A dir");
    for (unsigned i = 0; i < 2u; i++) fat_set(fat, g_chain1k[i], i < 1u ? g_chain1k[i + 1u] : 0xFFFu);
    unsigned k = 0;
    while (k < 16u && dir[k * 32u] != 0u && dir[k * 32u] != 0xE5u) k++;
    CHECK(k < 16u, "free ISO14A entry");
    uint8_t *e = dir + k * 32u;
    memset(e, 0, 32);
    memcpy(e, "MF1_4B1KBIN", 11);
    e[11] = 0x20u;
    e[26] = (uint8_t)g_chain1k[0];
    e[27] = (uint8_t)(g_chain1k[0] >> 8);
    e[28] = 0x00u; e[29] = 0x04u; e[30] = 0u; e[31] = 0u;   /* 1024: one record */
    CHECK(w10(4u, 1u, dir) == MTU_PASS && w10(1u, 1u, fat) == MTU_PASS, "write dir + FAT");
    CHECK(sync_() == MTU_PASS, "sync");
    CHECK(py_check("usb_msc_tagoff.img") == 0, "fat12_check.py with MF1_4B1K.BIN");
    /* control: nothing cached, the sniff start reads the record */
    rm_put16(RM_A_TAGADDR, 0u);
    rm_put16(RM_A_SHORTCUT, 0x0006u);
    CHECK(settle() && g_sniff_starts == 1u && g_sniff_file_ok == 1u && memcmp(g_sniff_img, rec, 1024) == 0,
          "tag-off sniff start read MF1_4B1K record 0 (starts %u, ok %u)", g_sniff_starts, g_sniff_file_ok);
    rm_put16(RM_A_SHORTCUT, 0x0008u);
    CHECK(settle(), "tag-off quit settles");
    /* a host write to the record still in the cache, then the sniff start with core0 busy 20 ms */
    CHECK(w10(81u, 1u, hw) == MTU_PASS && msc_dirty_slot() == 1u, "host write to the 1K record (cached)");
    const uint32_t h0 = rf_core1_stats()->fat_holds, fd0 = rf_store_stats()->file_dirty;
    g_c0_hold_until = g_now + 20000u;
    rm_put16(RM_A_SHORTCUT, 0x0006u);
    (void)rf_core1_step((uint32_t)g_now);
    CHECK(rf_core1_stats()->fat_holds > h0 && !rf_core1_may_sleep(),
          "held for the flush: core1 does not sleep before usb_msc posts it (fix 5, s_fat_sync)");
    run(5u);
    CHECK(c0_held() && msc_dirty_slot() == 0u && rf_mb_req_count(RF_LANE_FLASH) == 1u &&
          rf_mb_req_count(RF_LANE_REQ) == 1u && rf_core1_stats()->fat_holds > h0,
          "SNIFF_START held for the flush, then posted behind it (flash %u req %u dirty %u holds +%u)",
          rf_mb_req_count(RF_LANE_FLASH), rf_mb_req_count(RF_LANE_REQ), msc_dirty_slot(),
          rf_core1_stats()->fat_holds - h0);
    CHECK(rf_core1_fat_busy(), "the D-S5.10 fence covers the SNIFF_START while core0 has not answered");
    CHECK(settle(), "the sniff start settles");
    CHECK(g_sniff_starts == 2u && g_sniff_file_ok == 2u && rf_store_stats()->file_dirty == fd0 &&
          memcmp(g_sniff_img, hw, 512) == 0 && memcmp(g_sniff_img + 512, rec + 512, 512) == 0,
          "core0 read the host's bytes, not refused (ok %u, file_dirty +%u)", g_sniff_file_ok,
          rf_store_stats()->file_dirty - fd0);
    CHECK(!rf_core1_fat_busy(), "fence released");
    rm_put16(RM_A_SHORTCUT, 0x0008u);
    CHECK(settle(), "tag-off quit settles");
}

/* ================================================================ format */
static void test_format(void)
{
    blank();
    power_on();
    mount_open();
    host_write_file();
    CHECK(sync_() == MTU_PASS, "sync");
    CHECK(tur() == MTU_PASS, "ready");
    mtu_dtr(true);
    run(5u);
    console_reply("/format status\n/format\n/format status\n",
                  "/format status\r\nformat none\r\n/format\r\nformat refused\r\n/format status\r\nformat none\r\n");
    mtu_scsi_startstop(false, true);
    CHECK(scsi_wait(100u) == MTU_PASS, "eject");
    run(500u);
    CHECK(usb_msc_format() == 1, "refused 0.5 s after the eject");
    run(600u);
    const uint32_t f0 = rf_store_stats()->formats;
    console_reply("/format status extra\n/format sta\n/format status\n",
                  "/format status extra\r\nerr\r\n/format sta\r\nerr\r\n/format status\r\nformat none\r\n");
    CHECK(usb_msc_format() == 0 && rf_store_stats()->formats == f0 + 1u, "allowed >= 1 s after the eject");
    static uint8_t b[512];
    memcpy(b, vol(4), 512);
    CHECK(b[2 * 32] == 0u || b[2 * 32] == 0xE5u || memcmp(b + 2 * 32, "MF1_4B4KBIN", 11) != 0, "the file is gone");
    mtu_scsi_startstop(true, true);
    CHECK(scsi_wait(10u) == MTU_PASS, "load");
    CHECK(tur() == MTU_FAIL && sense(SCSI_SENSE_UNIT_ATTENTION, 0x28, 0x00) && tur() == MTU_PASS,
          "UNIT ATTENTION once after the format");
    CHECK(py_check("usb_msc_format.img") == 0, "fat12_check.py after /format");
    mtu_unplug();
    run(10u);
    CHECK(usb_msc_format() == 0, "allowed with no host");
    /* review round 2 (D-S5.10): a /format that gave up waiting (core0 busy for longer than
     * USB_MSC_SYNC_TICKS) leaves its FAT_FORMAT queued, a fence rf_core1_fat_busy (I2C ops only) does not
     * see. A host that reloads the medium and writes block 0 meanwhile waits for it: the write's buffer is
     * filled from the formatted block, never from the pre-format flash a later flush would put back */
    static uint8_t ref[4096];
    memcpy(ref, vol(0), sizeof ref);              /* block 0 as formatted */
    mount_open();
    host_write_file();
    CHECK(sync_() == MTU_PASS && memcmp(vol(0), ref, sizeof ref) != 0, "block 0 holds the file's FAT + dir entry");
    mtu_scsi_startstop(false, true);
    CHECK(scsi_wait(100u) == MTU_PASS, "eject");
    run(1100u);
    mtu_dtr(true);
    run(5u);
    const uint32_t f1 = rf_store_stats()->formats, fe0 = usb_msc_stats()->fenced;
    g_c0_hold_until = g_now + 4000000u;           /* core0 busy 4 s (> the 2.5 s /format wait) */
    const uint64_t hold_end = g_c0_hold_until;
    const unsigned reboot0 = g_reboots;
    console_reply("/format\n", "/format\r\nformat pending\r\n");
    const rf_rsp_t stale = { .src = RF_SRC_BOOT, .op = RF_OP_FAT_FORMAT, .seq = 0u, .rc = RF_RC_OK };
    CHECK(usb_msc_rsp(&stale) && usb_msc_format_status() == USB_FORMAT_PENDING,
          "unrelated completion cannot clear the format fence");
    console_reply("/format status\n/msc status\n/msc sync\n/tag start ntag 0\n/bootsel\nreset\n",
                  "/format status\r\nformat pending\r\n"
                  "/msc status\r\nmsc enabled=1 storage_ready=1 ejected=1 dirty=0 pending=1\r\n"
                  "/msc sync\r\nmsc pending\r\n/tag start ntag 0\r\ntag busy\r\n"
                  "/bootsel\r\nerr\r\nreset\r\nerr save\r\n");
    CHECK(g_reboots == reboot0 && usb_msc_switch(false) == 2 && !rm_get16(RM_A_MODE),
          "no reboot, media switch or tag start while format is in flight");
    CHECK(usb_msc_pending() && c0_held() && rf_store_stats()->formats == f1 &&
          rf_mb_req_count(RF_LANE_FLASH) == 1u, "/format gave up waiting, its FAT_FORMAT still queued");
    CHECK(usb_msc_format() == 1 && c0_held() && rf_mb_req_count(RF_LANE_FLASH) == 1u,
          "a retry cannot queue a second format or release the first format's write fence");
    mtu_scsi_startstop(true, true);
    CHECK(scsi_wait(10u) == MTU_PASS, "load");
    CHECK(tur() == MTU_FAIL && sense(SCSI_SENSE_NOT_READY, 0x04, 0x04) &&
          r10(0, 1u, b) == MTU_FAIL && sense(SCSI_SENSE_NOT_READY, 0x04, 0x04),
          "remount cannot expose the old FAT while the format is in flight");
    memcpy(b, ref, 512);                          /* the host writes the (formatted) boot sector */
    mtu_scsi_write(0u, 1u, b);
    CHECK(scsi_wait(3000u) == MTU_PASS && g_now >= hold_end && usb_msc_stats()->fenced > fe0 &&
          rf_store_stats()->formats == f1 + 1u, "the write waited for the FAT_FORMAT (fenced +%u)",
          usb_msc_stats()->fenced - fe0);
    CHECK(sync_() == MTU_PASS, "sync");
    CHECK(memcmp(vol(0), ref, sizeof ref) == 0, "block 0 = the formatted image (no pre-format FAT / dir put back)");
    CHECK(tur() == MTU_FAIL && sense(SCSI_SENSE_UNIT_ATTENTION, 0x28, 0x00) && tur() == MTU_PASS,
          "UNIT ATTENTION once after the late format");
    CHECK(py_check("usb_msc_format2.img") == 0, "fat12_check.py after the late format");
    console_reply("/format status\n", "/format status\r\nformat ok\r\n");

    /* A second format of an identical image could skip programming. */
    host_write_file();
    CHECK(sync_() == MTU_PASS && memcmp(vol(0), ref, sizeof ref), "changed volume before failure");
    mtu_scsi_startstop(false, true);
    CHECK(scsi_wait(100u) == MTU_PASS, "eject before a late format failure");
    run(1100u);
    g_stuck_off = RF_FLASH_FAT_OFF + 511u;   /* sector signature ends in 0xAA */
    g_c0_hold_until = g_now + 4000000u;
    console_reply("/format\n", "/format\r\nformat pending\r\n");
    g_c0_hold_until = 0u;
    run(100u);
    g_stuck_off = -1;
    console_reply("/format status\n", "/format status\r\nformat failed\r\n");
    CHECK(!usb_msc_pending(), "failed format releases its fence");
}

/* ================================================================ switch (console /msc) */
static void test_console_sync(void)
{
    blank();
    power_on();
    mount_open();
    mtu_dtr(true);
    run(2u);
    static uint8_t b[512];
    pattern(b, sizeof b, 701u);
    CHECK(w10(40u, 1u, b) == MTU_PASS && usb_msc_dirty() && memcmp(vol(40u), b, sizeof b),
          "console sync fixture is still in the device cache");
    static const char cmd[] = "/msc status\r\n/msc sync\r\n/msc status\r\n";
    static const char reply[] =
        "/msc status\r\nmsc enabled=1 storage_ready=1 ejected=0 dirty=1 pending=0\r\n"
        "/msc sync\r\nmsc synced\r\n"
        "/msc status\r\nmsc enabled=1 storage_ready=1 ejected=0 dirty=0 pending=0\r\n";
    const uint32_t writes = usb_msc_stats()->flush_ok;
    mtu_cdc_host_write(cmd, sizeof cmd - 1u);
    run(50u);
    CHECK(mtu.host_in_n == sizeof reply - 1u && !memcmp(mtu.host_in, reply, sizeof reply - 1u),
          "console status and sync matched the live cache, got [%.*s]", (int)mtu.host_in_n, mtu.host_in);
    CHECK(!usb_msc_dirty() && usb_msc_stats()->flush_ok == writes + 1u && !memcmp(vol(40u), b, sizeof b),
          "CDC sync made the block durable exactly once");
}

static void test_switch(void)
{
    blank();
    power_on();
    mount_open();
    uint16_t len = 0;
    CHECK(usb_desc_msc_enabled() && usb_desc_config(&len) != (const uint8_t *)0 && len == 98u,
          "MSC on at boot (config %u B)", len);
    static uint8_t b[512];
    pattern(b, sizeof b, 700u);
    /* a cached host write is flushed, then the switch is persisted */
    CHECK(w10(40u, 1u, b) == MTU_PASS && msc_dirty_slot() == 1u, "host write cached");
    const uint32_t sy0 = usb_msc_stats()->syncs;
    CHECK(usb_msc_switch(false) == 0 && !usb_desc_msc_enabled() && usb_msc_stats()->syncs == sy0 + 1u &&
          !usb_msc_dirty() && memcmp(vol(40u), b, 512u) == 0, "flushed and switched off");
    CHECK(usb_desc_config(&len) != (const uint8_t *)0 && len == 75u, "CDC-only descriptor (%u B)", len);
    uint8_t rec[32];
    rm_read(RM_A_SET, rec, sizeof rec);
    CHECK((rec[24] & RF_SET_USB_MSC_OFF) != 0u, "settings shadow reflects MSC off");
    CHECK(usb_msc_switch(false) == 1, "already off");
    CHECK(mtu.disconnects == 0u, "re-enumeration is deferred to the task");
    run(200u);
    CHECK(mtu.disconnects == 1u && mtu.connects == 1u && mtu.pullup, "re-enumerated (off)");
    mtu_bus_reset();
    run(5u);
    mtu_plug_mount();
    run(20u);
    CHECK(tud_mounted(), "host mounted again");
    CHECK(tur() == MTU_FAIL && sense(SCSI_SENSE_NOT_READY, 0x3A, 0x00), "hidden MSC rejects SCSI");

    /* the setting survives a reboot */
    power_on();
    CHECK(!usb_desc_msc_enabled() && usb_desc_config(&len) != (const uint8_t *)0 && len == 75u,
          "MSC off survives reboot (%u B)", len);
    mount_open();
    rm_read(RM_A_SET, rec, sizeof rec);
    CHECK((rec[24] & RF_SET_USB_MSC_OFF) != 0u, "boot shadow has MSC off");
    CHECK(tur() == MTU_FAIL && sense(SCSI_SENSE_NOT_READY, 0x3A, 0x00), "still hidden after reboot");

    CHECK(usb_msc_switch(true) == 0 && usb_desc_msc_enabled(), "switch on");
    CHECK(usb_desc_config(&len) != (const uint8_t *)0 && len == 98u, "full descriptor again (%u B)", len);
    run(200u);
    CHECK(mtu.disconnects == 1u && mtu.connects == 1u, "re-enumerated (on)");
    power_on();
    CHECK(usb_desc_msc_enabled() && usb_desc_config(&len) != (const uint8_t *)0 && len == 98u,
          "MSC on survives reboot");
    mount_open();
    CHECK(tur() == MTU_PASS, "MSC ready again");

    /* a flush that cannot finish refuses the switch and keeps MSC on */
    CHECK(w10(41u, 1u, b) == MTU_PASS && msc_dirty_slot() == 1u, "host write cached");
    g_c0_hold_until = g_now + 4000000u;
    const uint32_t sf0 = usb_msc_stats()->sync_fail;
    CHECK(usb_msc_switch(false) == 2 && usb_desc_msc_enabled() && usb_msc_stats()->sync_fail == sf0 + 1u,
          "switch refused when the cache cannot be flushed");
    g_c0_hold_until = 0u;
    const uint32_t sy1 = usb_msc_stats()->syncs;
    CHECK(usb_msc_switch(false) == 0 && !usb_desc_msc_enabled() &&
          usb_msc_stats()->syncs == sy1 + 1u && !usb_msc_dirty() && memcmp(vol(41u), b, 512u) == 0,
          "cached data on flash before the switch");
    power_on();
    CHECK(!usb_desc_msc_enabled(), "second off survives reboot");
}

/* Give the host time to read the CDC reply before disconnecting. Repeat
 * across the 32-bit millisecond wrap and with a host that stops reading. */
static void test_reenum(void)
{
    for (unsigned stuck = 0; stuck < 2u; stuck++) {
        blank();
        power_on();
        mount_open();
        mtu_dtr(true);
        run(2u);
        if (!stuck) {
            g_now = ((uint64_t)UINT32_MAX - 25u) * 1000u;
            g_tick_at = g_now + 1000u;
        }
        mtu.host_reads = false;
        static const char cmd[] = "/msc off\n";
        mtu_cdc_host_write(cmd, sizeof cmd - 1u);
        run(120u);
        CHECK(mtu.disconnects == 0u && !mtu.tx_n && mtu.ep_in_n && !usb_desc_msc_enabled(),
              "120 ms after the switch the FIFO is empty but CDC IN still has the unread reply");
        if (!stuck) {
            mtu.host_reads = true;
            run(5u);
            static const char reply[] = "/msc off\r\nmsc off\r\n";
            CHECK(mtu.host_in_n == sizeof reply - 1u && !memcmp(mtu.host_in, reply, sizeof reply - 1u),
                  "the echo and reply drained before disconnect");
        } else {
            run(360u);
            CHECK(mtu.disconnects == 0u, "a stalled host gets the entire 500 ms deadline");
            run(25u);
        }
        CHECK(mtu.disconnects == 1u && mtu.connects == 0u, "bounded disconnect after the reply or deadline");
        run(60u);
        CHECK(mtu.connects == 1u && mtu.pullup, "pull-up restored");
    }
}

static void test_late_switch(void)
{
    blank();
    power_on();
    mount_open();
    g_c0_hold_until = g_now + 4000000u;
    CHECK(usb_msc_switch(false) == USB_MSC_SWITCH_PENDING && c0_held() && rf_mb_req_count(RF_LANE_FLASH) == 1u,
          "a posted settings save can outlive the console wait");
    mtu_dtr(true);
    run(5u);
    const unsigned reboot0 = g_reboots;
    console_reply("/reboot\nboot\n/msc sync\n/format\n",
                  "/reboot\r\nerr\r\nboot\r\nerr save\r\n/msc sync\r\nmsc pending\r\n/format\r\nformat refused\r\n");
    CHECK(g_reboots == reboot0 && usb_msc_pending(), "pending settings save survives reboot attempts");
    CHECK(usb_msc_switch(true) == USB_MSC_SWITCH_PENDING && usb_msc_switch(false) == USB_MSC_SWITCH_PENDING &&
          rf_mb_req_count(RF_LANE_FLASH) == 1u,
          "pending save prevents contradictory replies and duplicate writes");
    static uint8_t b[512];
    CHECK(w10(40u, 1u, b) == MTU_FAIL && !usb_msc_dirty(),
          "no host writes after the last sync while switching off");
    g_c0_hold_until = 0u;
    run(200u);
    CHECK(!usb_desc_msc_enabled() && mtu.disconnects == 1u &&
          (rm_get(RM_A_SET + 24u) & RF_SET_USB_MSC_OFF), "late save applied to the USB function and shadow");
    power_on();
    CHECK(!usb_desc_msc_enabled(), "late save agrees with the next boot");

    blank();
    power_on();
    mount_open();
    g_c0_hold_until = g_now + 4000000u;
    g_stuck_off = RF_FLASH_SET_A_OFF;  /* first settings byte 0x52 cannot be programmed */
    CHECK(usb_msc_switch(false) == USB_MSC_SWITCH_PENDING && usb_msc_switch_pending(),
          "late failing save pending");
    g_c0_hold_until = 0u;
    run(200u);
    g_stuck_off = -1;
    CHECK(!usb_msc_switch_pending() && usb_desc_msc_enabled() && !mtu.disconnects &&
          w10(40u, 1u, b) == MTU_PASS && sync_() == MTU_PASS, "late failure restores access to the old medium");
}

int main(int argc, char **argv)
{
    snprintf(g_dir, sizeof g_dir, "%s", argv[0]);
    char *slash = strrchr(g_dir, '/');
    if (slash) *slash = '\0';
    else snprintf(g_dir, sizeof g_dir, ".");
    g_py = getenv("PYTHON");
    if (g_py == (const char *)0 || *g_py == '\0') g_py = "python3";
    static const struct { const char *name; void (*fn)(void); } sc[] = {
        { "gate", test_gate }, { "boot", test_boot }, { "dbuf", test_dbuf }, { "stall", test_stall },
        { "sync", test_sync }, { "file", test_file }, { "ftype", test_ftype }, { "felica", test_felica }, { "console_tag", test_console_tag },
        { "format", test_format }, { "tagoff", test_tagoff }, { "rgb_save", test_rgb_save }, { "switch", test_switch }, { "console_sync", test_console_sync },
        { "reenum", test_reenum }, { "late_switch", test_late_switch },
    };
    for (unsigned i = 0; i < sizeof sc / sizeof sc[0]; i++) {
        if (argc > 1 && strcmp(argv[1], sc[i].name) != 0) continue;
        const int f0 = g_fail, c0 = g_checks;
        sc[i].fn();
        CHECK(mtu.cb_while_parked == 0u, "%s: no TinyUSB callback while parked (%u)", sc[i].name, mtu.cb_while_parked);
        CHECK(g_outside == 0u, "%s: every flash primitive inside the flash op", sc[i].name);
        printf("  %-8s %d checks, %d failures\n", sc[i].name, g_checks - c0, g_fail - f0);
    }
    printf("fwtest_usb_msc: %d checks, %d failures\n", g_checks, g_fail);
    return g_fail != 0;
}

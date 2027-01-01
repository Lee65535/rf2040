// SPDX-License-Identifier: MIT
/* MSC over the FAT12 volume (docs/m3-design.md §7.1, §7.2, §7.3; M3-S5). See usb_app.h. core1 thread
 * (every function runs inside tud_task or usb_app_task), flash.
 *
 * Volume: 256 x 512 B at RF_FLASH_FAT_OFF (128 KB = 32 erase sectors), LUN 0, always writable.
 *
 * Reads copy from rf_flash_ptr (the XIP no-cache no-alloc alias: no lockout needed, core1 is parked while
 * core0 writes), overlaid per 4 KB block by the cache: a DIRTY buffer of that block, else the newest LENT
 * one (its data is on its way to flash), else flash.
 *
 * Writes: two 4 KB buffers (one erase sector each), states FREE / DIRTY (host data, not posted) / LENT
 * (posted to core0 as RF_OP_FAT_FLUSH, rf_vol_flush_sector, until its response):
 *   - a write into a block with a DIRTY buffer goes there;
 *   - a write into another block first posts every other DIRTY buffer (when the start gate allows), then
 *     fills a FREE buffer from the newest LENT copy of that block (a re-write while its flush is still
 *     running) or from flash, and patches it;
 *   - neither: tud_msc_write10_cb waits one tick in rf_core1_wait (WFE; responses and the watchdog rule
 *     keep running) and returns 0, so TinyUSB 0.18 re-posts the transfer (msc_device.c proc_write10_new_data)
 *     and core1 retries at most once per ms (§7.1, O-6; D-S5.5);
 *   - a DIRTY buffer untouched for USB_MSC_IDLE_MS (200 ms; §7.1 said 1 s, review fix D-S5.12) is posted
 *     by usb_msc_task; so is every DIRTY buffer when the regmap backend held a FAT-reading request
 *     (rf_core1_fat_sync_take, D-S5.4), and when the host goes away (suspend, unmount, a bus reset:
 *     usb_msc_bus_idle, D-S5.12);
 *   - nothing is posted while usb_msc_flash_allowed() is false (§7.1 flush policy);
 *   - no buffer is filled while a FAT op core0 has not completed is in flight (rf_core1_fat_busy, our own
 *     FAT_FORMAT): the write waits as with both buffers busy (review fix, D-S5.10).
 * Flush responses: OK -> FREE. An error -> FREE if another buffer holds the same block (newer data that
 * includes this one), else DIRTY again (retried); after USB_MSC_FLUSH_TRIES failures it is dropped and the
 * next SYNCHRONIZE CACHE / eject fails with 03/0C/00 (write error), once.
 *
 * msc_dirty (status slot, read by core0 and by rf_core1's be_post) = some buffer is DIRTY, i.e. holds host
 * writes that are not posted yet [as built, D-S5.3: §7.1 says "until its response"; LENT data is ahead of
 * every later request in the flash lane, so keeping the flag up until the response would make core0
 * reject the very FILE-mode TAG_START that the pre-flush was for].
 *
 * SYNCHRONIZE CACHE (0x35), eject (START STOP UNIT, LoEj with Start 0) and stop (Start 0, LoEj 0; review
 * fix D-S5.12, a host that assumes write-through never sends 0x35): post everything and wait in the
 * callback (rf_core1_wait) until no buffer is DIRTY or LENT, at most USB_MSC_SYNC_TICKS; then the command
 * completes (TinyUSB 0.18 has no asynchronous MSC completion). A failed / dropped flush or a timeout fails
 * it with 03/0C/00.
 *
 * TEST UNIT READY: NOT READY 02/3A/00 until rf_core1_storage_ready() (the boot STORE_BOOT, incl. a
 * first-boot format through the journal, rf_store_boot) and while ejected (until the host loads the medium
 * with START STOP UNIT LoEj + Start, or a new bus session mounts). UNIT ATTENTION 06/28/00 once after an
 * I2C FILE_PROGRAM answered OK (rf_core1_fat_gen, §7.3 step 4; D-S5.7) or a console /format.
 * Unhandled SCSI commands (tud_msc_scsi_cb): ILLEGAL REQUEST 05/20/00. */
#include <string.h>

#include "usb_app.h"
#include "usb_desc.h"
#include "tusb.h"
#include "rf_core1.h"
#include "rf_status.h"
#include "rf_flash.h"
#include "rf_flash_log.h"   /* RF_FLASH_FAT_OFF / _SIZE */
#include "fat12.h"

#define VOL_BYTES (FAT12_SECTORS * FAT12_SECTOR)
#define VOL_BLKS  (VOL_BYTES / USB_MSC_BLK)
_Static_assert(VOL_BYTES == RF_FLASH_FAT_SIZE, "volume = the FAT region");
_Static_assert(USB_MSC_BLK == RF_FLASH_SECTOR, "a cache buffer is one erase sector");

enum { B_FREE = 0, B_DIRTY, B_LENT };
typedef struct {
    uint8_t  st;
    uint8_t  idx;        /* volume erase block 0..31 */
    uint8_t  tries;      /* failed flushes of this data */
    uint16_t seq;        /* the FAT_FLUSH while LENT */
    uint32_t gen;        /* fill order (newest LENT copy wins) */
    uint32_t t_ms;       /* last host write */
} mbuf_t;

static uint8_t s_mem[USB_MSC_NBUF][USB_MSC_BLK] __attribute__((aligned(4)));
static mbuf_t s_b[USB_MSC_NBUF];
static uint32_t s_gen;
static bool s_werr;          /* a flush was dropped: the next SYNC / eject reports a write error */
static bool s_rebooting;     /* draining a successful console reset after the final sync */
static bool s_enabled = true;   /* MSC function exposed to the host (console /msc) */
static bool s_force;         /* post every DIRTY buffer now (a held FAT-reading request) */
static bool s_ejected;
static uint32_t s_eject_ms;
static bool s_ua;            /* UNIT ATTENTION 06/28/00 pending */
static uint32_t s_gen_seen;  /* rf_core1_fat_gen at the last check */
static uint8_t s_dirty_pub = 0xFFu;   /* msc_dirty as last written to the status slot */
static usb_format_result_t s_format;  /* remains PENDING after a timed-out wait until its own reply */
static uint16_t s_fmt_seq;
static usb_msc_stats_t S;

const usb_msc_stats_t *usb_msc_stats(void) { return &S; }

void usb_msc_init(void)
{
    memset(s_b, 0, sizeof s_b);
    s_gen = 0u;
    s_werr = s_force = s_ejected = s_ua = s_rebooting = false;
    s_enabled = true;
    s_eject_ms = 0u;
    s_gen_seen = rf_core1_fat_gen();
    s_dirty_pub = 0xFFu;
    s_format = USB_FORMAT_NONE;
    S = (usb_msc_stats_t){ 0 };
}

/* ---------------------------------------------------------------- cache */
static bool any_st(uint8_t st)
{
    for (uint32_t i = 0; i < USB_MSC_NBUF; i++) {
        if (s_b[i].st == st) return true;
    }
    return false;
}

static void dirty_update(void)
{
    const uint8_t d = any_st(B_DIRTY) ? 1u : 0u;
    if (d != s_dirty_pub) {
        s_dirty_pub = d;
        rf_status_msc_dirty(d != 0u);
    }
}

bool usb_msc_ejected(void) { return s_ejected; }
bool usb_msc_dirty(void) { return any_st(B_DIRTY) || any_st(B_LENT); }

static int find(uint32_t blk, uint8_t st)
{
    int best = -1;
    for (uint32_t i = 0; i < USB_MSC_NBUF; i++) {
        if (s_b[i].st == st && s_b[i].idx == blk && (best < 0 || s_b[i].gen > s_b[best].gen)) best = (int)i;
    }
    return best;
}

/* the data of block blk as the host last wrote it */
static const uint8_t *blk_src(uint32_t blk)
{
    int i = find(blk, B_DIRTY);
    if (i < 0) i = find(blk, B_LENT);
    if (i >= 0) return s_mem[i];
    return rf_flash_ptr(RF_FLASH_FAT_OFF + blk * USB_MSC_BLK);
}

static bool post(uint32_t i)
{
    rf_req_t rq;
    rq.op = (uint8_t)RF_OP_FAT_FLUSH;
    rq.src = (uint8_t)RF_SRC_BOOT;               /* D-S5.1: never held behind a CDC continuation */
    rq.seq = rf_mb_next_seq(RF_SRC_BOOT);
    rq.a[0] = s_b[i].idx;
    rq.a[1] = rq.a[2] = 0u;
    rq.p = s_mem[i];
    if (!rf_mb_req_push(RF_LANE_FLASH, &rq)) {
        S.post_full++;
        return false;
    }
    s_b[i].st = B_LENT;
    s_b[i].seq = rq.seq;
    S.flush_posts++;
    return true;
}

/* post every DIRTY buffer except block keep (-1: all) whose turn it is; only while the gate allows */
static void post_dirty(int keep, bool all, uint32_t now_ms)
{
    if (!any_st(B_DIRTY) || !usb_msc_flash_allowed()) return;
    for (uint32_t i = 0; i < USB_MSC_NBUF; i++) {
        if (s_b[i].st != B_DIRTY || (int)s_b[i].idx == keep) continue;
        if (!all && (uint32_t)(now_ms - s_b[i].t_ms) < USB_MSC_IDLE_MS) continue;
        if (!all) S.idle_flushes++;
        (void)post(i);
    }
}

/* review fix (D-S5.10): a FAT op core0 has not completed yet (an I2C FILE_PROGRAM / FAT_FORMAT, a
 * FILE-mode TAG_START / SLOT_LOAD, our own FAT_FORMAT): no buffer is filled from flash (or from a LENT
 * copy, which is as old) until it is done, so a buffer never carries the pre-FILE_PROGRAM bytes of a
 * block over the patch, and msc_dirty stays down until core0 has read what it was ordered to read */
static bool fill_fenced(void) { return s_format == USB_FORMAT_PENDING || rf_core1_fat_busy(); }

/* the buffer that takes host writes for block blk, or -1 (none free, or fenced) */
static int wbuf(uint32_t blk, uint32_t now_ms)
{
    int i = find(blk, B_DIRTY);
    if (i >= 0) return i;
    post_dirty((int)blk, true, now_ms);
    if (fill_fenced()) {
        S.fenced++;
        return -1;
    }
    i = find(blk, B_FREE);
    if (i < 0) {
        for (uint32_t k = 0; k < USB_MSC_NBUF && i < 0; k++) {
            if (s_b[k].st == B_FREE) i = (int)k;
        }
    }
    if (i < 0) return -1;
    memcpy(s_mem[i], blk_src(blk), USB_MSC_BLK);   /* a LENT copy of blk, else flash */
    s_b[i].st = B_DIRTY;
    s_b[i].idx = (uint8_t)blk;
    s_b[i].tries = 0u;
    s_b[i].gen = ++s_gen;
    s_b[i].t_ms = now_ms;
    return i;
}

static bool has_free(void *ctx)
{
    (void)ctx;
    return any_st(B_FREE) && !fill_fenced();
}

bool usb_msc_rsp(const rf_rsp_t *rs)
{
    if (rs->src != (uint8_t)RF_SRC_BOOT) return false;
    if (rs->op == (uint8_t)RF_OP_FAT_FORMAT) {
        if (s_format != USB_FORMAT_PENDING || rs->seq != s_fmt_seq) return true;
        s_format = rs->rc == (int32_t)RF_RC_OK ? USB_FORMAT_OK : USB_FORMAT_FAILED;
        if (s_format == USB_FORMAT_OK) {
            s_ua = true;                               /* media changed, even if /format gave up waiting */
            S.formats++;
        }
        return true;
    }
    if (rs->op != (uint8_t)RF_OP_FAT_FLUSH) return false;
    for (uint32_t i = 0; i < USB_MSC_NBUF; i++) {
        mbuf_t *b = &s_b[i];
        if (b->st != B_LENT || b->seq != rs->seq) continue;
        if (rs->rc == (int32_t)RF_RC_OK) {
            b->st = B_FREE;
            S.flush_ok++;
        } else {
            S.flush_err++;
            bool newer = false;
            for (uint32_t k = 0; k < USB_MSC_NBUF; k++) {
                if (k != i && s_b[k].st != B_FREE && s_b[k].idx == b->idx && s_b[k].gen > b->gen) newer = true;
            }
            if (newer || ++b->tries >= USB_MSC_FLUSH_TRIES) {
                if (!newer) s_werr = true;
                b->st = B_FREE;
                S.flush_drop++;
            } else {
                b->st = B_DIRTY;                        /* retried by the idle rule or the next SYNC */
                b->t_ms = usb_now_ms();
            }
        }
        dirty_update();
        return true;
    }
    return false;
}

/* §7.3 step 4: an I2C FILE_PROGRAM answered OK since the last look -> UNIT ATTENTION pending. Checked
 * by the task and by TEST UNIT READY itself (a TUR processed by tud_task in the step right after the
 * response must already report it). */
static void ua_check(void)
{
    const uint32_t g = rf_core1_fat_gen();
    if (g != s_gen_seen) {
        s_gen_seen = g;
        s_ua = true;
    }
}

void usb_msc_task(uint32_t now_ms)
{
    ua_check();
    if (rf_core1_fat_sync_take()) s_force = true;
    post_dirty(-1, s_force, now_ms);
    if (!any_st(B_DIRTY)) s_force = false;
    dirty_update();
}

static bool sync_done(void *ctx)
{
    (void)ctx;
    post_dirty(-1, true, usb_now_ms());
    dirty_update();
    return s_format != USB_FORMAT_PENDING && !any_st(B_DIRTY) && !any_st(B_LENT);
}

bool usb_msc_sync(uint32_t max_ticks)
{
    S.syncs++;
    bool ok = rf_core1_wait(sync_done, (void *)0, max_ticks);
    if (s_werr) {
        s_werr = false;
        ok = false;
    }
    if (!ok) S.sync_fail++;
    return ok;
}

void usb_msc_rebooting(bool on) { s_rebooting = on; }
void usb_msc_set_enabled(bool on) { s_enabled = on; }

void usb_msc_mount_event(bool mounted)
{
    (void)mounted;
    s_ejected = false;            /* a new bus session (or its end) reloads the medium */
}

/* review fix (D-S5.12): the host went away (suspend, unmount, a bus reset): post every DIRTY buffer as
 * soon as the start gate allows (at once while suspended) instead of after the idle time */
void usb_msc_bus_idle(void)
{
    if (any_st(B_DIRTY)) s_force = true;
}

static bool fmt_done(void *ctx)
{
    (void)ctx;
    if (s_format == USB_FORMAT_NONE && usb_msc_flash_allowed()) {
        rf_req_t rq;
        rq.op = (uint8_t)RF_OP_FAT_FORMAT;
        rq.src = (uint8_t)RF_SRC_BOOT;
        rq.seq = rf_mb_next_seq(RF_SRC_BOOT);
        rq.a[0] = rq.a[1] = rq.a[2] = 0u;
        rq.p = (void *)0;
        if (rf_mb_req_push(RF_LANE_FLASH, &rq)) {
            s_fmt_seq = rq.seq;
            s_format = USB_FORMAT_PENDING;
        }
    }
    return s_format == USB_FORMAT_OK || s_format == USB_FORMAT_FAILED;
}

usb_format_result_t usb_msc_format_status(void) { return s_format; }

usb_format_result_t usb_msc_format(void)
{
    if (usb_msc_pending()) return USB_FORMAT_REFUSED;
    const uint32_t now = usb_now_ms();
    /* MSC switched off: a host configured on CDC alone has no medium to protect */
    if (usb_desc_msc_enabled() && tud_mounted() &&
        !(s_ejected && (uint32_t)(now - s_eject_ms) >= 1000u)) return USB_FORMAT_REFUSED;
    if (!rf_core1_storage_ready() || !usb_msc_sync(USB_MSC_SYNC_TICKS)) {
        s_format = USB_FORMAT_FAILED;
        return s_format;
    }
    s_format = USB_FORMAT_NONE;
    (void)rf_core1_wait(fmt_done, (void *)0, USB_MSC_SYNC_TICKS);
    /* No request ever posted if the gate stayed shut or the lane full.
     * Once posted, only its matching completion can release the fence. */
    if (s_format == USB_FORMAT_NONE) s_format = USB_FORMAT_FAILED;
    return s_format;
}

/* ---------------------------------------------------------------- TinyUSB MSC callbacks (tud_task) */
static bool ready(uint8_t lun)
{
    if (s_enabled && rf_core1_storage_ready() && !s_ejected && !s_rebooting) return true;
    (void)tud_msc_set_sense(lun, SCSI_SENSE_NOT_READY, 0x3A, 0x00);   /* medium not present */
    S.not_ready++;
    return false;
}

/* An early remount must not expose the old FAT or a half-formatted
 * volume. Writes already wait on fill_fenced() before taking a buffer. */
static bool readable(uint8_t lun)
{
    if (!ready(lun)) return false;
    if (s_format != USB_FORMAT_PENDING) return true;
    (void)tud_msc_set_sense(lun, SCSI_SENSE_NOT_READY, 0x04, 0x04);   /* format in progress */
    S.not_ready++;
    return false;
}

void tud_msc_inquiry_cb(uint8_t lun, uint8_t vendor_id[8], uint8_t product_id[16], uint8_t product_rev[4])
{
    (void)lun;
    usb_desc_inquiry(vendor_id, product_id, product_rev);
}

bool tud_msc_test_unit_ready_cb(uint8_t lun)
{
    if (!readable(lun)) return false;
    ua_check();
    if (s_ua) {
        s_ua = false;
        (void)tud_msc_set_sense(lun, SCSI_SENSE_UNIT_ATTENTION, 0x28, 0x00);   /* medium may have changed */
        S.ua++;
        return false;
    }
    return true;
}

void tud_msc_capacity_cb(uint8_t lun, uint32_t *block_count, uint16_t *block_size)
{
    (void)lun;
    *block_count = FAT12_SECTORS;
    *block_size = (uint16_t)FAT12_SECTOR;
}

bool tud_msc_is_writable_cb(uint8_t lun)
{
    (void)lun;
    return true;
}

bool tud_msc_start_stop_cb(uint8_t lun, uint8_t power_condition, bool start, bool load_eject)
{
    (void)power_condition;
    if (start) {
        if (load_eject) s_ejected = false;               /* load */
        return true;
    }
    /* Start 0: a stop (LoEj 0) or an eject (LoEj 1). Review fix (D-S5.12): a stop syncs too (the host
     * may cut power next, e.g. sg_start --stop, a host's power-off of the drive) */
    if (!usb_msc_sync(USB_MSC_SYNC_TICKS)) {
        (void)tud_msc_set_sense(lun, SCSI_SENSE_MEDIUM_ERROR, 0x0C, 0x00);   /* write error */
        return false;
    }
    if (!load_eject) return true;
    s_ejected = true;
    s_eject_ms = usb_now_ms();
    S.ejects++;
    return true;
}

static bool range_ok(uint8_t lun, uint32_t lba, uint32_t offset, uint32_t n)
{
    if (lba < FAT12_SECTORS && offset < FAT12_SECTOR &&
        (uint64_t)lba * FAT12_SECTOR + offset + n <= (uint64_t)VOL_BYTES)
        return true;
    (void)tud_msc_set_sense(lun, SCSI_SENSE_ILLEGAL_REQUEST, 0x21, 0x00);   /* LBA out of range */
    return false;
}

int32_t tud_msc_read10_cb(uint8_t lun, uint32_t lba, uint32_t offset, void *buffer, uint32_t bufsize)
{
    if (!readable(lun) || !range_ok(lun, lba, offset, bufsize)) return -1;
    uint8_t *dst = (uint8_t *)buffer;
    uint32_t a = lba * FAT12_SECTOR + offset, done = 0u;
    while (done < bufsize) {
        const uint32_t blk = a / USB_MSC_BLK, o = a % USB_MSC_BLK;
        uint32_t n = USB_MSC_BLK - o;
        if (n > bufsize - done) n = bufsize - done;
        memcpy(dst + done, blk_src(blk) + o, n);
        done += n;
        a += n;
    }
    S.reads++;
    return (int32_t)bufsize;
}

int32_t tud_msc_write10_cb(uint8_t lun, uint32_t lba, uint32_t offset, uint8_t *buffer, uint32_t bufsize)
{
    if (!ready(lun) || !range_ok(lun, lba, offset, bufsize)) return -1;
    const uint32_t now = usb_now_ms();
    uint32_t a = lba * FAT12_SECTOR + offset, done = 0u;
    while (done < bufsize) {
        const uint32_t blk = a / USB_MSC_BLK, o = a % USB_MSC_BLK;
        uint32_t n = USB_MSC_BLK - o;
        if (n > bufsize - done) n = bufsize - done;
        const int i = wbuf(blk, now);
        if (i < 0) break;
        memcpy(s_mem[i] + o, buffer + done, n);
        s_b[i].t_ms = now;
        done += n;
        a += n;
    }
    dirty_update();
    if (done == 0u) {
        /* both buffers DIRTY / LENT: wait for a tick or a flush response, then let TinyUSB re-post */
        S.write_waits++;
        (void)rf_core1_wait(has_free, (void *)0, 1u);
        return 0;
    }
    S.writes++;
    return (int32_t)done;
}

int32_t tud_msc_scsi_cb(uint8_t lun, uint8_t const scsi_cmd[16], void *buffer, uint16_t bufsize)
{
    (void)buffer;
    (void)bufsize;
    if (scsi_cmd[0] == 0x35u) {                          /* SYNCHRONIZE CACHE (10) */
        if (!ready(lun)) return -1;
        if (!usb_msc_sync(USB_MSC_SYNC_TICKS)) {
            (void)tud_msc_set_sense(lun, SCSI_SENSE_MEDIUM_ERROR, 0x0C, 0x00);
            return -1;
        }
        return 0;
    }
    (void)tud_msc_set_sense(lun, SCSI_SENSE_ILLEGAL_REQUEST, 0x20, 0x00);   /* invalid command op code */
    return -1;
}

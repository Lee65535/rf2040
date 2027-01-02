// SPDX-License-Identifier: MIT
/* Storage ops of the dispatcher's flash lane (docs/m3-design.md §4; M3-S2). See rf_store.h. core0,
 * flash, called by rf_dispatch.c only (through the rf_app_hooks.h hooks). */
#include "rf_store.h"

#include <string.h>

#include "rf_app_cfg.h"       /* RF_APP_WDT_PACE_* */
#include "rf_app_hooks.h"
#include "rf_arena.h"
#include "rf_core1.h"        /* rf_core1_fed_us (finding 6) */
#include "pico/stdlib.h"     /* time_us_32, busy_wait_us_32 (target and host mock) */
#include "rf_flash.h"
#include "rf_settings.h"
#include "rf_status.h"
#include "rf_tagstore.h"
#include "rf_filerec.h"
#include "nfcstatus.h"      /* RM_ST_DONE, RM_ST_NOTEXEC */

static rf_store_stats_t S;
static rf_store_boot_report_t s_boot;

const rf_store_stats_t *rf_store_stats(void) { return &S; }
const rf_store_boot_report_t *rf_store_last_boot(void) { return &s_boot; }

static void beat(void)
{
    rf_status_beat();        /* §3.3: between the steps of a multi-step op (dispatcher point) */
}

/* Final-review finding 6 (§15.20): before every flash op of the store. core1 sits in the park (IRQs
 * masked, no tick) for each op; between two back-to-back ops its thread runs only in the gap (a verify, a
 * few hundred us) and may not reach its tick service, which feeds the watchdog, before the next park. One
 * dispatcher op can run 9 erases + 86 page programs back to back (STORE_BOOT on a stale flash: a slot-log
 * rewrite through its spare 3 + 3, a journal-log rewrite 1 + 1, a replay 1 + 16, a format 4 + 66): 3.86 s
 * at the W25Q16JV datasheet maximum (400 ms erase, 3 ms page; §2.1), against the 3 s watchdog; FILE_PROGRAM
 * runs one (journalled: 2 erases + 32 pages) flush per record block. So when core1's
 * last feed is RF_APP_WDT_PACE_MS old, core0 waits for the next one (core1 is not parked now; its 1 ms tick
 * is pending), at most RF_APP_WDT_PACE_WAIT_MS: a hung core1 still lets the watchdog fire. */
static uint32_t s_wd_paces;
uint32_t rf_store_wd_paces(void) { return s_wd_paces; }
static void wd_pace(void)
{
    const uint32_t age_max = RF_APP_WDT_PACE_MS * 1000u;
    if ((uint32_t)(time_us_32() - rf_core1_fed_us()) < age_max) return;
    s_wd_paces++;
    const uint32_t t0 = time_us_32();
    while ((uint32_t)(time_us_32() - rf_core1_fed_us()) >= age_max &&
           (uint32_t)(time_us_32() - t0) < RF_APP_WDT_PACE_WAIT_MS * 1000u) {
        busy_wait_us_32(RF_APP_WDT_PACE_POLL_US);
    }
}

/* The device every store op hands the pure layer: rf_flash_dev with a beat before each erase / program
 * (M3-S2 review fix: an EpWrite whose intent record rolls the commit log over through its spare runs 5
 * sector ops back to back inside the pure layer; beating per op keeps the longest beat gap at ONE
 * flash op, <= ~0.45 s worst case, whatever the op count). */
static const uint8_t *bdev_ptr(void *c, uint32_t off)
{
    (void)c;
    return rf_flash_ptr(off);
}
static rf_fl_err_t bdev_write(void *c, uint32_t off, const uint8_t *src, uint32_t len)
{
    (void)c;
    wd_pace();
    beat();
    return rf_fl_dev_write(&rf_flash_dev, off, src, len);
}
static rf_fl_err_t bdev_program(void *c, uint32_t off, const uint8_t *src, uint32_t len)
{
    (void)c;
    wd_pace();
    beat();
    return rf_fl_dev_program(&rf_flash_dev, off, src, len);
}
static const rf_fl_dev_t s_dev = { bdev_ptr, bdev_write, bdev_program, (void *)0 };

/* ---------------------------------------------------------------- scratch (reader arena, §3.5) */
static uint8_t *scratch_claim(void)
{
    if (rf_arena_owner() == RF_ARENA_SNIFF) return (uint8_t *)0;   /* the sniff ring lives there */
    (void)rf_arena_claim(RF_ARENA_FLASH);
    return rf_arena.flash.sec;
}
static void scratch_release(void)
{
    rf_arena_release(RF_ARENA_FLASH);
}

/* ---------------------------------------------------------------- volume */
static const uint8_t *vol_sec(void *c, uint16_t lba)
{
    (void)c;
    if (lba >= FAT12_SECTORS) return (const uint8_t *)0;
    return rf_flash_ptr(RF_FLASH_FAT_OFF + (uint32_t)lba * FAT12_SECTOR);
}

bool rf_vol_valid(fat12_bpb_t *b)
{
    const fat12_dev_t d = { vol_sec, (void *)0 };
    return fat12_check(&d, b);
}

#define FELICA_DIR_OFF   (FAT12_FELICA_DIR_LBA * FAT12_SECTOR)
#define FELICA_DIR_BLOCK (FELICA_DIR_OFF / RF_FLASH_SECTOR)
_Static_assert(FELICA_DIR_BLOCK > 0u && FELICA_DIR_BLOCK < RF_VOL_SECTORS, "separate directory block");

/* Journal the extra directory's block as well as every block that holds a sector below the data area
 * (boot sector, reserved sectors, every FAT copy, the root directory) of the geometry on flash, not
 * block 0 only: fat12_check accepts any sane host format (2 FATs, 512 root entries: LBAs 0..34 = blocks
 * 0..4). Without a valid volume on flash (a host format in progress) every block is journalled. */
static bool vol_journalled(uint32_t idx)
{
    if (idx == 0u || idx == FELICA_DIR_BLOCK) return true;
    fat12_bpb_t b;
    if (!rf_vol_valid(&b)) return true;
    return idx * (RF_FLASH_SECTOR / FAT12_SECTOR) < (uint32_t)b.data_lba;
}

/* A replay armed for ANOTHER block (a flush abandoned after its record, e.g. a verify failure in its
 * target write, with no boot since) would be dropped by this flush's journal write: apply it first.
 * The replay needs the arena scratch: a caller that holds it (its image is in rf_arena.flash.sec) must
 * settle before it claims (rf_vol_format, file_program). Final-review fix 3 (§15.20): if a replay is
 * still needed while the scratch is held, refuse (RF_FL_NOT_READY) instead of overwriting the caller's
 * image with the journal sector (rf_vol_format wrote that block's image as volume block 0). */
static rf_fl_err_t settle_replay(uint32_t idx)
{
    uint16_t b;
    if (rf_fl_jrnl_decide(rf_flash_ptr(RF_FLASH_JLOG_OFF), rf_flash_ptr(RF_FLASH_JRNL_OFF),
                          rf_flash_ptr(RF_FLASH_FAT_OFF), &b) != RF_JR_REPLAY || b == idx)
        return RF_FL_OK;
    if (rf_arena_owner() == RF_ARENA_FLASH) return RF_FL_NOT_READY;
    uint8_t *scr = scratch_claim();
    if (scr == (uint8_t *)0) return RF_FL_NOT_READY;
    const rf_fl_err_t e = rf_fl_jrnl_boot(&s_dev, scr, (rf_jr_decision_t *)0);
    scratch_release();
    if (e == RF_FL_OK) S.replays++;
    beat();
    return e;
}

/* Journalled write of volume block idx (rule 7): journal, record, target; one flash op per step, beat
 * between. */
static rf_fl_err_t jflush(uint32_t idx, const uint8_t *img)
{
    rf_fl_err_t e0 = settle_replay(idx);
    if (e0 != RF_FL_OK) return e0;
    rf_fl_jflush_t j;
    rf_fl_jflush_begin(&j, (uint16_t)idx, img);
    bool done = false;
    for (uint32_t step = 0; step < 4u && !done; step++) {
        const rf_fl_err_t e = rf_fl_jflush_step(&s_dev, &j, &done);
        if (e != RF_FL_OK) return e;      /* abandoned: the journal decides at the next boot */
        beat();
    }
    S.flushes_jrnl++;
    return done ? RF_FL_OK : RF_FL_VERIFY;
}

rf_fl_err_t rf_vol_flush_sector(uint32_t idx, const uint8_t *buf)
{
    if (idx >= RF_VOL_SECTORS || buf == (const uint8_t *)0) return RF_FL_RANGE;
    S.flushes++;
    if (vol_journalled(idx)) return jflush(idx, buf);
    const uint32_t off = RF_FLASH_FAT_OFF + idx * RF_FLASH_SECTOR;
    if (memcmp(rf_flash_ptr(off), buf, RF_FLASH_SECTOR) == 0) return RF_FL_OK;   /* already there */
    wd_pace();                                    /* finding 6: FILE_PROGRAM writes several in a row */
    return rf_flash_write_sector(off, buf);
}

rf_fl_err_t rf_vol_format(void)
{
    /* final-review fix 3 (§15.20): a replay armed for another block is applied BEFORE the formatted image
     * is built in the arena scratch (jflush's own settle step would reuse that buffer), as file_program
     * does */
    const rf_fl_err_t e0 = settle_replay(0xFFFFFFFFu);
    if (e0 != RF_FL_OK) return e0;
    uint8_t *img = scratch_claim();
    if (img == (uint8_t *)0) return RF_FL_NOT_READY;
    /* Initialise the extra directory before publishing its FAT allocation and
     * root entry. Preserve the other seven sectors in its erase block. Reuse
     * the arena only after verification, so a first-boot cut leaves either
     * an invalid BPB (retry at boot) or a complete, recoverable new volume. */
    const uint8_t *tail = rf_flash_ptr(RF_FLASH_FAT_OFF + FELICA_DIR_BLOCK * RF_FLASH_SECTOR);
    const uint32_t off = FELICA_DIR_OFF % RF_FLASH_SECTOR;
    memcpy(img, tail, RF_FLASH_SECTOR);
    fat12_format_felica_dir(img + off);
    rf_fl_err_t e = RF_FL_OK;
    if (memcmp(img + off, tail + off, FAT12_SECTOR) != 0) {
        e = jflush(FELICA_DIR_BLOCK, img);
    }
    if (e == RF_FL_OK) {
        (void)fat12_format(img);
        e = jflush(0u, img);
    }
    scratch_release();
    if (e == RF_FL_OK) S.formats++;
    return e;
}

/* ---------------------------------------------------------------- FILE_TAG records (M3-S5, §7.3) */
/* core1's MSC cache holds host writes it has not posted yet (rf_status msc_dirty, §7.1 "coherence"):
 * core1 flushes before it posts a FILE-mode TAG_START / SLOT_LOAD, FILE_PROGRAM or FAT_FORMAT
 * (rf_core1.c be_post), so this is the defence in depth: a FAT read or write-back is refused (0x0040)
 * rather than run on a volume the host is still changing. */
static bool msc_dirty(void)
{
    rf_status_slot_t sl;
    rf_status_get(&sl);
    return sl.msc_dirty != 0u;
}

static const fat12_dev_t s_vol = { vol_sec, (void *)0 };

bool rf_hook_file_read(const rf_pers_desc_t *d, uint32_t tag_addr, uint8_t *dst, uint32_t len)
{
    if (d == (const rf_pers_desc_t *)0 || dst == (uint8_t *)0 || d->src != RF_PERS_SRC_FILE) return false;
    const rf_filerec_desc_t *fd = rf_filerec_lookup(d->tag_type);
    if (fd == (const rf_filerec_desc_t *)0 || fd->size > len || tag_addr > 0xFFFFu) return false;
    if (msc_dirty()) {
        S.file_dirty++;
        return false;
    }
    fat12_bpb_t b;
    if (!rf_vol_valid(&b)) return false;
    if (rf_filerec_read(&s_vol, &b, d->tag_type, tag_addr, dst, len) != fd->size) return false;
    memset(dst + fd->size, 0xFF, len - fd->size);   /* the rest of the slot-sized image reads as erased */
    S.file_reads++;
    return true;
}

/* RF_OP_FILE_PROGRAM (§7.3 steps 2-3): a[0] Mode 0x04tt, a[1] record index, p = staging (the record is its
 * first rec_size bytes). The record must lie inside the file (never extends it or allocates clusters).
 * Each erase block the record touches (rf_filerec_plan / _erase_blocks; any fragmentation) is read into
 * the reader arena, patched and written with rf_vol_flush_sector (journalled when it holds metadata). A
 * replay armed for some block is applied first: rf_vol_flush_sector's own settle step would reuse the
 * arena, which holds the patched image by then. */
static rf_fl_err_t file_program(const rf_req_t *rq)
{
    if ((rq->a[0] >> 8) != 0x04u || rq->a[1] > 0xFFFFu || rq->p == (void *)0) return RF_FL_RANGE;
    if (msc_dirty()) {
        S.file_dirty++;
        return RF_FL_NOT_READY;
    }
    const uint8_t tt = (uint8_t)rq->a[0];
    if (rf_filerec_lookup(tt) == (const rf_filerec_desc_t *)0) return RF_FL_RANGE;
    /* Replay may change the FAT or the directory. Validate and plan against
     * the settled volume, never a stale mapping from before the replay. */
    rf_fl_err_t e = settle_replay(0xFFFFFFFFu);
    if (e != RF_FL_OK) return e;
    fat12_bpb_t b;
    if (!rf_vol_valid(&b)) return RF_FL_RANGE;
    rf_filerec_seg_t seg[RF_FILEREC_SEG_MAX];
    const uint32_t n = rf_filerec_plan(&s_vol, &b, tt, rq->a[1], seg, RF_FILEREC_SEG_MAX);
    if (n == 0u) return RF_FL_RANGE;                       /* no file / record past EOF / broken chain */
    uint16_t blk[RF_FILEREC_SEG_MAX];
    const uint32_t nb = rf_filerec_erase_blocks(seg, n, blk, RF_FILEREC_SEG_MAX);
    const uint8_t *src = (const uint8_t *)rq->p;
    for (uint32_t k = 0; k < nb && e == RF_FL_OK; k++) {
        uint8_t *img = scratch_claim();
        if (img == (uint8_t *)0) return RF_FL_NOT_READY;
        memcpy(img, rf_flash_ptr(RF_FLASH_FAT_OFF + (uint32_t)blk[k] * RF_FLASH_SECTOR), RF_FLASH_SECTOR);
        for (uint32_t i = 0; i < n; i++) {
            if (seg[i].lba / RF_FILEREC_SEC_PER_ERASE != blk[k]) continue;
            memcpy(img + (uint32_t)(seg[i].lba % RF_FILEREC_SEC_PER_ERASE) * FAT12_SECTOR + seg[i].sec_off,
                   src + seg[i].rec_off, seg[i].len);
        }
        e = rf_vol_flush_sector(blk[k], img);
        scratch_release();
        beat();
    }
    if (e == RF_FL_OK) S.file_programs++;
    return e;
}

/* ---------------------------------------------------------------- RF_OP_STORE_BOOT */
rf_fl_err_t rf_store_boot(rf_store_boot_report_t *rep)
{
    rf_store_boot_report_t r;
    memset(&r, 0, sizeof r);
    S.boots++;
    uint8_t *scr = scratch_claim();
    /* §1.6 stale-record rule on both logs, then the journal (the order of rf_fl_store_boot). Review fix:
     * the steps run independently (a failed slot-log rewrite no longer skips the journal replay); rc is
     * the first error, each step's own result is in the report. */
    r.log.e_slog = r.log.e_jlog = r.log.e_jr = RF_FL_NOT_READY;
    if (scr != (uint8_t *)0) {
        r.log.e_slog = rf_fl_log_boot(&s_dev, &rf_fl_slog, &r.log.slog_rewritten);
        beat();
        r.log.e_jlog = rf_fl_log_boot(&s_dev, &rf_fl_jlog, &r.log.jlog_rewritten);
        beat();
        r.log.e_jr = rf_fl_jrnl_boot(&s_dev, scr, &r.log.jr);
        beat();
        scratch_release();
    }
    rf_fl_err_t e = r.log.e_slog != RF_FL_OK ? r.log.e_slog : r.log.e_jlog != RF_FL_OK ? r.log.e_jlog : r.log.e_jr;
    /* rule 8: format only when the boot sector is invalid; a replay failure (or a refused one) leaves
     * the volume alone: keyed on the replay's own result */
    if (r.log.e_jr == RF_FL_OK && !rf_vol_valid((fat12_bpb_t *)0)) {
        const rf_fl_err_t ef = rf_vol_format();
        r.formatted = ef == RF_FL_OK;
        if (e == RF_FL_OK) e = ef;
    }
    r.vol_ok = rf_vol_valid((fat12_bpb_t *)0);
    s_boot = r;
    if (rep != (rf_store_boot_report_t *)0) *rep = r;
    return e;
}

/* ---------------------------------------------------------------- hooks (rf_app_hooks.h) */
int32_t rf_hook_flash_op(const rf_req_t *rq, uint16_t *nfc_status)
{
    *nfc_status = 0u;
    rf_fl_err_t e;
    uint16_t ok_st = 0u;
    S.ops++;
    rf_flash_lane(true);
    switch (rq->op) {
    case RF_OP_SLOT_PROGRAM:
        S.slot_programs++;
        /* rf_slot_program (rf_tagstore.h) over the beating device */
        e = rq->a[0] > 0xFFFFu || rq->p == (void *)0 || !rf_slot_addr_ok((uint16_t)rq->a[0])
                ? RF_FL_RANGE
                : rf_fl_slot_program(&s_dev, (uint16_t)(rq->a[0] >> 12), (const uint8_t *)rq->p);
        break;
    case RF_OP_SETTINGS_SAVE: {
        S.settings_saves++;
        rf_settings_t s, saved;
        if (rq->a[0] == RF_SET_SAVE_RGB && rq->src == RF_SRC_BOOT && rq->p) {
            const rf_settings_t *rgb = rq->p;
            (void)rf_settings_load_dev(&s_dev, &s);
            s.led_level = rgb->led_level;
            s.led_mode = rgb->led_mode;
            s.led_speed = rgb->led_speed;
            for (unsigned i = 0; i < 3; i++) s.led_rgb[i] = rgb->led_rgb[i];
            e = rf_settings_save_dev(&s_dev, &s, &saved);
            ok_st = RM_ST_DONE;
            break;
        }
        if (rq->a[0] == RF_SET_SAVE_USB_MSC_ON || rq->a[0] == RF_SET_SAVE_USB_MSC_OFF) {
            (void)rf_settings_load_dev(&s_dev, &s);   /* active record: keep every other field */
            rf_settings_set_usb_msc(&s, rq->a[0] == RF_SET_SAVE_USB_MSC_ON);
            e = rf_settings_save_dev(&s_dev, &s, &saved);
            ok_st = RM_ST_DONE;
            break;
        }
        if (rq->a[0] != RF_SET_SAVE_SHADOW) {
            e = RF_FL_RANGE;
            break;
        }
        uint8_t *shadow = (uint8_t *)rq->p;
        if (shadow == (uint8_t *)0) {
            e = RF_FL_RANGE;
            break;
        }
        rf_settings_decode(shadow, &s);
        e = rf_settings_save_dev(&s_dev, &s, &saved);
        if (e == RF_FL_OK) rf_settings_encode(&saved, shadow);   /* lent to core0 until the response */
        ok_st = RM_ST_DONE;
        break;
    }
    case RF_OP_FILE_PROGRAM:
        e = file_program(rq);                     /* M3-S5 (§7.3) */
        break;
    case RF_OP_FAT_FLUSH:
        e = rf_vol_flush_sector(rq->a[0], (const uint8_t *)rq->p);
        break;
    case RF_OP_FAT_FORMAT:
        e = rf_vol_format();
        break;
    case RF_OP_STORE_BOOT:
        e = rf_store_boot((rf_store_boot_report_t *)0);
        break;
    default:
        e = RF_FL_RANGE;
        break;
    }
    rf_flash_lane(false);
    if (e != RF_FL_OK) S.errors++;
    *nfc_status = e == RF_FL_OK ? ok_st : (uint16_t)RM_ST_NOTEXEC;
    return (int32_t)e;
}

bool rf_hook_slot_read(uint32_t tag_addr, uint8_t *dst, uint32_t len, bool *torn)
{
    *torn = false;
    if (dst == (uint8_t *)0 || len != RF_FLASH_SLOT_SIZE || tag_addr > 0xFFFFu) return false;
    rf_slot_state_t st;
    if (rf_slot_load((uint16_t)tag_addr, dst, &st) != RF_FL_OK) return false;
    if (st == RF_SLOT_TORN) {
        *torn = true;
        S.torn_reads++;
    }
    return true;
}

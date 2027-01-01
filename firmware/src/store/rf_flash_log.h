// SPDX-License-Identifier: MIT
/* Flash layout, record logs, the FAT block-0 journal and the slot commit log: the PURE half of
 * rf_flash (docs/m3-design.md §1.6, §4.1 rule 7, §4.3; module map §1.1 "rf_flash ... journal and
 * commit logs"). M3-S2 pure subset.
 *
 * Everything here works on flash through a small device vtable (rf_fl_dev_t): a read view plus two
 * write primitives. The SDK-facing src/store/rf_flash.c (M3-S2 integration, NOT in this commit)
 * implements the vtable with rf_flash_ptr() (XIP no-alloc alias) and flash_safe_execute()
 * (erase / page program / verify, §4.1), and then rf_flash_log_append / rf_flash_log_last /
 * rf_slot_load / rf_slot_program / RF_OP_STORE_BOOT become one-line wrappers over the functions
 * below. Host tests (tests/host/test_flash_logs.c) drive the same code over an in-memory NOR model
 * with power cuts at every step.
 *
 * Pure C: no SDK headers, no libc calls; builds for host gcc and arm-none-eabi-gcc -mcpu=cortex-m0plus.
 * Runs from flash on core0 (dispatcher idle points only, §4.1 rule 4): nothing here is RF_RAMFUNC.
 *
 * ---- Record log (16 B records, 256 per 4 KB sector; §1.6, §4.1 rf_fl_rec_t) ----
 * A record is VALID when its magic is the log's magic, crc_rec == crc32(bytes [0, 12)) and its target
 * is in the log's range. EMPTY = all 0xFF. Anything else is BAD (torn append, or stale data from
 * other firmware: S11 keeps tag slots 3 and 4 at 0x1D3000 / 0x1D4000, G-53).
 *   - Append position: the first slot of the all-0xFF tail (one past the last non-empty record), so
 *     position order == append order and "the last record for a target" is the highest position.
 *     A clean log has no holes, so this is the contract's "first all-0xFF slot".
 *   - seq = (seq of the last valid record) + 1, mod 2^16 (informational; ordering is by position).
 *   - Full sector (no empty tail): ROLLOVER = erase + carry forward the newest valid record of every
 *     other target, then the new record, in ONE write_sector of one 256 B page (<= 16 records).
 *     Deviation from §1.6 "erase every 256 records": a plain erase would drop the commit record of
 *     every slot (all 16 would read UNKNOWN after each 256th EpWrite). A cut inside a one-sector
 *     rollover loses the carried records (those targets read "no record"); the slot log therefore
 *     rolls over through its spare sector (below), the journal log does not need to.
 *   - Stale-record rule (§1.6, boot, RF_OP_STORE_BOOT): a sector that holds any BAD record is
 *     rewritten once. Trigger exactly as the contract; the rewrite carries the valid records forward
 *     (same rollover page) instead of a plain erase, so a torn append (BAD tail after a power cut)
 *     costs one record, not the whole log. Foreign data has no valid records: the rewrite is then a
 *     plain erase, as the contract says.
 *
 * ---- FAT volume journal (§4.1 rule 7; block 0 and, review fix, every metadata block) ----
 *   (a) write the new 4 KB image to RF_FLASH_JRNL_OFF; (b) append {target 0xB0 + blk, crc32(image)} to
 *   the journal log (blk = the volume's 4 KB erase block, 0..31); (c) write the image to
 *   RF_FLASH_FAT_OFF + blk * 4 KB. One flash op per step (the dispatcher beats in between). Boot
 *   decision on the LAST valid record (by position, any block) only: the journal sector holds one
 *   image, so earlier records name overwritten images:
 *     no record                              -> NONE  (RF_JR_NO_RECORD)
 *     crc32(journal) != rec.crc_data          -> NONE  (RF_JR_JOURNAL_BAD: cut in (a) or (b))
 *     crc32(journal) == crc32(target) == rec  -> NONE  (RF_JR_APPLIED)
 *     crc32(journal) == rec, target differs   -> REPLAY journal -> block rec.target - 0xB0 (cut in (c))
 *   Every write of a journalled block MUST go through the journal (MSC flush AND the first-boot format,
 *   §7.2): a direct write would let an older journal image be replayed over it. Replay is idempotent.
 *   Rollover / stale rewrite of the journal log keep only the newest record (last_only): the decision
 *   never looks further back, and a carry per block would not fit one page for 32 blocks.
 *   Block 0 alone was journalled until the M3-S2 review: fat12_check accepts any sane host geometry (2
 *   FATs, 512 root entries: FAT + root up to LBA 34 = blocks 0..4), so rf_store.c now journals every
 *   block that holds a sector below the data area (rf_vol_flush_sector).
 *
 * ---- Slot commit log (§4.3) ----
 *   program = append {target slot, crc32(4096 B)} FIRST (an intent record), then write_sector(slot);
 *   state at load: OK = the last record's CRC matches the slot, UNKNOWN = no record, TORN = mismatch.
 *   Review fix (M3-S2 review, finding "first EpWrite unprotected"; §15.9 "Review fixes"): §4.3 wrote the
 *   record AFTER the slot, which protects a slot only when it already has a record: the first write to
 *   a never-committed slot (a new device, an upgrade) cut inside its program read UNKNOWN, which
 *   is accepted, with a half-programmed image. Intent first: a cut before or inside the append leaves
 *   the previous record (or none) with the old data untouched; a cut anywhere in the slot erase / program
 *   reads TORN; complete reads OK. When the last record already names src (an earlier attempt that was
 *   cut after its record), the append is skipped.
 *
 * ---- Rollover shadow (slot log only; review fix, finding "TORN -> UNKNOWN after a cut rollover") ----
 *   A cut between the erase and the page program of a one-sector rollover (or stale rewrite) loses every
 *   carried record: a TORN slot would then read UNKNOWN (accepted) with its torn data. A log with a
 *   spare sector (rf_fl_slog: RF_FLASH_SLOTLOG_SPARE_OFF, taken from the §1.6 reserved area) rewrites
 *   through it: R1 erase spare + program the compacted page at spare page 0; R2 program a roll marker
 *   {RF_FL_MAGIC_ROLL, target = log sector >> 12, crc_data = crc32(page 0)} at spare page 1; R3 erase
 *   the log + program the page; R4 erase the spare. While the spare holds a valid marker whose CRC
 *   matches its page 0 the spare IS the log (rf_fl_log_view); every writer first finishes such a
 *   pending rollover (R3 + R4; "settle"), so the log is appended to only while the spare is not
 *   committed. A cut in R1 / R2 leaves the old log; in R3 / R4 the committed spare; never a blank log.
 *   The journal log needs no spare: its records matter only for a replay, and no replay can be pending
 *   while its log is rolled over (the flush's own step 0 has already rewritten the journal) or rewritten
 *   (a BAD tail means a torn step-1 append, i.e. a journal no record matches). */
#ifndef RF_FLASH_LOG_H
#define RF_FLASH_LOG_H

#include <stdbool.h>
#include <stdint.h>

/* ---- Flash map (§1.6, §4.1); offsets from the start of flash ---- */
#define RF_FLASH_SECTOR      0x1000u
#define RF_FLASH_PAGE        0x100u
#define RF_FLASH_CODE_LIMIT  0x1C0000u
#define RF_FLASH_SLOTS_OFF   0x1C0000u
#define RF_FLASH_SLOT_SIZE   0x1000u
#define RF_FLASH_SLOT_COUNT  16u
#define RF_FLASH_SET_A_OFF   0x1D0000u
#define RF_FLASH_SET_B_OFF   0x1D1000u
#define RF_FLASH_JRNL_OFF    0x1D2000u
#define RF_FLASH_JLOG_OFF    0x1D3000u
#define RF_FLASH_SLOTLOG_OFF 0x1D4000u
#define RF_FLASH_SLOTLOG_SPARE_OFF 0x1D5000u   /* review fix: slot-log rollover shadow (§1.6 reserved area) */
#define RF_FLASH_FAT_OFF     0x1E0000u
#define RF_FLASH_FAT_SIZE    0x20000u
#define RF_FLASH_SIZE_MIN    0x200000u   /* 2 MB, every supported board */

typedef enum { RF_FL_OK = 0, RF_FL_RANGE, RF_FL_LOCKOUT, RF_FL_VERIFY, RF_FL_NOT_READY } rf_fl_err_t;

/* 16 B log record, little-endian on flash (both cores are LE; the codec below is explicit anyway). */
typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t seq;
    uint16_t target;      /* slot 0..15, or RF_FL_TARGET_FAT0 = FAT block 0 */
    uint32_t crc_data;    /* crc32 of the 4 KB image */
    uint32_t crc_rec;     /* crc32 of bytes [0, 12) */
} rf_fl_rec_t;
_Static_assert(sizeof(rf_fl_rec_t) == 16u, "log record");

#define RF_FL_REC_SIZE    16u
#define RF_FL_LOG_RECS    (RF_FLASH_SECTOR / RF_FL_REC_SIZE)      /* 256 */
#define RF_FL_PAGE_RECS   (RF_FLASH_PAGE / RF_FL_REC_SIZE)        /* 16 */
#define RF_FL_CARRY_MAX   RF_FL_PAGE_RECS   /* a rollover page holds every target of a log */
#define RF_FL_TARGET_FAT0 0xB0u             /* journal record target of volume block 0; block b = 0xB0 + b */
#define RF_FL_JRNL_BLOCKS (RF_FLASH_FAT_SIZE / RF_FLASH_SECTOR)   /* 32: journal targets 0xB0..0xCF */
#define RF_FL_MAGIC_JLOG  0x314A4652u       /* "RFJ1" little-endian: journal log records */
#define RF_FL_MAGIC_SLOG  0x31434652u       /* "RFC1": slot commit records */
#define RF_FL_MAGIC_ROLL  0x31524652u       /* "RFR1": rollover marker in a log's spare sector */

/* A log: its sector, its magic (a record copied into the wrong log is BAD) and its target range. */
typedef struct {
    uint32_t off;
    uint32_t magic;
    uint16_t tgt_min, tgt_max;    /* inclusive; tgt_max - tgt_min < RF_FL_CARRY_MAX unless last_only */
    uint32_t spare;               /* rollover shadow sector, 0 = none (header "Rollover shadow") */
    bool     last_only;           /* compaction keeps only the newest record overall (journal log) */
} rf_fl_log_t;
extern const rf_fl_log_t rf_fl_jlog;   /* RF_FLASH_JLOG_OFF,    RFJ1, 0xB0..0xCF, no spare, last_only */
extern const rf_fl_log_t rf_fl_slog;   /* RF_FLASH_SLOTLOG_OFF, RFC1, 0..15, spare RF_FLASH_SLOTLOG_SPARE_OFF */

/* Flash device (implemented by rf_flash.c on the target, by an in-memory NOR model in tests). All
 * offsets are flash offsets. The pure layer reads back and verifies everything it writes (RF_FL_VERIFY),
 * so a device may or may not verify on its own. */
typedef struct {
    /* Read view of the 4 KB sector at off (4 KB-aligned); valid until the next write. */
    const uint8_t *(*ptr)(void *ctx, uint32_t off);
    /* Erase the 4 KB sector at off (4 KB-aligned), then program src[0, len) at off (len a multiple
     * of RF_FLASH_PAGE, <= RF_FLASH_SECTOR; len 0 = erase only). The rest of the sector stays 0xFF.
     * src is in SRAM (§4.1 rule 2), never a pointer returned by ptr(). */
    rf_fl_err_t (*write_sector)(void *ctx, uint32_t off, const uint8_t *src, uint32_t len);
    /* Page program without erase: off RF_FLASH_PAGE-aligned, len a multiple of RF_FLASH_PAGE, inside
     * one sector. NOR semantics: 0xFF bytes in src leave flash unchanged. */
    rf_fl_err_t (*program)(void *ctx, uint32_t off, const uint8_t *src, uint32_t len);
    void *ctx;
} rf_fl_dev_t;

/* The write primitives through a possibly read-only device (write_sector / program NULL, e.g. core1's
 * view for SettingsCtl 2, M3-S2): RF_FL_NOT_READY instead of a NULL call. Every writer here uses them. */
static inline rf_fl_err_t rf_fl_dev_write(const rf_fl_dev_t *dev, uint32_t off, const uint8_t *src, uint32_t len)
{
    return dev->write_sector ? dev->write_sector(dev->ctx, off, src, len) : RF_FL_NOT_READY;
}
static inline rf_fl_err_t rf_fl_dev_program(const rf_fl_dev_t *dev, uint32_t off, const uint8_t *src, uint32_t len)
{
    return dev->program ? dev->program(dev->ctx, off, src, len) : RF_FL_NOT_READY;
}

/* ---- Record codec ---- */
typedef enum { RF_FL_REC_EMPTY = 0, RF_FL_REC_VALID, RF_FL_REC_BAD } rf_fl_rec_class_t;
void              rf_fl_rec_encode(const rf_fl_rec_t *r, uint8_t out[RF_FL_REC_SIZE]);
void              rf_fl_rec_decode(const uint8_t in[RF_FL_REC_SIZE], rf_fl_rec_t *r);
void              rf_fl_rec_seal(rf_fl_rec_t *r, uint32_t magic);   /* sets magic and crc_rec */
rf_fl_rec_class_t rf_fl_rec_class(const uint8_t raw[RF_FL_REC_SIZE], const rf_fl_log_t *log);

/* ---- Log sector scan (sec = the 4 KB log sector) ---- */
typedef struct {
    uint16_t n_valid;
    uint16_t n_bad;
    uint16_t n_used;      /* index of the first slot of the all-0xFF tail; RF_FL_LOG_RECS = full */
    uint16_t last_seq;    /* seq of the last valid record (by position); 0 if none */
} rf_fl_scan_t;
void rf_fl_log_scan(const uint8_t *sec, const rf_fl_log_t *log, rf_fl_scan_t *s);
/* The last valid record of `target` (by position): the §4.1 rf_flash_log_last, over a sector view. */
bool rf_fl_log_last(const uint8_t *sec, const rf_fl_log_t *log, uint16_t target, rf_fl_rec_t *out);
/* The last valid record of any target (by position). */
bool rf_fl_log_newest(const uint8_t *sec, const rf_fl_log_t *log, rf_fl_rec_t *out);
/* The sector that currently IS the log: its spare while a rollover is committed there but not yet
 * settled (header "Rollover shadow"), else log->off. Readers scan this view; writers settle first. */
const uint8_t *rf_fl_log_view(const rf_fl_dev_t *dev, const rf_fl_log_t *log);
/* True when sec (a spare sector) holds a complete rollover of log: a valid roll marker in page 1 whose
 * crc_data matches page 0. */
bool rf_fl_log_spare_committed(const uint8_t *sec, const rf_fl_log_t *log);
/* §1.6 stale-record rule: true when any record is neither valid nor all-0xFF. */
bool rf_fl_log_stale(const uint8_t *sec, const rf_fl_log_t *log);
/* Rollover / rewrite page: the newest valid record of every target in ascending target order (seq
 * kept), except add->target when add != NULL, then *add (sealed by the caller) last. A last_only log
 * keeps only *add, or (add NULL) its newest valid record. Fills page with the records and 0xFF;
 * returns the number of records. */
uint32_t rf_fl_log_compact(const uint8_t *sec, const rf_fl_log_t *log, const rf_fl_rec_t *add,
                           uint8_t page[RF_FLASH_PAGE]);

/* Append {target, crc_data} (§4.1 rf_flash_log_append): settle a pending rollover, then seq = last + 1;
 * page program into the empty tail, or a rollover (through the spare when the log has one) when the
 * sector is full. *written (may be NULL) gets the sealed record. RF_FL_RANGE for a target outside the
 * log's range. */
rf_fl_err_t rf_fl_log_append(const rf_fl_dev_t *dev, const rf_fl_log_t *log, uint16_t target,
                             uint32_t crc_data, rf_fl_rec_t *written);
/* Boot (RF_OP_STORE_BOOT): settle a pending rollover, then apply the stale-record rule to one log
 * (the rewrite goes through the spare when the log has one). *rewritten (may be NULL) = the sector was
 * rewritten (either way). */
rf_fl_err_t rf_fl_log_boot(const rf_fl_dev_t *dev, const rf_fl_log_t *log, bool *rewritten);

/* ---- FAT volume journal ---- */
typedef enum { RF_JR_NO_RECORD = 0, RF_JR_JOURNAL_BAD, RF_JR_APPLIED, RF_JR_REPLAY } rf_jr_decision_t;
/* The boot decision table above. jrnl: the 4 KB journal sector; vol: the start of the volume (block b
 * at vol + b * 4 KB; only the last record's block is read). *blk (may be NULL) = the last record's
 * block (0 when there is no record). */
rf_jr_decision_t rf_fl_jrnl_decide(const uint8_t *jlog_sec, const uint8_t *jrnl, const uint8_t *vol,
                                   uint16_t *blk);
/* Boot: decide, and on RF_JR_REPLAY copy the journal into scratch (4 KB SRAM: write_sector never
 * takes a flash pointer) and write it to the target. Run after rf_fl_log_boot(jlog) (rf_fl_store_boot
 * does both; the rewrite keeps the newest valid record, so the decision is the same either way). */
rf_fl_err_t rf_fl_jrnl_boot(const rf_fl_dev_t *dev, uint8_t scratch[RF_FLASH_SECTOR],
                            rf_jr_decision_t *decision);

/* Journalled flush of volume block blk as dispatcher steps (one flash op per step, beat in between). */
typedef struct {
    const uint8_t *img;   /* 4 KB, SRAM, stable until done */
    uint32_t crc;
    uint16_t blk;         /* volume erase block 0..RF_FL_JRNL_BLOCKS-1 */
    uint8_t  step;        /* 0 journal, 1 log record, 2 target, 3 done */
} rf_fl_jflush_t;
void        rf_fl_jflush_begin(rf_fl_jflush_t *j, uint16_t blk, const uint8_t img[RF_FLASH_SECTOR]);
/* One step. *done = true when the flush is complete (also at once when the target already holds the
 * image AND rf_fl_jrnl_decide() is not RF_JR_REPLAY: no write at all; with a replay armed by an
 * abandoned earlier flush, all three steps run so the journal is re-armed with this image). On an
 * error the step is not advanced (the caller may retry it, or abandon the flush). RF_FL_RANGE for
 * blk >= RF_FL_JRNL_BLOCKS. */
rf_fl_err_t rf_fl_jflush_step(const rf_fl_dev_t *dev, rf_fl_jflush_t *j, bool *done);

/* ---- Tag slots (§4.3; rf_tagstore.h in M3-S2 wraps these with the §4.3 signatures) ---- */
typedef enum { RF_SLOT_OK = 0, RF_SLOT_UNKNOWN, RF_SLOT_TORN } rf_slot_state_t;
/* (tag_addr & 0x0FFF) == 0 (X_I2C.h:29); the slot is then tag_addr >> 12 (0..15). */
static inline bool rf_slot_addr_ok(uint16_t tag_addr) { return (tag_addr & 0x0FFFu) == 0u; }
/* State of slot `slot` whose 4 KB content is img, from the commit log sector. */
rf_slot_state_t rf_fl_slot_state(const uint8_t *slog_sec, uint16_t slot, const uint8_t *img);
/* Copy the slot into dst and report its state. RF_FL_RANGE for slot >= 16. */
rf_fl_err_t rf_fl_slot_load(const rf_fl_dev_t *dev, uint16_t slot, uint8_t dst[RF_FLASH_SLOT_SIZE],
                            rf_slot_state_t *st);
/* The intent record {slot, crc32(src)} (skipped when the last record already names src), then
 * write_sector(slot) (skipped when the slot already holds src). When the slot already holds src AND its
 * last record matches, nothing is written. */
rf_fl_err_t rf_fl_slot_program(const rf_fl_dev_t *dev, uint16_t slot, const uint8_t src[RF_FLASH_SLOT_SIZE]);

/* ---- RF_OP_STORE_BOOT body (§1.6, §4.1 rule 7): stale rule on both logs, then the journal ----
 * Review fix: the three steps run independently (a failure of one log's rewrite no longer skips the
 * journal replay); the return value is the first error, each step's own result is in the report. */
typedef struct {
    bool slog_rewritten;
    bool jlog_rewritten;
    rf_jr_decision_t jr;
    rf_fl_err_t e_slog, e_jlog, e_jr;   /* each step's result */
} rf_fl_boot_report_t;
rf_fl_err_t rf_fl_store_boot(const rf_fl_dev_t *dev, uint8_t scratch[RF_FLASH_SECTOR], rf_fl_boot_report_t *rep);

#endif /* RF_FLASH_LOG_H */

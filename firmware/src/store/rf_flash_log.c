// SPDX-License-Identifier: MIT
/* Pure half of rf_flash: record logs, FAT block-0 journal, slot commit log (docs/m3-design.md §1.6,
 * §4.1, §4.3). See rf_flash_log.h for the rules; M3-S2 pure subset. */
#include "rf_flash_log.h"

#include "rf_crc32.h"

const rf_fl_log_t rf_fl_jlog = { RF_FLASH_JLOG_OFF, RF_FL_MAGIC_JLOG, RF_FL_TARGET_FAT0,
                                 (uint16_t)(RF_FL_TARGET_FAT0 + RF_FL_JRNL_BLOCKS - 1u), 0u, true };
const rf_fl_log_t rf_fl_slog = { RF_FLASH_SLOTLOG_OFF, RF_FL_MAGIC_SLOG, 0u, (uint16_t)(RF_FLASH_SLOT_COUNT - 1u),
                                 RF_FLASH_SLOTLOG_SPARE_OFF, false };

/* ---- small helpers (loops, no libc) ---- */
static bool bytes_eq(const uint8_t *a, const uint8_t *b, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++)
        if (a[i] != b[i]) return false;
    return true;
}

static bool bytes_ff(const uint8_t *p, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++)
        if (p[i] != 0xFFu) return false;
    return true;
}

static void bytes_fill_ff(uint8_t *p, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) p[i] = 0xFFu;
}

static void bytes_copy(uint8_t *d, const uint8_t *s, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) d[i] = s[i];
}

static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t get32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static bool target_ok(const rf_fl_log_t *log, uint16_t t) { return t >= log->tgt_min && t <= log->tgt_max; }

/* ---- record codec ---- */
void rf_fl_rec_encode(const rf_fl_rec_t *r, uint8_t out[RF_FL_REC_SIZE])
{
    put32(out + 0, r->magic);
    put16(out + 4, r->seq);
    put16(out + 6, r->target);
    put32(out + 8, r->crc_data);
    put32(out + 12, r->crc_rec);
}

void rf_fl_rec_decode(const uint8_t in[RF_FL_REC_SIZE], rf_fl_rec_t *r)
{
    r->magic = get32(in + 0);
    r->seq = get16(in + 4);
    r->target = get16(in + 6);
    r->crc_data = get32(in + 8);
    r->crc_rec = get32(in + 12);
}

void rf_fl_rec_seal(rf_fl_rec_t *r, uint32_t magic)
{
    uint8_t raw[RF_FL_REC_SIZE];
    r->magic = magic;
    rf_fl_rec_encode(r, raw);
    r->crc_rec = rf_crc32(raw, 12u);
}

rf_fl_rec_class_t rf_fl_rec_class(const uint8_t raw[RF_FL_REC_SIZE], const rf_fl_log_t *log)
{
    if (bytes_ff(raw, RF_FL_REC_SIZE)) return RF_FL_REC_EMPTY;
    rf_fl_rec_t r;
    rf_fl_rec_decode(raw, &r);
    if (r.magic != log->magic) return RF_FL_REC_BAD;
    if (r.crc_rec != rf_crc32(raw, 12u)) return RF_FL_REC_BAD;
    if (!target_ok(log, r.target)) return RF_FL_REC_BAD;
    return RF_FL_REC_VALID;
}

/* ---- scan ---- */
void rf_fl_log_scan(const uint8_t *sec, const rf_fl_log_t *log, rf_fl_scan_t *s)
{
    s->n_valid = 0;
    s->n_bad = 0;
    s->n_used = 0;
    s->last_seq = 0;
    for (uint32_t i = 0; i < RF_FL_LOG_RECS; i++) {
        const uint8_t *raw = sec + i * RF_FL_REC_SIZE;
        switch (rf_fl_rec_class(raw, log)) {
        case RF_FL_REC_EMPTY:
            break;
        case RF_FL_REC_VALID:
            s->n_valid++;
            s->last_seq = get16(raw + 4);
            s->n_used = (uint16_t)(i + 1u);
            break;
        default:
            s->n_bad++;
            s->n_used = (uint16_t)(i + 1u);
            break;
        }
    }
}

bool rf_fl_log_last(const uint8_t *sec, const rf_fl_log_t *log, uint16_t target, rf_fl_rec_t *out)
{
    bool found = false;
    for (uint32_t i = 0; i < RF_FL_LOG_RECS; i++) {
        const uint8_t *raw = sec + i * RF_FL_REC_SIZE;
        if (rf_fl_rec_class(raw, log) != RF_FL_REC_VALID) continue;
        if (get16(raw + 6) != target) continue;
        if (out) rf_fl_rec_decode(raw, out);
        found = true;
    }
    return found;
}

bool rf_fl_log_newest(const uint8_t *sec, const rf_fl_log_t *log, rf_fl_rec_t *out)
{
    bool found = false;
    for (uint32_t i = 0; i < RF_FL_LOG_RECS; i++) {
        const uint8_t *raw = sec + i * RF_FL_REC_SIZE;
        if (rf_fl_rec_class(raw, log) != RF_FL_REC_VALID) continue;
        if (out) rf_fl_rec_decode(raw, out);
        found = true;
    }
    return found;
}

bool rf_fl_log_spare_committed(const uint8_t *sec, const rf_fl_log_t *log)
{
    const uint8_t *raw = sec + RF_FLASH_PAGE;
    rf_fl_rec_t m;
    rf_fl_rec_decode(raw, &m);
    if (m.magic != RF_FL_MAGIC_ROLL || m.crc_rec != rf_crc32(raw, 12u)) return false;
    if (m.target != (uint16_t)(log->off >> 12)) return false;
    return m.crc_data == rf_crc32(sec, RF_FLASH_PAGE);
}

const uint8_t *rf_fl_log_view(const rf_fl_dev_t *dev, const rf_fl_log_t *log)
{
    if (log->spare != 0u) {
        const uint8_t *sp = dev->ptr(dev->ctx, log->spare);
        if (rf_fl_log_spare_committed(sp, log)) return sp;
    }
    return dev->ptr(dev->ctx, log->off);
}

bool rf_fl_log_stale(const uint8_t *sec, const rf_fl_log_t *log)
{
    for (uint32_t i = 0; i < RF_FL_LOG_RECS; i++)
        if (rf_fl_rec_class(sec + i * RF_FL_REC_SIZE, log) == RF_FL_REC_BAD) return true;
    return false;
}

uint32_t rf_fl_log_compact(const uint8_t *sec, const rf_fl_log_t *log, const rf_fl_rec_t *add,
                           uint8_t page[RF_FLASH_PAGE])
{
    bytes_fill_ff(page, RF_FLASH_PAGE);
    if (log->last_only) {
        rf_fl_rec_t r;
        if (add) rf_fl_rec_encode(add, page);
        else if (rf_fl_log_newest(sec, log, &r)) rf_fl_rec_encode(&r, page);
        else return 0u;
        return 1u;
    }
    int16_t last[RF_FL_CARRY_MAX];
    uint32_t span = (uint32_t)(log->tgt_max - log->tgt_min) + 1u;
    if (span > RF_FL_CARRY_MAX) span = RF_FL_CARRY_MAX;   /* by construction never (header rule) */
    for (uint32_t t = 0; t < RF_FL_CARRY_MAX; t++) last[t] = -1;
    for (uint32_t i = 0; i < RF_FL_LOG_RECS; i++) {
        const uint8_t *raw = sec + i * RF_FL_REC_SIZE;
        if (rf_fl_rec_class(raw, log) != RF_FL_REC_VALID) continue;
        uint32_t t = (uint32_t)get16(raw + 6) - log->tgt_min;
        if (t < span) last[t] = (int16_t)i;
    }
    uint32_t n = 0;
    for (uint32_t t = 0; t < span; t++) {
        if (last[t] < 0) continue;
        if (add && (uint32_t)add->target == t + log->tgt_min) continue;
        if (n >= RF_FL_PAGE_RECS - (add ? 1u : 0u)) break;   /* cannot happen: span <= 16 */
        bytes_copy(page + n * RF_FL_REC_SIZE, sec + (uint32_t)last[t] * RF_FL_REC_SIZE, RF_FL_REC_SIZE);
        n++;
    }
    if (add) {
        rf_fl_rec_encode(add, page + n * RF_FL_REC_SIZE);
        n++;
    }
    return n;
}

/* Read back the sector after a rewrite: page in front, 0xFF after it. */
static rf_fl_err_t verify_rewrite(const rf_fl_dev_t *dev, uint32_t off, const uint8_t *page, uint32_t len)
{
    const uint8_t *s = dev->ptr(dev->ctx, off);
    if (!bytes_eq(s, page, len)) return RF_FL_VERIFY;
    if (!bytes_ff(s + len, RF_FLASH_SECTOR - len)) return RF_FL_VERIFY;
    return RF_FL_OK;
}

/* Finish a rollover committed in the spare (R3: the log <- spare page 0, skipped when it already holds
 * exactly that; R4: erase the spare). page: a 256 B SRAM buffer of the caller. *did = it was pending. */
static rf_fl_err_t log_settle(const rf_fl_dev_t *dev, const rf_fl_log_t *log, uint8_t page[RF_FLASH_PAGE],
                              bool *did)
{
    if (did) *did = false;
    if (log->spare == 0u) return RF_FL_OK;
    const uint8_t *sp = dev->ptr(dev->ctx, log->spare);
    if (!rf_fl_log_spare_committed(sp, log)) return RF_FL_OK;
    if (did) *did = true;
    bytes_copy(page, sp, RF_FLASH_PAGE);                 /* write_sector never takes a flash pointer */
    const uint8_t *a = dev->ptr(dev->ctx, log->off);
    rf_fl_err_t e;
    if (!(bytes_eq(a, page, RF_FLASH_PAGE) && bytes_ff(a + RF_FLASH_PAGE, RF_FLASH_SECTOR - RF_FLASH_PAGE))) {
        e = rf_fl_dev_write(dev, log->off, page, RF_FLASH_PAGE);
        if (e == RF_FL_OK) e = verify_rewrite(dev, log->off, page, RF_FLASH_PAGE);
        if (e != RF_FL_OK) return e;
    }
    e = rf_fl_dev_write(dev, log->spare, page, 0u);
    if (e == RF_FL_OK) e = verify_rewrite(dev, log->spare, page, 0u);
    return e;
}

/* Replace the log sector by page[0, len) (len RF_FLASH_PAGE, or 0 = plain erase). With a spare and
 * len != 0 through it (header "Rollover shadow": R1 .. R4); page is clobbered. */
static rf_fl_err_t log_rewrite(const rf_fl_dev_t *dev, const rf_fl_log_t *log, uint8_t page[RF_FLASH_PAGE],
                               uint32_t len)
{
    rf_fl_err_t e;
    if (log->spare == 0u || len == 0u) {       /* no records to lose: a plain erase is safe */
        e = rf_fl_dev_write(dev, log->off, page, len);
        if (e != RF_FL_OK) return e;
        return verify_rewrite(dev, log->off, page, len);
    }
    rf_fl_rec_t m;
    m.seq = 0u;
    m.target = (uint16_t)(log->off >> 12);
    m.crc_data = rf_crc32(page, RF_FLASH_PAGE);
    m.crc_rec = 0u;
    rf_fl_rec_seal(&m, RF_FL_MAGIC_ROLL);
    e = rf_fl_dev_write(dev, log->spare, page, RF_FLASH_PAGE);                 /* R1 */
    if (e == RF_FL_OK) e = verify_rewrite(dev, log->spare, page, RF_FLASH_PAGE);
    if (e != RF_FL_OK) return e;
    bytes_fill_ff(page, RF_FLASH_PAGE);
    rf_fl_rec_encode(&m, page);
    e = rf_fl_dev_program(dev, log->spare + RF_FLASH_PAGE, page, RF_FLASH_PAGE);   /* R2 */
    if (e != RF_FL_OK) return e;
    if (!rf_fl_log_spare_committed(dev->ptr(dev->ctx, log->spare), log)) return RF_FL_VERIFY;
    return log_settle(dev, log, page, (bool *)0);                             /* R3, R4 */
}

rf_fl_err_t rf_fl_log_append(const rf_fl_dev_t *dev, const rf_fl_log_t *log, uint16_t target,
                             uint32_t crc_data, rf_fl_rec_t *written)
{
    if (!target_ok(log, target)) return RF_FL_RANGE;
    uint8_t page[RF_FLASH_PAGE];
    rf_fl_err_t e = log_settle(dev, log, page, (bool *)0);
    if (e != RF_FL_OK) return e;
    const uint8_t *sec = dev->ptr(dev->ctx, log->off);
    rf_fl_scan_t sc;
    rf_fl_log_scan(sec, log, &sc);

    rf_fl_rec_t r;
    r.seq = (uint16_t)(sc.last_seq + 1u);
    r.target = target;
    r.crc_data = crc_data;
    r.crc_rec = 0;
    rf_fl_rec_seal(&r, log->magic);
    if (written) *written = r;

    if (sc.n_used < RF_FL_LOG_RECS) {
        uint32_t idx = sc.n_used;
        uint32_t pg = idx / RF_FL_PAGE_RECS;
        uint32_t in = (idx % RF_FL_PAGE_RECS) * RF_FL_REC_SIZE;
        bytes_fill_ff(page, RF_FLASH_PAGE);
        rf_fl_rec_encode(&r, page + in);
        e = rf_fl_dev_program(dev, log->off + pg * RF_FLASH_PAGE, page, RF_FLASH_PAGE);
        if (e != RF_FL_OK) return e;
        sec = dev->ptr(dev->ctx, log->off);
        if (!bytes_eq(sec + idx * RF_FL_REC_SIZE, page + in, RF_FL_REC_SIZE)) return RF_FL_VERIFY;
        return RF_FL_OK;
    }
    /* full: rollover with carry-forward (through the spare when the log has one) */
    (void)rf_fl_log_compact(sec, log, &r, page);
    return log_rewrite(dev, log, page, RF_FLASH_PAGE);
}

rf_fl_err_t rf_fl_log_boot(const rf_fl_dev_t *dev, const rf_fl_log_t *log, bool *rewritten)
{
    if (rewritten) *rewritten = false;
    uint8_t page[RF_FLASH_PAGE];
    bool settled;
    rf_fl_err_t e = log_settle(dev, log, page, &settled);
    if (settled && rewritten) *rewritten = true;
    if (e != RF_FL_OK) return e;
    const uint8_t *sec = dev->ptr(dev->ctx, log->off);
    if (!rf_fl_log_stale(sec, log)) return RF_FL_OK;
    uint32_t n = rf_fl_log_compact(sec, log, (const rf_fl_rec_t *)0, page);
    if (rewritten) *rewritten = true;
    return log_rewrite(dev, log, page, n ? RF_FLASH_PAGE : 0u);
}

/* ---- FAT block-0 journal ---- */
rf_jr_decision_t rf_fl_jrnl_decide(const uint8_t *jlog_sec, const uint8_t *jrnl, const uint8_t *vol,
                                   uint16_t *blk)
{
    rf_fl_rec_t r;
    if (blk) *blk = 0u;
    if (!rf_fl_log_newest(jlog_sec, &rf_fl_jlog, &r)) return RF_JR_NO_RECORD;
    const uint16_t b = (uint16_t)(r.target - RF_FL_TARGET_FAT0);   /* < RF_FL_JRNL_BLOCKS: a valid record */
    if (blk) *blk = b;
    if (rf_crc32(jrnl, RF_FLASH_SECTOR) != r.crc_data) return RF_JR_JOURNAL_BAD;
    if (bytes_eq(jrnl, vol + (uint32_t)b * RF_FLASH_SECTOR, RF_FLASH_SECTOR)) return RF_JR_APPLIED;
    return RF_JR_REPLAY;
}

rf_fl_err_t rf_fl_jrnl_boot(const rf_fl_dev_t *dev, uint8_t scratch[RF_FLASH_SECTOR],
                            rf_jr_decision_t *decision)
{
    const uint8_t *jl = dev->ptr(dev->ctx, RF_FLASH_JLOG_OFF);
    const uint8_t *jr = dev->ptr(dev->ctx, RF_FLASH_JRNL_OFF);
    const uint8_t *vol = dev->ptr(dev->ctx, RF_FLASH_FAT_OFF);
    uint16_t b;
    rf_jr_decision_t d = rf_fl_jrnl_decide(jl, jr, vol, &b);
    if (decision) *decision = d;
    if (d != RF_JR_REPLAY) return RF_FL_OK;
    const uint32_t off = RF_FLASH_FAT_OFF + (uint32_t)b * RF_FLASH_SECTOR;
    bytes_copy(scratch, jr, RF_FLASH_SECTOR);
    rf_fl_err_t e = rf_fl_dev_write(dev, off, scratch, RF_FLASH_SECTOR);
    if (e != RF_FL_OK) return e;
    return verify_rewrite(dev, off, scratch, RF_FLASH_SECTOR);
}

void rf_fl_jflush_begin(rf_fl_jflush_t *j, uint16_t blk, const uint8_t img[RF_FLASH_SECTOR])
{
    j->img = img;
    j->crc = rf_crc32(img, RF_FLASH_SECTOR);
    j->blk = blk;
    j->step = 0;
}

rf_fl_err_t rf_fl_jflush_step(const rf_fl_dev_t *dev, rf_fl_jflush_t *j, bool *done)
{
    rf_fl_err_t e = RF_FL_OK;
    if (j->blk >= RF_FL_JRNL_BLOCKS) {
        if (done) *done = false;
        return RF_FL_RANGE;
    }
    const uint32_t toff = RF_FLASH_FAT_OFF + (uint32_t)j->blk * RF_FLASH_SECTOR;
    switch (j->step) {
    case 0:
        /* Shortcut only when the target already holds the image AND no replay is armed: an earlier
         * flush abandoned after step 1 leaves {journal, record} deciding RF_JR_REPLAY, and skipping
         * here would let the next boot write that abandoned image over this one (review fix). */
        if (bytes_eq(dev->ptr(dev->ctx, toff), j->img, RF_FLASH_SECTOR) &&
            rf_fl_jrnl_decide(dev->ptr(dev->ctx, RF_FLASH_JLOG_OFF), dev->ptr(dev->ctx, RF_FLASH_JRNL_OFF),
                              dev->ptr(dev->ctx, RF_FLASH_FAT_OFF), (uint16_t *)0) != RF_JR_REPLAY) {
            j->step = 3;   /* the target already holds the image, nothing pending: nothing to write */
            break;
        }
        e = rf_fl_dev_write(dev, RF_FLASH_JRNL_OFF, j->img, RF_FLASH_SECTOR);
        if (e == RF_FL_OK) e = verify_rewrite(dev, RF_FLASH_JRNL_OFF, j->img, RF_FLASH_SECTOR);
        if (e == RF_FL_OK) j->step = 1;
        break;
    case 1:
        e = rf_fl_log_append(dev, &rf_fl_jlog, (uint16_t)(RF_FL_TARGET_FAT0 + j->blk), j->crc, (rf_fl_rec_t *)0);
        if (e == RF_FL_OK) j->step = 2;
        break;
    case 2:
        e = rf_fl_dev_write(dev, toff, j->img, RF_FLASH_SECTOR);
        if (e == RF_FL_OK) e = verify_rewrite(dev, toff, j->img, RF_FLASH_SECTOR);
        if (e == RF_FL_OK) j->step = 3;
        break;
    default:
        break;
    }
    if (done) *done = (j->step >= 3u);
    return e;
}

/* ---- tag slots ---- */
rf_slot_state_t rf_fl_slot_state(const uint8_t *slog_sec, uint16_t slot, const uint8_t *img)
{
    rf_fl_rec_t r;
    if (!rf_fl_log_last(slog_sec, &rf_fl_slog, slot, &r)) return RF_SLOT_UNKNOWN;
    return rf_crc32(img, RF_FLASH_SLOT_SIZE) == r.crc_data ? RF_SLOT_OK : RF_SLOT_TORN;
}

rf_fl_err_t rf_fl_slot_load(const rf_fl_dev_t *dev, uint16_t slot, uint8_t dst[RF_FLASH_SLOT_SIZE],
                            rf_slot_state_t *st)
{
    if (slot >= RF_FLASH_SLOT_COUNT) return RF_FL_RANGE;
    bytes_copy(dst, dev->ptr(dev->ctx, RF_FLASH_SLOTS_OFF + (uint32_t)slot * RF_FLASH_SLOT_SIZE),
               RF_FLASH_SLOT_SIZE);
    if (st) *st = rf_fl_slot_state(rf_fl_log_view(dev, &rf_fl_slog), slot, dst);
    return RF_FL_OK;
}

rf_fl_err_t rf_fl_slot_program(const rf_fl_dev_t *dev, uint16_t slot, const uint8_t src[RF_FLASH_SLOT_SIZE])
{
    if (slot >= RF_FLASH_SLOT_COUNT) return RF_FL_RANGE;
    uint32_t off = RF_FLASH_SLOTS_OFF + (uint32_t)slot * RF_FLASH_SLOT_SIZE;
    const uint32_t crc = rf_crc32(src, RF_FLASH_SLOT_SIZE);
    const bool same = bytes_eq(dev->ptr(dev->ctx, off), src, RF_FLASH_SLOT_SIZE);
    rf_fl_rec_t r;
    const bool named = rf_fl_log_last(rf_fl_log_view(dev, &rf_fl_slog), &rf_fl_slog, slot, &r) &&
                       r.crc_data == crc;
    rf_fl_err_t e = RF_FL_OK;
    if (!named) e = rf_fl_log_append(dev, &rf_fl_slog, slot, crc, (rf_fl_rec_t *)0);   /* intent first */
    if (e != RF_FL_OK || same) return e;
    e = rf_fl_dev_write(dev, off, src, RF_FLASH_SLOT_SIZE);
    if (e == RF_FL_OK) e = verify_rewrite(dev, off, src, RF_FLASH_SLOT_SIZE);
    return e;
}

/* ---- boot ---- */
rf_fl_err_t rf_fl_store_boot(const rf_fl_dev_t *dev, uint8_t scratch[RF_FLASH_SECTOR], rf_fl_boot_report_t *rep)
{
    rf_fl_boot_report_t r = { false, false, RF_JR_NO_RECORD, RF_FL_OK, RF_FL_OK, RF_FL_OK };
    /* independent steps (review fix): a failed log rewrite must not skip the journal replay */
    r.e_slog = rf_fl_log_boot(dev, &rf_fl_slog, &r.slog_rewritten);
    r.e_jlog = rf_fl_log_boot(dev, &rf_fl_jlog, &r.jlog_rewritten);
    r.e_jr = rf_fl_jrnl_boot(dev, scratch, &r.jr);
    if (rep) *rep = r;
    return r.e_slog != RF_FL_OK ? r.e_slog : r.e_jlog != RF_FL_OK ? r.e_jlog : r.e_jr;
}

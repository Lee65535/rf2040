// SPDX-License-Identifier: MIT
/* Host test of the pure flash logic (docs/m3-design.md §1.6, §4.1 rule 7, §4.3, §12.1 test_flash_logs;
 * src/store/rf_flash_log.[ch]) over the in-memory NOR model (nor_model.h):
 *  - record codec: round trip, every bit flip -> BAD, all-0xFF -> EMPTY, wrong log / target -> BAD;
 *  - append / scan against a reference model over 70 000 appends (seq wraps 2^16), full-sector
 *    rollover with carry-forward of every target's newest record;
 *  - stale-record rule: foreign data -> erased; torn tail -> rewritten keeping the valid records;
 *    clean / empty sectors are not touched;
 *  - journal replay decision table (all four rows) and the journalled block-0 flush with a power cut
 *    at every step (several byte positions and inside each erase): after the boot op the volume block
 *    is the old or the new image, never torn, and the new one whenever its record was complete;
 *  - slot commit log: OK / UNKNOWN / TORN, cuts in the slot write and in the record append, identical
 *    re-program writes nothing, range checks, rf_slot_addr_ok;
 *  - verify failures are reported at every read-back site (slot, append, rollover, stale rewrite,
 *    journal, target, boot replay) and the step is not advanced;
 *  - review fixes: a flush abandoned after its record, then a flush back to the target's content,
 *    must not leave a replay armed; the boot op applies the stale rule to both logs;
 *  - M3-S2 device contract: through a read-only device (writers NULL) every writer answers
 *    RF_FL_NOT_READY and writes nothing while the readers work; a write primitive failing with
 *    RF_FL_LOCKOUT (park timeout, rf_flash.c) does not advance a journal step and a retry completes it;
 *    a lockout in the slot write leaves the slot's previous image and state.
 * Pure: links src/store/rf_flash_log.c, rf_crc32.c (run.sh M3_PURE). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "nor_model.h"
#include "rf_crc32.h"
#include "rf_flash_log.h"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 60) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

static const uint8_t *sec_of(uint32_t off) { return nor.mem + off; }

static void fill_rand(uint8_t *p, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) p[i] = (uint8_t)nor_rand();
}

static void test_codec(void)
{
    rf_fl_rec_t r = { 0, 0x1234, 7, 0xDEADBEEFu, 0 }, d;
    rf_fl_rec_seal(&r, RF_FL_MAGIC_SLOG);
    uint8_t raw[16];
    rf_fl_rec_encode(&r, raw);
    CHECK(memcmp(raw, &r, 16) == 0, "encode == packed layout");
    CHECK(memcmp(raw, "RFC1", 4) == 0, "slot log magic RFC1");
    rf_fl_rec_decode(raw, &d);
    CHECK(memcmp(&d, &r, 16) == 0, "decode round trip");
    CHECK(r.crc_rec == rf_crc32(raw, 12), "crc_rec over [0, 12)");
    CHECK(rf_fl_rec_class(raw, &rf_fl_slog) == RF_FL_REC_VALID, "valid");
    CHECK(rf_fl_rec_class(raw, &rf_fl_jlog) == RF_FL_REC_BAD, "slot record in the journal log -> BAD");
    for (int i = 0; i < 16; i++)
        for (int b = 0; b < 8; b++) {
            uint8_t m[16];
            memcpy(m, raw, 16);
            m[i] ^= (uint8_t)(1u << b);
            CHECK(rf_fl_rec_class(m, &rf_fl_slog) == RF_FL_REC_BAD, "flip %d.%d", i, b);
        }
    memset(raw, 0xFF, 16);
    CHECK(rf_fl_rec_class(raw, &rf_fl_slog) == RF_FL_REC_EMPTY, "all FF -> EMPTY");
    raw[15] = 0xFE;
    CHECK(rf_fl_rec_class(raw, &rf_fl_slog) == RF_FL_REC_BAD, "almost FF -> BAD");
    rf_fl_rec_t t16 = { 0, 1, 16, 0, 0 };
    rf_fl_rec_seal(&t16, RF_FL_MAGIC_SLOG);
    rf_fl_rec_encode(&t16, raw);
    CHECK(rf_fl_rec_class(raw, &rf_fl_slog) == RF_FL_REC_BAD, "slot 16 out of range -> BAD");
    rf_fl_rec_t j = { 0, 1, RF_FL_TARGET_FAT0, 5, 0 };
    rf_fl_rec_seal(&j, RF_FL_MAGIC_JLOG);
    rf_fl_rec_encode(&j, raw);
    CHECK(rf_fl_rec_class(raw, &rf_fl_jlog) == RF_FL_REC_VALID && memcmp(raw, "RFJ1", 4) == 0, "journal record");
}

/* Append against a reference (newest crc per slot); rollover keeps every slot's newest record. */
static void test_append_rollover(void)
{
    nor_reset();
    uint32_t ref[RF_FLASH_SLOT_COUNT];
    int have[RF_FLASH_SLOT_COUNT];
    memset(have, 0, sizeof have);
    rf_fl_scan_t sc;
    rf_fl_log_scan(sec_of(RF_FLASH_SLOTLOG_OFF), &rf_fl_slog, &sc);
    CHECK(sc.n_used == 0 && sc.n_valid == 0 && sc.last_seq == 0, "empty log");
    CHECK(!rf_fl_log_last(sec_of(RF_FLASH_SLOTLOG_OFF), &rf_fl_slog, 0, NULL), "no record");

    uint16_t expect_seq = 1;
    uint32_t rollovers = 0, max_valid_after_roll = 0;
    for (uint32_t n = 0; n < 70000u; n++) {
        /* skewed targets: slot 3 hot, a few slots rarely, slot 15 written once early */
        uint32_t x = nor_rand();
        uint16_t t = (uint16_t)((x & 3u) ? 3u : ((x >> 8) % 15u));
        if (n == 5) t = 15;
        uint32_t crc = nor_rand();
        uint32_t er0 = nor.erases, pr0 = nor.programs;
        rf_fl_rec_t w;
        rf_fl_log_scan(sec_of(RF_FLASH_SLOTLOG_OFF), &rf_fl_slog, &sc);
        int full = sc.n_used == RF_FL_LOG_RECS;
        CHECK(rf_fl_log_append(&nor_dev, &rf_fl_slog, t, crc, &w) == RF_FL_OK, "append %u", n);
        CHECK(w.seq == expect_seq, "seq %u expected %u", w.seq, expect_seq);
        expect_seq = (uint16_t)(expect_seq + 1u);
        ref[t] = crc;
        have[t] = 1;
        if (full) {
            rollovers++;
            /* through the spare (review fix): R1 erase + page, R2 marker page, R3 erase + page, R4 erase */
            CHECK(nor.erases == er0 + 3 && nor.programs == pr0 + 3, "rollover = 3 erases + 3 page programs");
            CHECK(!rf_fl_log_spare_committed(sec_of(RF_FLASH_SLOTLOG_SPARE_OFF), &rf_fl_slog) &&
                  nor.mem[RF_FLASH_SLOTLOG_SPARE_OFF] == 0xFFu && nor.mem[RF_FLASH_SLOTLOG_SPARE_OFF + 256] == 0xFFu,
                  "spare erased after the rollover");
            rf_fl_log_scan(sec_of(RF_FLASH_SLOTLOG_OFF), &rf_fl_slog, &sc);
            uint32_t nh = 0;
            for (int s = 0; s < 16; s++) nh += (uint32_t)have[s];
            CHECK(sc.n_valid == nh && sc.n_used == nh && sc.n_bad == 0, "rollover keeps %u targets (got %u)",
                  nh, sc.n_valid);
            if (sc.n_valid > max_valid_after_roll) max_valid_after_roll = sc.n_valid;
            /* carried records in ascending target order, the new one last */
            rf_fl_rec_t last;
            rf_fl_rec_decode(sec_of(RF_FLASH_SLOTLOG_OFF) + (sc.n_used - 1u) * 16u, &last);
            CHECK(last.target == t && last.crc_data == crc, "new record last");
        } else {
            CHECK(nor.erases == er0 && nor.programs == pr0 + 1, "plain append = one page program");
        }
        rf_fl_rec_t r;
        CHECK(rf_fl_log_last(sec_of(RF_FLASH_SLOTLOG_OFF), &rf_fl_slog, t, &r) && r.crc_data == crc,
              "last(%u) after append %u", t, n);
        if ((n & 255u) == 0 || full) {
            for (uint16_t s = 0; s < 16; s++) {
                int f = rf_fl_log_last(sec_of(RF_FLASH_SLOTLOG_OFF), &rf_fl_slog, s, &r);
                CHECK(f == have[s] && (!f || r.crc_data == ref[s]), "slot %u ref at %u", s, n);
            }
        }
    }
    CHECK(rollovers > 250, "rollovers %u", rollovers);
    CHECK(max_valid_after_roll == 16, "all 16 slots carried: a full rollover page (got %u)", max_valid_after_roll);
    CHECK(rf_fl_log_append(&nor_dev, &rf_fl_slog, 16, 0, NULL) == RF_FL_RANGE, "slot 16 refused");
    CHECK(rf_fl_log_append(&nor_dev, &rf_fl_jlog, 0, 0, NULL) == RF_FL_RANGE, "journal log target 0 refused");

    /* all 16 targets present + rollover: page exactly full */
    nor_reset();
    for (uint32_t n = 0; n < 300; n++)
        CHECK(rf_fl_log_append(&nor_dev, &rf_fl_slog, (uint16_t)(n % 16u), n, NULL) == RF_FL_OK, "a16 %u", n);
    rf_fl_log_scan(sec_of(RF_FLASH_SLOTLOG_OFF), &rf_fl_slog, &sc);
    /* 256 appends fill, the 257th (n = 256, slot 0) rolls over: 15 carried + 1, then 43 more */
    CHECK(sc.n_valid == 16 + 43 && sc.n_bad == 0, "after 300: %u valid", sc.n_valid);
    for (uint16_t s = 0; s < 16; s++) {
        rf_fl_rec_t r;
        uint32_t newest = 299u - ((299u - s) % 16u);
        CHECK(rf_fl_log_last(sec_of(RF_FLASH_SLOTLOG_OFF), &rf_fl_slog, s, &r) && r.crc_data == newest,
              "slot %u newest %u", s, newest);
    }
}

static void test_stale_rule(void)
{
    bool rw;
    rf_fl_scan_t sc;
    /* empty and clean sectors: no write */
    nor_reset();
    CHECK(rf_fl_log_boot(&nor_dev, &rf_fl_slog, &rw) == RF_FL_OK && !rw && nor.ops == 0, "empty: untouched");
    for (uint16_t s = 0; s < 10; s++) rf_fl_log_append(&nor_dev, &rf_fl_slog, s, s, NULL);
    uint32_t ops0 = nor.ops;
    CHECK(rf_fl_log_boot(&nor_dev, &rf_fl_slog, &rw) == RF_FL_OK && !rw && nor.ops == ops0, "clean: untouched");

    /* foreign data (an S11 tag image: S11 keeps slots 3/4 at 0x1D3000 / 0x1D4000) -> plain erase */
    for (int k = 0; k < 2; k++) {
        const rf_fl_log_t *lg = k ? &rf_fl_jlog : &rf_fl_slog;
        nor_reset();
        fill_rand(nor.mem + lg->off, 540);   /* an NTAG215 dump, rest 0xFF */
        CHECK(rf_fl_log_stale(sec_of(lg->off), lg), "foreign data is stale");
        rf_fl_log_scan(sec_of(lg->off), lg, &sc);
        CHECK(sc.n_valid == 0 && sc.n_bad > 30, "foreign data: no valid record");
        CHECK(rf_fl_log_boot(&nor_dev, lg, &rw) == RF_FL_OK && rw, "foreign: rewritten");
        int ff = 1;
        for (uint32_t i = 0; i < RF_FLASH_SECTOR; i++) if (nor.mem[lg->off + i] != 0xFF) ff = 0;
        CHECK(ff && nor.erases == 1 && nor.programs == 0, "foreign: plain erase");
        CHECK(rf_fl_log_boot(&nor_dev, lg, &rw) == RF_FL_OK && !rw, "foreign: once");
    }

    /* a single foreign record in the middle of FF (an S11 image with FF runs) is stale too */
    nor_reset();
    fill_rand(nor.mem + RF_FLASH_SLOTLOG_OFF + 16 * 100, 16);
    CHECK(rf_fl_log_stale(sec_of(RF_FLASH_SLOTLOG_OFF), &rf_fl_slog), "one bad record");

    /* torn tail after valid records: rewritten keeping every valid newest record */
    for (int32_t cb = 1; cb < 16; cb += 3) {
        nor_reset();
        for (uint32_t n = 0; n < 40; n++) rf_fl_log_append(&nor_dev, &rf_fl_slog, (uint16_t)(n % 5u), 1000u + n, NULL);
        nor.cut_op = nor.ops + 1;
        nor.cut_bytes = (int32_t)((40u % 16u) * 16u) + cb;   /* inside record 40 of its page */
        CHECK(rf_fl_log_append(&nor_dev, &rf_fl_slog, 7, 77, NULL) == RF_FL_LOCKOUT, "torn append");
        nor_reboot();
        CHECK(rf_fl_log_stale(sec_of(RF_FLASH_SLOTLOG_OFF), &rf_fl_slog), "torn tail is stale (cb %d)", cb);
        CHECK(rf_fl_log_boot(&nor_dev, &rf_fl_slog, &rw) == RF_FL_OK && rw, "torn tail rewritten");
        rf_fl_log_scan(sec_of(RF_FLASH_SLOTLOG_OFF), &rf_fl_slog, &sc);
        CHECK(sc.n_valid == 5 && sc.n_bad == 0 && sc.n_used == 5, "5 newest kept (got %u)", sc.n_valid);
        for (uint16_t s = 0; s < 5; s++) {
            rf_fl_rec_t r;
            CHECK(rf_fl_log_last(sec_of(RF_FLASH_SLOTLOG_OFF), &rf_fl_slog, s, &r) && r.crc_data == 1035u + s,
                  "slot %u kept", s);
        }
        CHECK(!rf_fl_log_last(sec_of(RF_FLASH_SLOTLOG_OFF), &rf_fl_slog, 7, NULL), "torn record gone");
        /* seq continues after the rewrite */
        rf_fl_rec_t w;
        CHECK(rf_fl_log_append(&nor_dev, &rf_fl_slog, 7, 78, &w) == RF_FL_OK && w.seq == 41, "seq continues %u", w.seq);
    }

    /* a torn append that never boots: the next append goes after it, scans skip it */
    nor_reset();
    rf_fl_log_append(&nor_dev, &rf_fl_slog, 1, 11, NULL);
    nor.cut_op = nor.ops + 1;
    nor.cut_bytes = 16 + 5;
    rf_fl_log_append(&nor_dev, &rf_fl_slog, 1, 12, NULL);
    nor_reboot();
    CHECK(rf_fl_log_append(&nor_dev, &rf_fl_slog, 1, 13, NULL) == RF_FL_OK, "append after torn");
    rf_fl_log_scan(sec_of(RF_FLASH_SLOTLOG_OFF), &rf_fl_slog, &sc);
    CHECK(sc.n_used == 3 && sc.n_valid == 2 && sc.n_bad == 1, "skips the torn record");
    rf_fl_rec_t r;
    CHECK(rf_fl_log_last(sec_of(RF_FLASH_SLOTLOG_OFF), &rf_fl_slog, 1, &r) && r.crc_data == 13, "newest after torn");

    /* cut inside the boot rewrite itself: next boot still converges, never invents records. The slot log
     * rewrites through its spare (review fix), so a cut in R1 (2.5 of the 4 carried records programmed
     * into the spare) or in R3 (the same in the log, the spare committed) loses none of them; the
     * journal log (no spare) still loses the records past the cut. */
    for (int k = 0; k < 3; k++) {
        const rf_fl_log_t *lg = k == 2 ? &rf_fl_jlog : &rf_fl_slog;
        const uint16_t t0 = lg->tgt_min;
        nor_reset();
        for (uint32_t n = 0; n < 20; n++) rf_fl_log_append(&nor_dev, lg, (uint16_t)(t0 + n % 4u), 500u + n, NULL);
        fill_rand(nor.mem + lg->off + 16 * 20, 16);
        nor.cut_op = nor.ops + (k == 1 ? 3u : 1u);    /* slog: R1 or R3; jlog: its one rewrite */
        nor.cut_bytes = k == 2 ? 8 : 40;
        CHECK(rf_fl_log_boot(&nor_dev, lg, &rw) == RF_FL_LOCKOUT, "boot rewrite cut");
        nor_reboot();
        CHECK(rf_fl_log_boot(&nor_dev, lg, &rw) == RF_FL_OK && rw, "second boot rewrites / settles");
        rf_fl_log_scan(sec_of(lg->off), lg, &sc);
        CHECK(sc.n_valid == (k == 2 ? 0u : 4u) && sc.n_bad == 0, "k %d: carried records survive (got %u)", k,
              sc.n_valid);
        for (uint16_t s = 0; s < 4 && k < 2; s++) {
            int f = rf_fl_log_last(sec_of(lg->off), lg, s, &r);
            CHECK(f && r.crc_data == 516u + s, "k %d: slot %u after cut rewrite", k, s);
        }
    }
}

/* ---- journal ---- */
static uint8_t img_old[RF_FLASH_SECTOR], img_new[RF_FLASH_SECTOR], scratch[RF_FLASH_SECTOR];

static void test_jrnl_table(void)
{
    static uint8_t jl[RF_FLASH_SECTOR], jr[RF_FLASH_SECTOR], tg[RF_FLASH_SECTOR];
    fill_rand(img_old, sizeof img_old);
    fill_rand(img_new, sizeof img_new);
    memset(jl, 0xFF, sizeof jl);
    memcpy(jr, img_new, sizeof jr);
    memcpy(tg, img_old, sizeof tg);
    CHECK(rf_fl_jrnl_decide(jl, jr, tg, NULL) == RF_JR_NO_RECORD, "row 1: no record");
    rf_fl_rec_t r = { 0, 1, RF_FL_TARGET_FAT0, rf_crc32(img_old, RF_FLASH_SECTOR), 0 };
    rf_fl_rec_seal(&r, RF_FL_MAGIC_JLOG);
    rf_fl_rec_encode(&r, jl);
    CHECK(rf_fl_jrnl_decide(jl, jr, tg, NULL) == RF_JR_JOURNAL_BAD, "row 2: journal does not match the record");
    r.seq = 2; r.crc_data = rf_crc32(img_new, RF_FLASH_SECTOR);
    rf_fl_rec_seal(&r, RF_FL_MAGIC_JLOG);
    rf_fl_rec_encode(&r, jl + 16);
    CHECK(rf_fl_jrnl_decide(jl, jr, tg, NULL) == RF_JR_REPLAY, "row 4: replay");
    memcpy(tg, img_new, sizeof tg);
    CHECK(rf_fl_jrnl_decide(jl, jr, tg, NULL) == RF_JR_APPLIED, "row 3: applied");
    tg[4095] ^= 1;
    CHECK(rf_fl_jrnl_decide(jl, jr, tg, NULL) == RF_JR_REPLAY, "row 4: one byte off -> replay");
    /* only the LAST record counts: an older record matching the journal does not replay */
    rf_fl_rec_t r3 = { 0, 3, RF_FL_TARGET_FAT0, 0x12345678u, 0 };
    rf_fl_rec_seal(&r3, RF_FL_MAGIC_JLOG);
    rf_fl_rec_encode(&r3, jl + 32);
    CHECK(rf_fl_jrnl_decide(jl, jr, tg, NULL) == RF_JR_JOURNAL_BAD, "last record only");
    /* a slot-log record in the journal log is ignored */
    rf_fl_rec_t s = { 0, 4, RF_FL_TARGET_FAT0, rf_crc32(img_new, RF_FLASH_SECTOR), 0 };
    rf_fl_rec_seal(&s, RF_FL_MAGIC_SLOG);
    rf_fl_rec_encode(&s, jl + 48);
    CHECK(rf_fl_jrnl_decide(jl, jr, tg, NULL) == RF_JR_JOURNAL_BAD, "foreign-magic record ignored");
}

static int run_flush(const uint8_t *img)
{
    rf_fl_jflush_t j;
    bool done = false;
    rf_fl_jflush_begin(&j, 0u, img);
    for (int k = 0; k < 8 && !done; k++)
        if (rf_fl_jflush_step(&nor_dev, &j, &done) != RF_FL_OK) return 0;
    return done;
}

static void seed_volume(int prev_flushes)
{
    nor_reset();
    memcpy(nor.mem + RF_FLASH_FAT_OFF, img_old, RF_FLASH_SECTOR);   /* as formatted by UF2 / earlier */
    for (int i = 0; i < prev_flushes; i++) {
        uint8_t tmp[RF_FLASH_SECTOR];
        memcpy(tmp, img_old, sizeof tmp);
        tmp[i] ^= 0x5A;
        CHECK(run_flush(tmp), "seed flush");
        CHECK(run_flush(img_old), "seed flush back");
    }
}

static void test_jflush_cuts(void)
{
    /* plain flush */
    seed_volume(0);
    uint32_t ops0 = nor.ops;
    CHECK(run_flush(img_new), "flush");
    CHECK(nor.ops == ops0 + 3, "3 flash ops (journal, record, target): %u", nor.ops - ops0);
    CHECK(memcmp(nor.mem + RF_FLASH_FAT_OFF, img_new, RF_FLASH_SECTOR) == 0, "target = new");
    ops0 = nor.ops;
    CHECK(run_flush(img_new) && nor.ops == ops0, "identical flush writes nothing");
    rf_fl_boot_report_t rep;
    CHECK(rf_fl_store_boot(&nor_dev, scratch, &rep) == RF_FL_OK && rep.jr == RF_JR_APPLIED &&
          !rep.jlog_rewritten && !rep.slog_rewritten, "boot after a clean flush: applied");

    /* cut at every step, several byte positions and inside every erase */
    static const int32_t cbs[] = { 0, 1, 15, 16, 17, 255, 256, 257, 1000, 4095, 4096 };
    static const int32_t ecbs[] = { 0, 1, 2048, 4095 };
    uint32_t cases = 0, replays = 0;
    for (int prev = 0; prev < 2; prev++) {
        for (uint32_t step = 1; step <= 3; step++) {
            for (int mode = 0; mode < 2; mode++) {
                int n = mode ? 4 : 11;
                for (int k = 0; k < n; k++) {
                    if (step == 2 && mode) continue;   /* the record step does not erase (no rollover here) */
                    seed_volume(prev);
                    nor.cut_op = nor.ops + step;
                    if (mode) nor.cut_erase_bytes = ecbs[k]; else nor.cut_bytes = cbs[k];
                    rf_fl_jflush_t j;
                    bool done = false;
                    rf_fl_jflush_begin(&j, 0u, img_new);
                    rf_fl_err_t e = RF_FL_OK;
                    for (int s = 0; s < 3 && e == RF_FL_OK; s++) e = rf_fl_jflush_step(&nor_dev, &j, &done);
                    CHECK(e == RF_FL_LOCKOUT && !done, "cut flush step %u", step);
                    /* did the record for the new image make it? */
                    rf_fl_rec_t r;
                    int rec_new = rf_fl_log_last(sec_of(RF_FLASH_JLOG_OFF), &rf_fl_jlog, RF_FL_TARGET_FAT0, &r) &&
                                  r.crc_data == rf_crc32(img_new, RF_FLASH_SECTOR);
                    nor_reboot();
                    CHECK(rf_fl_store_boot(&nor_dev, scratch, &rep) == RF_FL_OK, "boot after cut");
                    const uint8_t *tg = nor.mem + RF_FLASH_FAT_OFF;
                    int is_old = memcmp(tg, img_old, RF_FLASH_SECTOR) == 0;
                    int is_new = memcmp(tg, img_new, RF_FLASH_SECTOR) == 0;
                    CHECK(is_old || is_new, "prev %d step %u mode %d k %d: volume block torn", prev, step, mode, k);
                    if (step == 3) {
                        int complete = !mode && cbs[k] >= (int32_t)RF_FLASH_SECTOR;
                        CHECK(is_new && rep.jr == (complete ? RF_JR_APPLIED : RF_JR_REPLAY),
                              "cut in the target write -> replay (k %d mode %d jr %d)", k, mode, rep.jr);
                    }
                    if (step == 1) CHECK(is_old && rep.jr != RF_JR_REPLAY, "cut in the journal write -> old");
                    if (rec_new) CHECK(is_new, "record complete -> new image");
                    if (!rec_new) CHECK(is_old, "no record -> old image");
                    if (rep.jr == RF_JR_REPLAY) replays++;
                    /* boot is idempotent, and a later flush works */
                    uint32_t o = nor.ops;
                    CHECK(rf_fl_store_boot(&nor_dev, scratch, &rep) == RF_FL_OK && nor.ops == o &&
                          rep.jr != RF_JR_REPLAY, "second boot: nothing to do");
                    CHECK(run_flush(img_new) && memcmp(tg, img_new, RF_FLASH_SECTOR) == 0, "flush after reboot");
                    cases++;
                }
            }
        }
    }
    CHECK(cases == 2 * (11 + 4 + 11 + 11 + 4), "cases %u", cases);
    CHECK(replays > 0, "some cuts replayed");

    /* rollover of the journal log during a flush: 300 flushes, every record valid at the end */
    seed_volume(0);
    for (int i = 0; i < 300; i++) {
        img_new[0] = (uint8_t)i;
        img_new[1] = (uint8_t)(i >> 8);
        CHECK(run_flush(img_new), "flush %d", i);
    }
    rf_fl_scan_t sc;
    rf_fl_log_scan(sec_of(RF_FLASH_JLOG_OFF), &rf_fl_jlog, &sc);
    CHECK(sc.n_valid == 300 - 256 && sc.n_bad == 0, "journal log after rollover: %u", sc.n_valid);
    CHECK(rf_fl_store_boot(&nor_dev, scratch, &rep) == RF_FL_OK && rep.jr == RF_JR_APPLIED, "applied");
    /* replay reads the journal through scratch (write_sector refuses a flash pointer) */
    nor.mem[RF_FLASH_FAT_OFF + 7] ^= 0xFF;
    CHECK(rf_fl_store_boot(&nor_dev, scratch, &rep) == RF_FL_OK && rep.jr == RF_JR_REPLAY &&
          memcmp(nor.mem + RF_FLASH_FAT_OFF, img_new, RF_FLASH_SECTOR) == 0, "damaged target replayed");
}

/* Review fix 1: a flush abandoned after its record (step 2 locked out, §4.1 gives up after the
 * retries) leaves a replay armed; a later flush of the content the target still holds must re-arm
 * the journal instead of taking the "nothing to write" shortcut, or the next boot replays the
 * abandoned image over it. */
static void test_jflush_abandoned(void)
{
    static uint8_t a[RF_FLASH_SECTOR], b[RF_FLASH_SECTOR];
    fill_rand(a, sizeof a);
    fill_rand(b, sizeof b);
    for (int prev = 0; prev < 2; prev++) {
        for (uint32_t abandon_at = 1; abandon_at <= 2; abandon_at++) {   /* the step that locks out */
            nor_reset();
            memcpy(nor.mem + RF_FLASH_FAT_OFF, a, RF_FLASH_SECTOR);
            if (prev) { CHECK(run_flush(b), "prev flush b"); CHECK(run_flush(a), "prev flush back to a"); }
            rf_fl_jflush_t j;
            bool done = false;
            rf_fl_jflush_begin(&j, 0u, b);
            for (uint32_t s = 0; s < abandon_at; s++)
                CHECK(rf_fl_jflush_step(&nor_dev, &j, &done) == RF_FL_OK, "step %u", s);
            nor.dead = 1;   /* lockout: core1 did not ack, nothing written; the caller gives up */
            CHECK(rf_fl_jflush_step(&nor_dev, &j, &done) == RF_FL_LOCKOUT && !done && j.step == abandon_at,
                  "abandoned at step %u, not advanced", abandon_at);
            nor.dead = 0;
            rf_jr_decision_t armed = rf_fl_jrnl_decide(sec_of(RF_FLASH_JLOG_OFF), sec_of(RF_FLASH_JRNL_OFF),
                                                       sec_of(RF_FLASH_FAT_OFF), NULL);
            CHECK(armed == (abandon_at == 2 ? RF_JR_REPLAY : (prev ? RF_JR_JOURNAL_BAD : RF_JR_NO_RECORD)),
                  "prev %d abandon %u: decision %d", prev, abandon_at, armed);
            /* the host flushes block 0 back to what the target still holds */
            uint32_t o = nor.ops;
            CHECK(run_flush(a), "revert flush");
            if (armed == RF_JR_REPLAY)
                CHECK(nor.ops == o + 3, "replay armed: full flush re-arms the journal (%u ops)", nor.ops - o);
            else
                CHECK(nor.ops == o, "nothing armed: shortcut, no write (%u ops)", nor.ops - o);
            rf_fl_boot_report_t rep;
            CHECK(rf_fl_store_boot(&nor_dev, scratch, &rep) == RF_FL_OK && rep.jr != RF_JR_REPLAY,
                  "prev %d abandon %u: boot replays nothing (jr %d)", prev, abandon_at, rep.jr);
            CHECK(memcmp(nor.mem + RF_FLASH_FAT_OFF, a, RF_FLASH_SECTOR) == 0,
                  "prev %d abandon %u: the host's latest block 0 survives the boot", prev, abandon_at);
        }
    }
    /* a retried step 2 (the header's "the caller may retry it") completes the flush */
    nor_reset();
    memcpy(nor.mem + RF_FLASH_FAT_OFF, a, RF_FLASH_SECTOR);
    rf_fl_jflush_t j;
    bool done = false;
    rf_fl_jflush_begin(&j, 0u, b);
    rf_fl_jflush_step(&nor_dev, &j, &done);
    rf_fl_jflush_step(&nor_dev, &j, &done);
    nor.dead = 1;
    CHECK(rf_fl_jflush_step(&nor_dev, &j, &done) == RF_FL_LOCKOUT && !done, "lockout");
    nor.dead = 0;
    CHECK(rf_fl_jflush_step(&nor_dev, &j, &done) == RF_FL_OK && done &&
          memcmp(nor.mem + RF_FLASH_FAT_OFF, b, RF_FLASH_SECTOR) == 0, "retry completes");
}

/* Review fix 2: the RF_OP_STORE_BOOT body applies the §1.6 stale-record rule to BOTH logs before the
 * journal decision. */
static void test_store_boot_wiring(void)
{
    rf_fl_boot_report_t rep;
    for (int which = 1; which <= 3; which++) {   /* bit 0: slot log foreign, bit 1: journal log foreign */
        nor_reset();
        if (which & 1) fill_rand(nor.mem + RF_FLASH_SLOTLOG_OFF, 540);   /* S11 slot-4 image */
        if (which & 2) fill_rand(nor.mem + RF_FLASH_JLOG_OFF, 540);      /* S11 slot-3 image */
        CHECK(rf_fl_store_boot(&nor_dev, scratch, &rep) == RF_FL_OK, "boot %d", which);
        CHECK(rep.slog_rewritten == ((which & 1) != 0) && rep.jlog_rewritten == ((which & 2) != 0),
              "which %d: rewritten slog %d jlog %d", which, rep.slog_rewritten, rep.jlog_rewritten);
        int ff = 1;
        for (uint32_t i = 0; i < RF_FLASH_SECTOR; i++)
            if (nor.mem[RF_FLASH_SLOTLOG_OFF + i] != 0xFF || nor.mem[RF_FLASH_JLOG_OFF + i] != 0xFF) ff = 0;
        CHECK(ff && rep.jr == RF_JR_NO_RECORD, "which %d: both log sectors clean", which);
    }
    /* torn journal record: the boot rewrite drops it, the decision uses the last valid record */
    static uint8_t a[RF_FLASH_SECTOR], b[RF_FLASH_SECTOR];
    fill_rand(a, sizeof a);
    fill_rand(b, sizeof b);
    nor_reset();
    CHECK(run_flush(a), "flush a");
    rf_fl_jflush_t j;
    bool done = false;
    rf_fl_jflush_begin(&j, 0u, b);
    CHECK(rf_fl_jflush_step(&nor_dev, &j, &done) == RF_FL_OK, "journal b");
    nor.cut_op = nor.ops + 1;
    nor.cut_bytes = 16 + 9;   /* record 1 of the page, 9 of its 16 bytes */
    CHECK(rf_fl_jflush_step(&nor_dev, &j, &done) == RF_FL_LOCKOUT, "torn record");
    nor_reboot();
    CHECK(rf_fl_log_stale(sec_of(RF_FLASH_JLOG_OFF), &rf_fl_jlog), "torn record is stale");
    CHECK(rf_fl_store_boot(&nor_dev, scratch, &rep) == RF_FL_OK && rep.jlog_rewritten && !rep.slog_rewritten &&
          rep.jr == RF_JR_JOURNAL_BAD, "torn journal record: rewritten, no replay (jr %d)", rep.jr);
    rf_fl_scan_t sc;
    rf_fl_log_scan(sec_of(RF_FLASH_JLOG_OFF), &rf_fl_jlog, &sc);
    CHECK(sc.n_valid == 1 && sc.n_bad == 0 && sc.n_used == 1, "journal log: the record of a kept");
    CHECK(memcmp(nor.mem + RF_FLASH_FAT_OFF, a, RF_FLASH_SECTOR) == 0, "target keeps a");
}

/* Review fix 3: every read-back site reports RF_FL_VERIFY (stuck bit: a byte whose bit 0 must be 0
 * stays 1) and the operation is not reported complete. */
static void test_verify_sites(void)
{
    static uint8_t img[RF_FLASH_SECTOR];
    bool rw, done;
    rf_fl_jflush_t j;
    fill_rand(img, sizeof img);
    img[0x10] = 0x00;

    /* log rollover: the first byte of the rewritten page is a magic byte ('R' = 0x52, bit 0 clear) */
    nor_reset();
    for (uint32_t n = 0; n < RF_FL_LOG_RECS; n++) rf_fl_log_append(&nor_dev, &rf_fl_slog, (uint16_t)(n % 3u), n, NULL);
    nor.stuck_off = (int32_t)RF_FLASH_SLOTLOG_OFF;
    CHECK(rf_fl_log_append(&nor_dev, &rf_fl_slog, 1, 9, NULL) == RF_FL_VERIFY, "rollover verify failure");
    /* the spare's page (R1) and its roll marker (R2; first byte 'R', bit 0 clear) are verified too: a
     * marker that does not read back must not leave the append reporting success without its record */
    for (int k = 0; k < 2; k++) {
        nor_reset();
        for (uint32_t n = 0; n < RF_FL_LOG_RECS; n++) rf_fl_log_append(&nor_dev, &rf_fl_slog, (uint16_t)(n % 3u), n, NULL);
        nor.stuck_off = (int32_t)(RF_FLASH_SLOTLOG_SPARE_OFF + (k ? RF_FLASH_PAGE : 0u));
        CHECK(rf_fl_log_append(&nor_dev, &rf_fl_slog, 1, 9, NULL) == RF_FL_VERIFY, "spare %s verify failure",
              k ? "marker (R2)" : "page (R1)");
        nor.stuck_off = -1;
        rf_fl_rec_t r;
        CHECK(rf_fl_log_last(rf_fl_log_view(&nor_dev, &rf_fl_slog), &rf_fl_slog, 0, &r) && r.crc_data == 255u,
              "the old log still reads after a failed spare write");
    }

    /* stale-rule rewrite of a torn tail */
    nor_reset();
    for (uint32_t n = 0; n < 5; n++) rf_fl_log_append(&nor_dev, &rf_fl_slog, (uint16_t)n, n, NULL);
    fill_rand(nor.mem + RF_FLASH_SLOTLOG_OFF + 5 * 16, 16);
    nor.stuck_off = (int32_t)RF_FLASH_SLOTLOG_OFF;
    CHECK(rf_fl_log_boot(&nor_dev, &rf_fl_slog, &rw) == RF_FL_VERIFY, "stale rewrite verify failure");
    /* the failed rewrite left a BAD first record: the boot op tries again and reports the failure */
    rf_fl_boot_report_t rep;
    CHECK(rf_fl_store_boot(&nor_dev, scratch, &rep) == RF_FL_VERIFY && rep.slog_rewritten,
          "boot op reports the stale-rewrite failure");

    /* journal write (flush step 0) */
    nor_reset();
    nor.stuck_off = (int32_t)(RF_FLASH_JRNL_OFF + 0x10);
    rf_fl_jflush_begin(&j, 0u, img);
    done = true;
    CHECK(rf_fl_jflush_step(&nor_dev, &j, &done) == RF_FL_VERIFY && j.step == 0 && !done, "step 0 verify failure");

    /* target write (flush step 2); a retry after the fault clears completes it */
    nor_reset();
    nor.stuck_off = (int32_t)(RF_FLASH_FAT_OFF + 0x10);
    rf_fl_jflush_begin(&j, 0u, img);
    CHECK(rf_fl_jflush_step(&nor_dev, &j, &done) == RF_FL_OK, "step 0");
    CHECK(rf_fl_jflush_step(&nor_dev, &j, &done) == RF_FL_OK, "step 1");
    done = true;
    CHECK(rf_fl_jflush_step(&nor_dev, &j, &done) == RF_FL_VERIFY && j.step == 2 && !done, "step 2 verify failure");
    nor.stuck_off = -1;
    CHECK(rf_fl_jflush_step(&nor_dev, &j, &done) == RF_FL_OK && done, "step 2 retried");

    /* boot replay */
    nor.mem[RF_FLASH_FAT_OFF + 7] ^= 0xFF;   /* damaged target: replay armed */
    nor.stuck_off = (int32_t)(RF_FLASH_FAT_OFF + 0x10);
    CHECK(rf_fl_store_boot(&nor_dev, scratch, &rep) == RF_FL_VERIFY && rep.jr == RF_JR_REPLAY,
          "replay verify failure (jr %d)", rep.jr);
    nor.stuck_off = -1;
    CHECK(rf_fl_store_boot(&nor_dev, scratch, &rep) == RF_FL_OK && rep.jr == RF_JR_REPLAY &&
          memcmp(nor.mem + RF_FLASH_FAT_OFF, img, RF_FLASH_SECTOR) == 0, "replay retried at the next boot");
}

/* ---- slots ---- */
static void test_slots(void)
{
    static uint8_t a[RF_FLASH_SLOT_SIZE], b[RF_FLASH_SLOT_SIZE], dst[RF_FLASH_SLOT_SIZE];
    rf_slot_state_t st;
    nor_reset();
    CHECK(rf_slot_addr_ok(0x0000) && rf_slot_addr_ok(0x3000) && rf_slot_addr_ok(0xF000), "addr ok");
    CHECK(!rf_slot_addr_ok(0x0001) && !rf_slot_addr_ok(0x0800) && !rf_slot_addr_ok(0xF001), "addr bad");
    CHECK(rf_fl_slot_load(&nor_dev, 16, dst, &st) == RF_FL_RANGE, "load range");
    CHECK(rf_fl_slot_program(&nor_dev, 16, a) == RF_FL_RANGE, "program range");

    /* raw image written by other firmware: UNKNOWN */
    fill_rand(nor.mem + RF_FLASH_SLOTS_OFF + 2 * RF_FLASH_SLOT_SIZE, RF_FLASH_SLOT_SIZE);
    CHECK(rf_fl_slot_load(&nor_dev, 2, dst, &st) == RF_FL_OK && st == RF_SLOT_UNKNOWN &&
          memcmp(dst, nor.mem + RF_FLASH_SLOTS_OFF + 2 * RF_FLASH_SLOT_SIZE, RF_FLASH_SLOT_SIZE) == 0, "unknown");
    CHECK(rf_fl_slot_load(&nor_dev, 5, dst, &st) == RF_FL_OK && st == RF_SLOT_UNKNOWN, "blank slot unknown");

    fill_rand(a, sizeof a);
    fill_rand(b, sizeof b);
    uint32_t ops0 = nor.ops;
    CHECK(rf_fl_slot_program(&nor_dev, 2, a) == RF_FL_OK && nor.ops == ops0 + 2, "program = sector + record");
    CHECK(rf_fl_slot_load(&nor_dev, 2, dst, &st) == RF_FL_OK && st == RF_SLOT_OK && memcmp(dst, a, sizeof a) == 0, "ok");
    ops0 = nor.ops;
    CHECK(rf_fl_slot_program(&nor_dev, 2, a) == RF_FL_OK && nor.ops == ops0, "identical program: no write");
    /* slot data equal but no record (written by other firmware): only the record is appended */
    memcpy(nor.mem + RF_FLASH_SLOTS_OFF + 9 * RF_FLASH_SLOT_SIZE, b, sizeof b);
    ops0 = nor.ops;
    CHECK(rf_fl_slot_program(&nor_dev, 9, b) == RF_FL_OK && nor.ops == ops0 + 1, "record only");
    CHECK(rf_fl_slot_load(&nor_dev, 9, dst, &st) == RF_FL_OK && st == RF_SLOT_OK, "9 ok");

    /* damaged after commit: TORN */
    nor.mem[RF_FLASH_SLOTS_OFF + 2 * RF_FLASH_SLOT_SIZE + 4000] &= 0x0F;
    CHECK(rf_fl_slot_load(&nor_dev, 2, dst, &st) == RF_FL_OK && st == RF_SLOT_TORN, "torn by damage");
    CHECK(rf_fl_slot_program(&nor_dev, 2, a) == RF_FL_OK, "re-program repairs");
    CHECK(rf_fl_slot_load(&nor_dev, 2, dst, &st) == RF_FL_OK && st == RF_SLOT_OK, "repaired");

    /* cuts (intent record first, review fix): op 1 = the record append, op 2 = the slot write (erase or
     * program). prev 0: a blank never-committed slot; prev 1: committed image a; prev 2: a raw image a
     * written by other firmware (no record). Invariant after the reboot:
     * record b complete -> OK with b, or TORN with anything else; no record b -> the old data untouched,
     * OK (prev 1) or UNKNOWN (prev 0 / 2). Never UNKNOWN or OK with data other than the old / new image
     * (the pre-fix order, slot first, left a cut first write UNKNOWN with a half-programmed image). */
    static const int32_t cbs[] = { 0, 1, 256, 2048, 4095, 4096 };
    static uint8_t old[RF_FLASH_SLOT_SIZE];
    for (int prev = 0; prev < 3; prev++) {
        for (int where = 0; where < 3; where++) {
            for (int k = 0; k < 6; k++) {
                nor_reset();
                if (prev == 1) CHECK(rf_fl_slot_program(&nor_dev, 4, a) == RF_FL_OK, "prev");
                if (prev == 2) memcpy(nor.mem + RF_FLASH_SLOTS_OFF + 4 * RF_FLASH_SLOT_SIZE, a, sizeof a);
                memcpy(old, nor.mem + RF_FLASH_SLOTS_OFF + 4 * RF_FLASH_SLOT_SIZE, sizeof old);
                nor.cut_op = nor.ops + (where == 2 ? 1u : 2u);
                if (where == 0) nor.cut_erase_bytes = cbs[k];
                else if (where == 1) nor.cut_bytes = cbs[k];
                else nor.cut_bytes = cbs[k] > 16 ? 16 + (cbs[k] % 7) : cbs[k];   /* record is the page's first */
                CHECK(rf_fl_slot_program(&nor_dev, 4, b) == RF_FL_LOCKOUT, "cut program");
                nor_reboot();
                rf_fl_boot_report_t rep;
                CHECK(rf_fl_store_boot(&nor_dev, scratch, &rep) == RF_FL_OK, "boot");
                CHECK(rf_fl_slot_load(&nor_dev, 4, dst, &st) == RF_FL_OK, "load");
                int is_old = memcmp(dst, old, sizeof old) == 0, is_b = memcmp(dst, b, sizeof b) == 0;
                rf_fl_rec_t r;
                int rec_b = rf_fl_log_last(sec_of(RF_FLASH_SLOTLOG_OFF), &rf_fl_slog, 4, &r) &&
                            r.crc_data == rf_crc32(b, sizeof b);
                if (rec_b) CHECK((st == RF_SLOT_OK && is_b) || (st == RF_SLOT_TORN && !is_b),
                                 "prev %d where %d k %d: record b -> OK b or TORN (st %d)", prev, where, k, st);
                else CHECK(is_old && st == (prev == 1 ? RF_SLOT_OK : RF_SLOT_UNKNOWN),
                           "prev %d where %d k %d: no record b -> old data untouched (st %d, old %d)", prev, where,
                           k, st, is_old);
                if (where == 0) CHECK(rec_b && st == RF_SLOT_TORN, "cut in the slot erase: TORN");
                if (where == 2 && cbs[k] < 16) CHECK(!rec_b, "cut in the record: no record b");
                CHECK(st != RF_SLOT_UNKNOWN || is_old, "prev %d where %d k %d: UNKNOWN only with the old data",
                      prev, where, k);
                CHECK(rf_fl_slot_program(&nor_dev, 4, b) == RF_FL_OK, "re-program after reboot");
                CHECK(rf_fl_slot_load(&nor_dev, 4, dst, &st) == RF_FL_OK && st == RF_SLOT_OK, "then OK");
            }
        }
    }

    /* 600 programs over all slots: rollovers keep every slot OK */
    nor_reset();
    for (uint32_t n = 0; n < 600; n++) {
        uint16_t s = (uint16_t)(nor_rand() % 16u);
        a[0] = (uint8_t)n; a[1] = (uint8_t)(n >> 8);
        CHECK(rf_fl_slot_program(&nor_dev, s, a) == RF_FL_OK, "p %u", n);
    }
    int all_ok = 1, programmed = 0;
    for (uint16_t s = 0; s < 16; s++) {
        CHECK(rf_fl_slot_load(&nor_dev, s, dst, &st) == RF_FL_OK, "load %u", s);
        int blank = 1;
        for (uint32_t i = 0; i < RF_FLASH_SLOT_SIZE; i++) if (dst[i] != 0xFF) { blank = 0; break; }
        if (!blank) { programmed++; if (st != RF_SLOT_OK) all_ok = 0; }
    }
    CHECK(all_ok && programmed == 16, "every slot OK after rollovers (%d programmed)", programmed);

    /* verify failures */
    nor_reset();
    nor.stuck_off = (int32_t)(RF_FLASH_SLOTS_OFF + 100);
    a[100] = 0x00;
    CHECK(rf_fl_slot_program(&nor_dev, 0, a) == RF_FL_VERIFY, "slot verify failure");
    nor_reset();
    nor.stuck_off = (int32_t)(RF_FLASH_SLOTLOG_OFF + 8);
    CHECK(rf_fl_log_append(&nor_dev, &rf_fl_slog, 0, 0, NULL) == RF_FL_VERIFY, "record verify failure");
}

/* ---- M3-S2: the device contract rf_flash.c / rf_app_hooks.c rely on ---- */
static const uint8_t *ro_ptr(void *ctx, uint32_t off) { return nor_ptr(ctx, off); }
static const rf_fl_dev_t ro_dev = { ro_ptr, NULL, NULL, NULL };

static void test_s2_device(void)
{
    static uint8_t img[RF_FLASH_SECTOR], a[RF_FLASH_SLOT_SIZE], dst[RF_FLASH_SLOT_SIZE];
    rf_slot_state_t st;
    rf_fl_jflush_t j;
    bool rw = true, done = true;
    fill_rand(img, sizeof img);
    fill_rand(a, sizeof a);

    nor_reset();
    CHECK(rf_fl_slot_program(&nor_dev, 3, a) == RF_FL_OK, "setup slot 3");
    fill_rand(nor.mem + RF_FLASH_JLOG_OFF, 64);              /* foreign data: the stale rule would erase it */
    static uint8_t before[NOR_SIZE];
    memcpy(before, nor.mem, NOR_SIZE);
    const uint32_t ops0 = nor.ops;
    CHECK(rf_fl_log_append(&ro_dev, &rf_fl_slog, 1, 5, NULL) == RF_FL_NOT_READY, "ro: append");
    CHECK(rf_fl_log_boot(&ro_dev, &rf_fl_jlog, &rw) == RF_FL_NOT_READY, "ro: stale rewrite");
    rf_fl_jflush_begin(&j, 0u, img);
    CHECK(rf_fl_jflush_step(&ro_dev, &j, &done) == RF_FL_NOT_READY && j.step == 0 && !done, "ro: flush step");
    CHECK(rf_fl_slot_program(&ro_dev, 4, a) == RF_FL_NOT_READY, "ro: slot program");
    rf_fl_boot_report_t rep;
    CHECK(rf_fl_store_boot(&ro_dev, scratch, &rep) == RF_FL_NOT_READY, "ro: boot op");
    CHECK(nor.ops == ops0 && memcmp(before, nor.mem, NOR_SIZE) == 0, "ro: nothing written");
    CHECK(rf_fl_slot_load(&ro_dev, 3, dst, &st) == RF_FL_OK && st == RF_SLOT_OK && memcmp(dst, a, sizeof a) == 0,
          "ro: slot load works");
    rf_fl_rec_t r;
    CHECK(rf_fl_log_last(ro_dev.ptr(NULL, RF_FLASH_SLOTLOG_OFF), &rf_fl_slog, 3, &r) &&
          r.crc_data == rf_crc32(a, sizeof a), "ro: log read works");

    /* a lockout at each journal step: the step is not advanced, the retry completes the flush */
    for (int k = 0; k < 3; k++) {
        nor_reset();
        rf_fl_jflush_begin(&j, 0u, img);
        for (int i = 0; i < k; i++) CHECK(rf_fl_jflush_step(&nor_dev, &j, &done) == RF_FL_OK, "step %d", i);
        nor.dead = 1;
        CHECK(rf_fl_jflush_step(&nor_dev, &j, &done) == RF_FL_LOCKOUT && j.step == k && !done,
              "lockout at step %d: not advanced", k);
        nor.dead = 0;
        while (!done) CHECK(rf_fl_jflush_step(&nor_dev, &j, &done) == RF_FL_OK, "retry");
        CHECK(memcmp(nor.mem + RF_FLASH_FAT_OFF, img, RF_FLASH_SECTOR) == 0, "lockout at step %d: retried flush", k);
        CHECK(rf_fl_store_boot(&nor_dev, scratch, &rep) == RF_FL_OK && rep.jr == RF_JR_APPLIED, "then applied");
    }

    /* a lockout in the slot write: previous image and state kept */
    nor_reset();
    CHECK(rf_fl_slot_program(&nor_dev, 6, a) == RF_FL_OK, "slot 6 a");
    static uint8_t b[RF_FLASH_SLOT_SIZE];
    fill_rand(b, sizeof b);
    nor.dead = 1;
    CHECK(rf_fl_slot_program(&nor_dev, 6, b) == RF_FL_LOCKOUT, "slot lockout");
    nor.dead = 0;
    CHECK(rf_fl_slot_load(&nor_dev, 6, dst, &st) == RF_FL_OK && st == RF_SLOT_OK && memcmp(dst, a, sizeof a) == 0,
          "slot lockout: a kept, OK");
}

/* ---- review fixes (M3-S2 review, §15.9 "Review fixes") ---- */

/* Rollover shadow: a TORN slot stays TORN, and every carried record survives, whatever cut hits a
 * rollover of the slot log (append) or its stale rewrite (boot), incl. a second cut inside the next
 * boot's settle. Before the fix the one-sector rollover lost every carried record on a cut between its
 * erase and its program: the TORN slot then read UNKNOWN (accepted) with its torn image. */
static uint8_t g_base[NOR_SIZE];

static void shadow_check(const char *what, uint32_t k, int v, int j, const uint8_t *c, const uint8_t *d)
{
    static uint8_t dst[RF_FLASH_SLOT_SIZE];
    rf_slot_state_t st;
    rf_fl_boot_report_t rep;
    nor_reboot();
    CHECK(rf_fl_store_boot(&nor_dev, scratch, &rep) == RF_FL_OK, "%s k%u v%d j%d: clean boot", what, k, v, j);
    CHECK(rf_fl_slot_load(&nor_dev, 3, dst, &st) == RF_FL_OK && st == RF_SLOT_TORN,
          "%s k%u v%d j%d: the torn slot stays TORN (st %d)", what, k, v, j, st);
    CHECK(rf_fl_slot_load(&nor_dev, 5, dst, &st) == RF_FL_OK && st == RF_SLOT_OK && memcmp(dst, c, 4096) == 0,
          "%s k%u v%d j%d: the committed slot stays OK (st %d)", what, k, v, j, st);
    if (d) {
        CHECK(rf_fl_slot_load(&nor_dev, 6, dst, &st) == RF_FL_OK, "load 6");
        int blank = 1;
        for (uint32_t i = 0; i < RF_FLASH_SLOT_SIZE; i++) if (dst[i] != 0xFF) { blank = 0; break; }
        CHECK((st == RF_SLOT_OK && memcmp(dst, d, 4096) == 0) || st == RF_SLOT_TORN || (st == RF_SLOT_UNKNOWN && blank),
              "%s k%u v%d j%d: the new slot is OK d, TORN, or UNKNOWN blank (st %d)", what, k, v, j, st);
    }
    CHECK(rf_fl_log_last(rf_fl_log_view(&nor_dev, &rf_fl_slog), &rf_fl_slog, 7, NULL), "%s: filler record kept", what);
    CHECK(!rf_fl_log_spare_committed(sec_of(RF_FLASH_SLOTLOG_SPARE_OFF), &rf_fl_slog) &&
          !rf_fl_log_stale(sec_of(RF_FLASH_SLOTLOG_OFF), &rf_fl_slog), "%s k%u v%d j%d: settled", what, k, v, j);
}

static void test_rollover_shadow(void)
{
    static uint8_t a[4096], b[4096], c[4096], d[4096], dst[4096];
    rf_slot_state_t st;
    fill_rand(a, sizeof a); fill_rand(b, sizeof b); fill_rand(c, sizeof c); fill_rand(d, sizeof d);
    /* cut variants: program bytes 0 / 8 / 255, erase interrupted after 0 / 100 / 300 / 4095 bytes */
    static const int32_t vprog[] = { 0, 8, 255, 0, 0, 0, 0 };
    static const int32_t verase[] = { -1, -1, -1, 0, 100, 300, 4095 };
    for (int mode = 0; mode < 2; mode++) {        /* 0: rollover by an append, 1: stale rewrite at boot */
        nor_reset();
        CHECK(rf_fl_slot_program(&nor_dev, 3, a) == RF_FL_OK, "slot 3 a");
        nor.cut_op = nor.ops + 2u;                 /* op 1 = intent record, op 2 = the slot write */
        nor.cut_bytes = 2048;
        CHECK(rf_fl_slot_program(&nor_dev, 3, b) == RF_FL_LOCKOUT, "slot 3 b cut");
        nor_reboot();
        CHECK(rf_fl_slot_load(&nor_dev, 3, dst, &st) == RF_FL_OK && st == RF_SLOT_TORN, "slot 3 TORN");
        CHECK(rf_fl_slot_program(&nor_dev, 5, c) == RF_FL_OK, "slot 5 c");
        CHECK(rf_fl_log_append(&nor_dev, &rf_fl_slog, 7, 0x777u, NULL) == RF_FL_OK, "filler 7");
        rf_fl_scan_t sc;
        if (mode == 0) {
            for (;;) {
                rf_fl_log_scan(sec_of(RF_FLASH_SLOTLOG_OFF), &rf_fl_slog, &sc);
                if (sc.n_used >= RF_FL_LOG_RECS) break;
                CHECK(rf_fl_log_append(&nor_dev, &rf_fl_slog, 7, sc.n_used, NULL) == RF_FL_OK, "fill");
            }
        } else {
            rf_fl_log_scan(sec_of(RF_FLASH_SLOTLOG_OFF), &rf_fl_slog, &sc);
            nor.cut_op = nor.ops + 1u;                 /* a torn append: a BAD tail */
            nor.cut_bytes = (int32_t)((sc.n_used % RF_FL_PAGE_RECS) * RF_FL_REC_SIZE + 9u);
            CHECK(rf_fl_log_append(&nor_dev, &rf_fl_slog, 9, 0x999u, NULL) == RF_FL_LOCKOUT, "torn append");
            nor_reboot();
            CHECK(rf_fl_log_stale(sec_of(RF_FLASH_SLOTLOG_OFF), &rf_fl_slog), "BAD tail");
        }
        memcpy(g_base, nor.mem, NOR_SIZE);
        const uint32_t ops_base = nor.ops;
        /* dry run */
        bool rw;
        if (mode == 0) CHECK(rf_fl_slot_program(&nor_dev, 6, d) == RF_FL_OK, "dry program");
        else CHECK(rf_fl_log_boot(&nor_dev, &rf_fl_slog, &rw) == RF_FL_OK && rw, "dry stale rewrite");
        const uint32_t nops = nor.ops - ops_base;
        CHECK(nops == (mode == 0 ? 5u : 4u), "mode %d: %u ops (R1 R2 R3 R4%s)", mode, nops, mode == 0 ? " + slot" : "");
        shadow_check(mode ? "stale" : "rollover", 0, 0, 0, c, mode ? NULL : d);
        for (uint32_t k = 1; k <= nops; k++) {
            for (int v = 0; v < 7; v++) {
                for (int j = 0; j < 3; j++) {
                    memcpy(nor.mem, g_base, NOR_SIZE);
                    nor.dead = 0;
                    nor.ops = ops_base;
                    nor.cut_op = ops_base + k;
                    nor.cut_bytes = vprog[v];
                    nor.cut_erase_bytes = verase[v];
                    if (mode == 0) (void)rf_fl_slot_program(&nor_dev, 6, d);
                    else (void)rf_fl_log_boot(&nor_dev, &rf_fl_slog, &rw);
                    nor_reboot();
                    if (j == 0) {
                        /* before any boot settles it, the readers see the log through its view (the
                         * committed spare after a cut in R3 / R4): nothing carried is missing */
                        CHECK(rf_fl_slot_load(&nor_dev, 3, dst, &st) == RF_FL_OK && st == RF_SLOT_TORN,
                              "k%u v%d pre-boot: slot 3 TORN (st %d)", k, v, st);
                        CHECK(rf_fl_slot_load(&nor_dev, 5, dst, &st) == RF_FL_OK && st == RF_SLOT_OK,
                              "k%u v%d pre-boot: slot 5 OK (st %d)", k, v, st);
                    }
                    if (j) {                       /* a second cut inside the next boot (its settle) */
                        rf_fl_boot_report_t rep;
                        nor.cut_op = nor.ops + (uint32_t)j;
                        nor.cut_bytes = 0;
                        nor.cut_erase_bytes = 50;
                        (void)rf_fl_store_boot(&nor_dev, scratch, &rep);
                    }
                    shadow_check(mode ? "stale" : "rollover", k, v, j, c, mode ? NULL : d);
                }
            }
        }
    }
    /* foreign data in the spare (S11 slot 5 lives at 0x1D5000): never taken for a rollover */
    nor_reset();
    CHECK(rf_fl_slot_program(&nor_dev, 2, a) == RF_FL_OK, "slot 2");
    fill_rand(nor.mem + RF_FLASH_SLOTLOG_SPARE_OFF, RF_FLASH_SECTOR);
    CHECK(!rf_fl_log_spare_committed(sec_of(RF_FLASH_SLOTLOG_SPARE_OFF), &rf_fl_slog) &&
          rf_fl_log_view(&nor_dev, &rf_fl_slog) == sec_of(RF_FLASH_SLOTLOG_OFF), "foreign spare ignored");
    CHECK(rf_fl_slot_load(&nor_dev, 2, dst, &st) == RF_FL_OK && st == RF_SLOT_OK, "slot 2 OK beside it");
}

/* Volume journal for any block (review fix): flush block 3 with a cut at every step; the decision
 * follows the last record of any block; out-of-range block refused. */
static void test_jrnl_blocks(void)
{
    static uint8_t img[RF_FLASH_SECTOR], vol_old[RF_FLASH_FAT_SIZE];
    rf_fl_jflush_t j;
    bool done;
    rf_fl_boot_report_t rep;
    uint16_t blk = 99;
    fill_rand(img, sizeof img);
    fill_rand(vol_old, sizeof vol_old);
    static const int32_t cb[] = { 0, 1, 2048, 4095 };
    for (uint32_t k = 1; k <= 4; k++) {
        for (int v = 0; v < 8; v++) {
            nor_reset();
            memcpy(nor.mem + RF_FLASH_FAT_OFF, vol_old, sizeof vol_old);
            if (k <= 3) {
                nor.cut_op = k;
                if (v < 4) nor.cut_bytes = cb[v]; else nor.cut_erase_bytes = cb[v - 4];
            }
            rf_fl_jflush_begin(&j, 3u, img);
            done = false;
            for (int i = 0; i < 4 && !done; i++)
                if (rf_fl_jflush_step(&nor_dev, &j, &done) != RF_FL_OK) break;
            nor_reboot();
            rf_fl_rec_t r;
            const int rec = rf_fl_log_newest(sec_of(RF_FLASH_JLOG_OFF), &rf_fl_jlog, &r) &&
                            r.target == RF_FL_TARGET_FAT0 + 3u && r.crc_data == rf_crc32(img, sizeof img);
            CHECK(rf_fl_store_boot(&nor_dev, scratch, &rep) == RF_FL_OK, "k%u v%d boot", k, v);
            const uint8_t *b3 = nor.mem + RF_FLASH_FAT_OFF + 3u * RF_FLASH_SECTOR;
            CHECK(rec ? memcmp(b3, img, sizeof img) == 0 : memcmp(b3, vol_old + 3u * RF_FLASH_SECTOR, 4096) == 0,
                  "k%u v%d: block 3 new iff its record committed (rec %d, jr %d)", k, v, rec, rep.jr);
            int others = 1;
            for (uint32_t b = 0; b < RF_FL_JRNL_BLOCKS; b++)
                if (b != 3u && memcmp(nor.mem + RF_FLASH_FAT_OFF + b * RF_FLASH_SECTOR, vol_old + b * RF_FLASH_SECTOR,
                                      RF_FLASH_SECTOR) != 0) others = 0;
            CHECK(others, "k%u v%d: other blocks untouched", k, v);
            CHECK(rf_fl_jrnl_decide(sec_of(RF_FLASH_JLOG_OFF), sec_of(RF_FLASH_JRNL_OFF), sec_of(RF_FLASH_FAT_OFF),
                                    &blk) != RF_JR_REPLAY, "k%u v%d: nothing armed after the boot", k, v);
        }
    }
    /* the decision follows the newest record of any block */
    nor_reset();
    memcpy(nor.mem + RF_FLASH_FAT_OFF, vol_old, sizeof vol_old);
    rf_fl_jflush_begin(&j, 3u, img);
    done = false;
    while (!done) CHECK(rf_fl_jflush_step(&nor_dev, &j, &done) == RF_FL_OK, "flush 3");
    CHECK(rf_fl_jrnl_decide(sec_of(RF_FLASH_JLOG_OFF), sec_of(RF_FLASH_JRNL_OFF), sec_of(RF_FLASH_FAT_OFF), &blk) ==
          RF_JR_APPLIED && blk == 3u, "applied, block 3");
    nor.mem[RF_FLASH_FAT_OFF + 3u * RF_FLASH_SECTOR + 77] ^= 0x10;
    CHECK(rf_fl_jrnl_decide(sec_of(RF_FLASH_JLOG_OFF), sec_of(RF_FLASH_JRNL_OFF), sec_of(RF_FLASH_FAT_OFF), &blk) ==
          RF_JR_REPLAY && blk == 3u, "block 3 damaged: replay to block 3");
    CHECK(rf_fl_store_boot(&nor_dev, scratch, &rep) == RF_FL_OK && rep.jr == RF_JR_REPLAY &&
          memcmp(nor.mem + RF_FLASH_FAT_OFF + 3u * RF_FLASH_SECTOR, img, sizeof img) == 0 &&
          memcmp(nor.mem + RF_FLASH_FAT_OFF, vol_old, RF_FLASH_SECTOR) == 0, "replayed into block 3 only");
    static uint8_t img0[RF_FLASH_SECTOR];
    fill_rand(img0, sizeof img0);
    rf_fl_jflush_begin(&j, 0u, img0);
    done = false;
    while (!done) CHECK(rf_fl_jflush_step(&nor_dev, &j, &done) == RF_FL_OK, "flush 0");
    CHECK(rf_fl_jrnl_decide(sec_of(RF_FLASH_JLOG_OFF), sec_of(RF_FLASH_JRNL_OFF), sec_of(RF_FLASH_FAT_OFF), &blk) ==
          RF_JR_APPLIED && blk == 0u, "the newest record (block 0) decides");
    nor.mem[RF_FLASH_FAT_OFF + 3u * RF_FLASH_SECTOR + 77] ^= 0x10;   /* block 3 damaged later: not replayed */
    CHECK(rf_fl_store_boot(&nor_dev, scratch, &rep) == RF_FL_OK && rep.jr == RF_JR_APPLIED, "older record ignored");
    rf_fl_jflush_begin(&j, RF_FL_JRNL_BLOCKS, img);
    CHECK(rf_fl_jflush_step(&nor_dev, &j, &done) == RF_FL_RANGE && !done, "block 32 refused");
    CHECK(rf_fl_log_append(&nor_dev, &rf_fl_jlog, RF_FL_TARGET_FAT0 + RF_FL_JRNL_BLOCKS, 0, NULL) == RF_FL_RANGE,
          "journal target 0xD0 refused");
    /* journal-log rollover / stale rewrite keep only the newest record */
    nor_reset();
    for (uint32_t n = 0; n < RF_FL_LOG_RECS; n++)
        CHECK(rf_fl_log_append(&nor_dev, &rf_fl_jlog, (uint16_t)(RF_FL_TARGET_FAT0 + n % 5u), n, NULL) == RF_FL_OK, "a");
    CHECK(rf_fl_log_append(&nor_dev, &rf_fl_jlog, RF_FL_TARGET_FAT0 + 2u, 999u, NULL) == RF_FL_OK, "rollover");
    rf_fl_scan_t sc;
    rf_fl_log_scan(sec_of(RF_FLASH_JLOG_OFF), &rf_fl_jlog, &sc);
    rf_fl_rec_t r;
    CHECK(sc.n_valid == 1 && rf_fl_log_newest(sec_of(RF_FLASH_JLOG_OFF), &rf_fl_jlog, &r) && r.crc_data == 999u,
          "journal rollover keeps the new record only (%u)", sc.n_valid);
    CHECK(rf_fl_log_append(&nor_dev, &rf_fl_jlog, RF_FL_TARGET_FAT0 + 4u, 1000u, NULL) == RF_FL_OK, "b");
    fill_rand(nor.mem + RF_FLASH_JLOG_OFF + 2u * 16u, 16);
    bool rw;
    CHECK(rf_fl_log_boot(&nor_dev, &rf_fl_jlog, &rw) == RF_FL_OK && rw, "jlog stale rewrite");
    rf_fl_log_scan(sec_of(RF_FLASH_JLOG_OFF), &rf_fl_jlog, &sc);
    CHECK(sc.n_valid == 1 && rf_fl_log_newest(sec_of(RF_FLASH_JLOG_OFF), &rf_fl_jlog, &r) && r.crc_data == 1000u &&
          r.target == RF_FL_TARGET_FAT0 + 4u, "jlog rewrite keeps the newest record");
}

/* STORE_BOOT steps are independent (review fix): a failed slot-log stale rewrite (worn cell: VERIFY)
 * must not skip the journal replay of a torn volume block in the same boot. */
static void test_boot_independent(void)
{
    static uint8_t x[RF_FLASH_SECTOR], y[RF_FLASH_SECTOR];
    rf_fl_jflush_t j;
    bool done;
    rf_fl_boot_report_t rep;
    fill_rand(x, sizeof x);
    fill_rand(y, sizeof y);
    nor_reset();
    rf_fl_jflush_begin(&j, 0u, x);
    done = false;
    while (!done) CHECK(rf_fl_jflush_step(&nor_dev, &j, &done) == RF_FL_OK, "flush x");
    rf_fl_jflush_begin(&j, 0u, y);
    nor.cut_op = nor.ops + 3u;                       /* step 2 (target write) cut half way */
    nor.cut_bytes = 2048;
    done = false;
    for (int i = 0; i < 3 && !done; i++) (void)rf_fl_jflush_step(&nor_dev, &j, &done);
    nor_reboot();
    CHECK(memcmp(nor.mem + RF_FLASH_FAT_OFF, y, sizeof y) != 0, "block 0 torn, replay armed");
    for (uint16_t s = 0; s < 4; s++) CHECK(rf_fl_log_append(&nor_dev, &rf_fl_slog, s, s, NULL) == RF_FL_OK, "slog");
    fill_rand(nor.mem + RF_FLASH_SLOTLOG_OFF + 4u * 16u, 16);   /* a BAD record: the stale rule fires */
    nor.stuck_off = (int32_t)RF_FLASH_SLOTLOG_OFF;              /* ... and its rewrite fails (VERIFY) */
    CHECK(rf_fl_store_boot(&nor_dev, scratch, &rep) == RF_FL_VERIFY, "boot reports the slot-log failure");
    CHECK(rep.e_slog == RF_FL_VERIFY && rep.e_jlog == RF_FL_OK && rep.e_jr == RF_FL_OK && rep.jr == RF_JR_REPLAY &&
          memcmp(nor.mem + RF_FLASH_FAT_OFF, y, sizeof y) == 0, "the journal replay still ran in the same boot (jr %d)",
          rep.jr);
    nor.stuck_off = -1;
    CHECK(rf_fl_store_boot(&nor_dev, scratch, &rep) == RF_FL_OK && rep.slog_rewritten && rep.jr == RF_JR_APPLIED,
          "next boot: slot log settled, journal applied");
    for (uint16_t s = 0; s < 4; s++)
        CHECK(rf_fl_log_last(sec_of(RF_FLASH_SLOTLOG_OFF), &rf_fl_slog, s, NULL), "slog record %u kept", s);
}

int main(void)
{
    test_codec();
    test_append_rollover();
    test_stale_rule();
    test_jrnl_table();
    test_jflush_cuts();
    test_jflush_abandoned();
    test_store_boot_wiring();
    test_verify_sites();
    test_slots();
    test_s2_device();
    test_rollover_shadow();
    test_jrnl_blocks();
    test_boot_independent();
    printf("test_flash_logs: %d checks, %d failures\n", g_checks, g_fail);
    return g_fail ? EXIT_FAILURE : EXIT_SUCCESS;
}

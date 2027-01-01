// SPDX-License-Identifier: MIT
/* Host test of the cross-core mailboxes and the status-slot rules (docs/m3-design.md §3.1, §3.2,
 * §12.1 test_mailbox) against src/app/rf_mailbox.[ch]:
 *
 *  - layout: rf_rsp_t 12 B, rf_req_t 16 B + pointer (20 B on the target), status slot 32 B; every op
 *    on the right lane (six flash ops on the priority lane);
 *  - two lanes: core0 pops the flash lane first, FIFO inside each lane, also when a flash op is
 *    pushed after request-lane work is already queued;
 *  - full lane: REQ_DEPTH per lane, the other lane unaffected; the in-flight credit (pushed -
 *    responses popped <= RSP_DEPTH) refuses a push before core0 could ever find the response ring
 *    full; the response ring never holds more than RSP_DEPTH;
 *  - abort_upto per source: monotonic, other sources untouched, flash-lane ops never aborted, wrap-
 *    safe across the 16-bit seq wrap (0 skipped), and a stale raise dragged along so that it cannot
 *    abort a seq 32768 later;
 *  - always a response: aborted requests answered with RF_RC_ABORTED, every lent buffer released by
 *    its response (lend helpers incl. wrap);
 *  - status-slot rules: BUSY = posted != done || hold || early, folded into NFCStatus, local-
 *    completion rule;
 *  - pthread SPSC stress with the same ring code the target runs (only the barrier macro differs):
 *    RF_MB_STRESS_N requests (default 10^7) from a "core1" thread over both lanes and three sources,
 *    a "core0" thread popping, checking per-lane FIFO order and payload integrity, aborting by
 *    sequence and answering every one; core1 checks every response against its lane's queue, the
 *    response-ring bound and the final balance (pushed == popped == answered == N).
 *
 * Pure: links src/app/rf_mailbox.c (run.sh M3_PURE), -pthread, ASan/UBSan. */
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "rf_mailbox.h"

static int g_fail, g_checks;
_Thread_local unsigned mailbox_events;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 60) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

static rf_req_t mkreq(uint8_t op, rf_src_t src, uint16_t seq, uint32_t a0)
{
    rf_req_t r;
    memset(&r, 0, sizeof r);
    r.op = op; r.src = (uint8_t)src; r.seq = seq;
    r.a[0] = a0; r.a[1] = ~a0; r.a[2] = a0 * 2654435761u;
    r.p = NULL;
    return r;
}

/* core0's answer to a popped request (dispatcher stand-in) */
static void answer(const rf_req_t *q, int32_t rc)
{
    rf_rsp_t s;
    s.op = q->op; s.src = q->src; s.seq = q->seq;
    s.nfc_status = (uint16_t)q->a[0]; s.rx_len = 0; s.rc = rc;
    CHECK(rf_mb_rsp_push(&s), "rsp push failed (count %u)", rf_mb_rsp_count());
}

static void drain_all(void)
{
    rf_req_t q;
    rf_rsp_t s;
    while (rf_mb_req_pop(&q)) answer(&q, RF_RC_OK);
    while (rf_mb_rsp_pop(&s)) { }
}

static void test_layout(void)
{
    CHECK(sizeof(rf_rsp_t) == 12u, "rsp %zu", sizeof(rf_rsp_t));
    CHECK(sizeof(rf_req_t) == 16u + sizeof(void *), "req %zu", sizeof(rf_req_t));
    CHECK(sizeof(rf_status_slot_t) == 32u, "slot %zu", sizeof(rf_status_slot_t));
    static const uint8_t flash_ops[] = { RF_OP_SLOT_PROGRAM, RF_OP_FILE_PROGRAM, RF_OP_FAT_FLUSH,
                                         RF_OP_FAT_FORMAT, RF_OP_SETTINGS_SAVE, RF_OP_STORE_BOOT };
    for (unsigned op = 0; op < RF_OP_N; op++) {
        bool fl = memchr(flash_ops, (int)op, sizeof flash_ops) != NULL;
        CHECK(rf_mb_lane_for_op((uint8_t)op) == (fl ? RF_LANE_FLASH : RF_LANE_REQ), "lane of op %u", op);
    }
    CHECK(rf_mb_lane_for_op(0xFF) == RF_LANE_REQ, "unknown op on the request lane");
}

static void test_two_lanes(void)
{
    rf_mb_init();
    rf_req_t q;
    rf_rsp_t s;
    CHECK(!rf_mb_req_pop(&q) && !rf_mb_rsp_pop(&s), "empty after init");
    CHECK(rf_mb_req_count(RF_LANE_FLASH) == 0 && rf_mb_req_count(RF_LANE_REQ) == 0 && rf_mb_rsp_count() == 0 &&
          rf_mb_inflight() == 0, "counts after init");
    CHECK(!rf_mb_req_push((rf_lane_t)2, &q), "bad lane refused");
    CHECK(rf_mb_req_count((rf_lane_t)7) == 0, "bad lane count");

    for (uint32_t i = 0; i < 3; i++) {
        rf_req_t r = mkreq(RF_OP_XFER, RF_SRC_I2C, (uint16_t)(1 + i), 100 + i);
        CHECK(rf_mb_req_push(RF_LANE_REQ, &r), "req push %u", i);
    }
    for (uint32_t i = 0; i < 2; i++) {
        rf_req_t r = mkreq(RF_OP_FAT_FLUSH, RF_SRC_CDC, (uint16_t)(1 + i), 200 + i);
        CHECK(rf_mb_req_push(RF_LANE_FLASH, &r), "flash push %u", i);
    }
    CHECK(rf_mb_req_count(RF_LANE_REQ) == 3 && rf_mb_req_count(RF_LANE_FLASH) == 2, "counts");
    static const uint32_t want1[] = { 200, 201, 100 };
    for (uint32_t i = 0; i < 3; i++) {
        CHECK(rf_mb_req_pop(&q) && q.a[0] == want1[i] && q.a[1] == ~want1[i], "pop %u: a0 %u want %u", i,
              q.a[0], want1[i]);
        answer(&q, RF_RC_OK);
    }
    /* a flash op pushed now still overtakes the two request-lane ops already queued */
    rf_req_t r = mkreq(RF_OP_SETTINGS_SAVE, RF_SRC_UART, 1, 300);
    CHECK(rf_mb_req_push(RF_LANE_FLASH, &r), "late flash push");
    static const uint32_t want2[] = { 300, 101, 102 };
    for (uint32_t i = 0; i < 3; i++) {
        CHECK(rf_mb_req_pop(&q) && q.a[0] == want2[i], "pop2 %u: a0 %u want %u", i, q.a[0], want2[i]);
        CHECK(q.a[2] == want2[i] * 2654435761u, "payload a2");
        answer(&q, RF_RC_OK);
    }
    CHECK(!rf_mb_req_pop(&q), "lanes empty");
    /* responses in core0's completion order */
    static const uint32_t want3[] = { 200, 201, 100, 300, 101, 102 };
    for (uint32_t i = 0; i < 6; i++)
        CHECK(rf_mb_rsp_pop(&s) && s.nfc_status == (uint16_t)want3[i], "rsp %u: %u want %u", i, s.nfc_status,
              want3[i]);
    CHECK(!rf_mb_rsp_pop(&s) && rf_mb_inflight() == 0, "balanced");
}

static void test_full_and_credit(void)
{
    rf_mb_init();
    rf_req_t q;
    rf_rsp_t s;
    uint16_t seq = 1;
    for (uint32_t i = 0; i < RF_MB_REQ_DEPTH; i++) {
        rf_req_t r = mkreq(RF_OP_XFER, RF_SRC_I2C, seq++, i);
        CHECK(rf_mb_req_push(RF_LANE_REQ, &r), "fill req %u", i);
    }
    rf_req_t r = mkreq(RF_OP_XFER, RF_SRC_I2C, seq, 99);
    CHECK(!rf_mb_req_push(RF_LANE_REQ, &r), "req lane full refuses");
    CHECK(rf_mb_req_count(RF_LANE_REQ) == RF_MB_REQ_DEPTH, "req count at full");
    for (uint32_t i = 0; i < RF_MB_REQ_DEPTH; i++) {
        rf_req_t f = mkreq(RF_OP_FAT_FLUSH, RF_SRC_CDC, (uint16_t)(1 + i), 1000 + i);
        CHECK(rf_mb_req_push(RF_LANE_FLASH, &f), "flash lane independent %u", i);
    }
    CHECK(!rf_mb_req_push(RF_LANE_FLASH, &r), "flash lane full refuses");
    CHECK(rf_mb_inflight() == 2u * RF_MB_REQ_DEPTH, "inflight 16");
    /* a full lane: the refused request was not stored, FIFO intact */
    for (uint32_t i = 0; i < RF_MB_REQ_DEPTH; i++) CHECK(rf_mb_req_pop(&q) && q.a[0] == 1000 + i, "flash fifo");
    for (uint32_t i = 0; i < RF_MB_REQ_DEPTH; i++) CHECK(rf_mb_req_pop(&q) && q.a[0] == i, "req fifo");
    CHECK(!rf_mb_req_pop(&q), "empty");

    /* in-flight credit: core1 keeps pushing while not popping responses */
    rf_mb_init();
    uint32_t pushed = 0, refused_at = 0, max_rsp = 0;
    for (uint32_t i = 0; i < 4u * RF_MB_RSP_DEPTH; i++) {
        rf_req_t x = mkreq(RF_OP_XFER, RF_SRC_UART, (uint16_t)(1 + i), i);
        if (!rf_mb_req_push(RF_LANE_REQ, &x)) { refused_at = i; break; }
        pushed++;
        while (rf_mb_req_pop(&q)) answer(&q, RF_RC_OK);   /* core0 keeps up */
        if (rf_mb_rsp_count() > max_rsp) max_rsp = rf_mb_rsp_count();
    }
    CHECK(pushed == RF_MB_RSP_DEPTH && refused_at == RF_MB_RSP_DEPTH, "credit refuses push #%u (pushed %u)",
          refused_at, pushed);
    CHECK(max_rsp == RF_MB_RSP_DEPTH && rf_mb_rsp_count() == RF_MB_RSP_DEPTH, "rsp ring filled exactly (max %u)",
          max_rsp);
    CHECK(rf_mb_req_count(RF_LANE_REQ) == 0, "lane had room: the credit refused it");
    CHECK(rf_mb_rsp_pop(&s) && s.nfc_status == 0, "pop one rsp");
    rf_req_t x = mkreq(RF_OP_XFER, RF_SRC_UART, 200, 200);
    CHECK(rf_mb_req_push(RF_LANE_REQ, &x), "one credit back");
    CHECK(!rf_mb_req_push(RF_LANE_FLASH, &x), "and only one");
    while (rf_mb_req_pop(&q)) answer(&q, RF_RC_OK);
    CHECK(rf_mb_rsp_count() <= RF_MB_RSP_DEPTH, "never above depth");
    uint32_t n = 0;
    while (rf_mb_rsp_pop(&s)) n++;
    CHECK(n == RF_MB_RSP_DEPTH && rf_mb_inflight() == 0, "drained %u", n);
}

static void test_abort(void)
{
    rf_mb_init();
    /* seqs: 1, 2, ... per source, independent */
    CHECK(rf_mb_next_seq(RF_SRC_I2C) == 1 && rf_mb_next_seq(RF_SRC_I2C) == 2 && rf_mb_next_seq(RF_SRC_UART) == 1,
          "seq starts at 1 per source");
    CHECK(rf_mb_next_seq((rf_src_t)RF_SRC_N) == 0, "bad source");
    for (unsigned s = 0; s < RF_SRC_N; s++) CHECK(!rf_mb_abort_check((rf_src_t)s, 1), "no abort after init %u", s);
    CHECK(!rf_mb_abort_check((rf_src_t)9, 1), "bad source check");
    rf_mb_abort_upto((rf_src_t)9, 5);   /* ignored, no crash */

    /* Mode write at seq n = 3: abort_upto[I2C] = n - 1 */
    uint16_t n = rf_mb_next_seq(RF_SRC_I2C);
    CHECK(n == 3, "n");
    mailbox_events = 0;
    rf_mb_abort_upto(RF_SRC_I2C, (uint16_t)(n - 1));
    CHECK(mailbox_events == 1, "new abort must wake core0");
    rf_mb_abort_upto(RF_SRC_I2C, (uint16_t)(n - 1));
    CHECK(mailbox_events == 1, "retry of held trigger must not wake core1 again");
    CHECK(rf_mb_abort_check(RF_SRC_I2C, 1) && rf_mb_abort_check(RF_SRC_I2C, 2), "earlier session aborted");
    CHECK(!rf_mb_abort_check(RF_SRC_I2C, 3), "own TAG_START not aborted");
    CHECK(!rf_mb_abort_check(RF_SRC_UART, 1) && !rf_mb_abort_check(RF_SRC_CDC, 1), "other sources untouched");
    /* monotonic */
    rf_mb_abort_upto(RF_SRC_I2C, 1);
    CHECK(rf_mb_abort_check(RF_SRC_I2C, 2), "lower raise ignored");
    /* UART ACK-abort never kills an I2C XFER */
    rf_mb_abort_upto(RF_SRC_UART, 1);
    CHECK(rf_mb_abort_check(RF_SRC_UART, 1) && !rf_mb_abort_check(RF_SRC_I2C, 3), "UART abort scoped");

    /* flash-lane requests ignore aborts */
    rf_req_t fx = mkreq(RF_OP_SLOT_PROGRAM, RF_SRC_I2C, 2, 0);
    rf_req_t rx = mkreq(RF_OP_XFER, RF_SRC_I2C, 2, 0);
    rf_req_t r3 = mkreq(RF_OP_TAG_START, RF_SRC_I2C, 3, 0);
    CHECK(!rf_mb_req_aborted(&fx) && rf_mb_req_aborted(&rx) && !rf_mb_req_aborted(&r3), "req_aborted");

    /* wrap: run the I2C counter to 65535; next is 1 (0 skipped) */
    uint16_t last = n;
    for (;;) {
        uint16_t v = rf_mb_next_seq(RF_SRC_I2C);
        CHECK(v != 0 && v == (uint16_t)(last + 1u == 0x10000u ? 1u : last + 1u), "seq step %u -> %u", last, v);
        last = v;
        if (v == 0xFFFFu) break;
    }
    rf_mb_abort_upto(RF_SRC_I2C, 0xFFFEu);
    CHECK(rf_mb_abort_check(RF_SRC_I2C, 0xFFFEu) && rf_mb_abort_check(RF_SRC_I2C, 0xFF00u), "abort at 65534");
    CHECK(!rf_mb_abort_check(RF_SRC_I2C, 0xFFFFu), "65535 not aborted");
    uint16_t w = rf_mb_next_seq(RF_SRC_I2C);
    CHECK(w == 1, "wrap skips 0: %u", w);
    CHECK(!rf_mb_abort_check(RF_SRC_I2C, w), "seq 1 after the wrap not aborted");
    rf_mb_abort_upto(RF_SRC_I2C, 0xFFF0u);
    CHECK(!rf_mb_abort_check(RF_SRC_I2C, 0xFFFFu), "monotonic across the wrap (lower raise ignored)");
    rf_mb_abort_upto(RF_SRC_I2C, w);   /* raise past the wrap */
    CHECK(rf_mb_abort_check(RF_SRC_I2C, 0xFFFFu) && rf_mb_abort_check(RF_SRC_I2C, 1) &&
          !rf_mb_abort_check(RF_SRC_I2C, 2), "raise across the wrap");

    /* a stale raise: CDC aborted once at 5, then 40000 more requests: none of them aborted */
    rf_mb_init();
    for (int i = 0; i < 5; i++) (void)rf_mb_next_seq(RF_SRC_CDC);
    rf_mb_abort_upto(RF_SRC_CDC, 5);
    int stale_hits = 0;
    uint16_t v = 0;
    for (int i = 0; i < 70000; i++) {
        v = rf_mb_next_seq(RF_SRC_CDC);
        if (rf_mb_abort_check(RF_SRC_CDC, v)) stale_hits++;
        /* everything still possibly outstanding (the last 2 x REQ_DEPTH + 1) is not aborted */
    }
    CHECK(stale_hits == 0, "stale abort_upto aborted %d fresh seqs", stale_hits);
    CHECK(rf_mb_abort_check(RF_SRC_CDC, (uint16_t)(v - RF_MB_ABORT_WINDOW)), "dragged to n - window");
    CHECK(!rf_mb_abort_check(RF_SRC_CDC, (uint16_t)(v - 2u * RF_MB_REQ_DEPTH - 1u)), "live window untouched");

    /* issue-index pins (S1 review fix): a hold pinned at seq 7 survives the window drag and the wrap */
    rf_mb_init();
    CHECK(rf_mb_seq_pin(RF_SRC_UART, 1u) == 0u && !rf_mb_abort_check_idx(RF_SRC_UART, 0u), "nothing issued");
    for (int i = 0; i < 7; i++) (void)rf_mb_next_seq(RF_SRC_UART);
    const uint32_t pin = rf_mb_seq_pin(RF_SRC_UART, 7u);
    CHECK(pin == 7u && rf_mb_seq_pin(RF_SRC_UART, 3u) == 3u && rf_mb_seq_pin(RF_SRC_UART, 9u) == 0u,
          "pin = issue index (%u)", (unsigned)pin);
    rf_mb_abort_upto(RF_SRC_UART, 5u);
    CHECK(!rf_mb_abort_check_idx(RF_SRC_UART, pin), "a raise below the pin");
    for (int i = 0; i < 3 * 65535 + 11; i++) {
        v = rf_mb_next_seq(RF_SRC_UART);
        if (i == (int)RF_MB_ABORT_WINDOW + 11) {
            mailbox_events = 0;
            rf_mb_abort_upto(RF_SRC_UART, 6u);
            CHECK(mailbox_events == 1, "issue-index-only abort must wake core0");
            CHECK(rf_mb_abort_check_idx(RF_SRC_UART, pin - 1), "abort reached index 6");
        }
        if (i == 70000) CHECK(rf_mb_seq_pin(RF_SRC_UART, v) == (uint32_t)i + 8u, "pin after a wrap");
        if (i == (int)RF_MB_ABORT_WINDOW + 10) CHECK(rf_mb_abort_check(RF_SRC_UART, 7u), "the window drag "
                                                     "reaches seq 7 (why holds are pinned)");
    }
    CHECK(!rf_mb_abort_check_idx(RF_SRC_UART, pin), "the window drag never reaches a pin");
    rf_mb_abort_upto(RF_SRC_UART, (uint16_t)(v - 1u));   /* RM_AB_PREV of the next request */
    CHECK(rf_mb_abort_check_idx(RF_SRC_UART, pin), "a fresh raise covers an old pin");
    /* raise of seq 0 = "before seq 1" = the last 65535 */
    rf_mb_init();
    for (int i = 0; i < 65535; i++) (void)rf_mb_next_seq(RF_SRC_I2C);
    const uint32_t p65535 = rf_mb_seq_pin(RF_SRC_I2C, 0xFFFFu);
    CHECK(rf_mb_next_seq(RF_SRC_I2C) == 1u && p65535 == 65535u, "wrap to 1");
    rf_mb_abort_upto(RF_SRC_I2C, 0u);
    CHECK(rf_mb_abort_check_idx(RF_SRC_I2C, p65535) && !rf_mb_abort_check_idx(RF_SRC_I2C, 65536u),
          "abort_upto(0) covers 65535, not 1");
}

static void test_always_response_and_lending(void)
{
    rf_mb_init();
    enum { NB = 6 };
    rf_mb_lend_t lend[NB];
    uint8_t buf[NB][4];
    uint16_t seqs[NB];
    memset(lend, 0, sizeof lend);
    for (int i = 0; i < NB; i++) CHECK(rf_mb_lend_free(&lend[i], 0), "free before lending");
    /* I2C: XFER x4 (seq 1..4) then EpWrite (flash lane, seq 5) then TAG_START seq 6 */
    for (int i = 0; i < NB; i++) {
        seqs[i] = rf_mb_next_seq(RF_SRC_I2C);
        uint8_t op = i == 4 ? RF_OP_SLOT_PROGRAM : (i == 5 ? RF_OP_TAG_START : RF_OP_XFER);
        rf_req_t r = mkreq(op, RF_SRC_I2C, seqs[i], (uint32_t)i);
        r.p = buf[i];
        rf_mb_lend(&lend[i], seqs[i]);
        CHECK(rf_mb_req_push(rf_mb_lane_for_op(op), &r), "push %d", i);
    }
    /* Mode write posted at seq 6: abort everything before it */
    rf_mb_abort_upto(RF_SRC_I2C, (uint16_t)(seqs[5] - 1u));
    rf_status_slot_t slot;
    memset(&slot, 0, sizeof slot);
    slot.i2c_posted = seqs[5];
    /* core0 */
    rf_req_t q;
    int answered = 0, aborted = 0;
    while (rf_mb_req_pop(&q)) {
        bool ab = rf_mb_req_aborted(&q);
        answer(&q, ab ? RF_RC_ABORTED : RF_RC_OK);
        slot.seq_done[q.src] = q.seq;   /* rf_status_done stand-in */
        answered++;
        aborted += ab;
    }
    CHECK(answered == NB && aborted == 4, "answered %d aborted %d", answered, aborted);
    /* core1: one response per request; each unlends its buffer */
    rf_rsp_t s;
    int seen[NB] = { 0 };
    while (rf_mb_rsp_pop(&s)) {
        int i = (int)s.nfc_status;
        CHECK(i >= 0 && i < NB && s.seq == seqs[i], "rsp maps to a request");
        if (i < 0 || i >= NB) continue;
        seen[i]++;
        CHECK((s.rc == RF_RC_ABORTED) == (i < 4), "rc of %d = %d", i, (int)s.rc);
        rf_mb_lend_release(&lend[i], s.seq);
    }
    for (int i = 0; i < NB; i++) {
        CHECK(seen[i] == 1, "request %d answered %d times", i, seen[i]);
        CHECK(lend[i].seq == 0 && rf_mb_lend_free(&lend[i], 0), "buffer %d released", i);
    }
    CHECK(rf_mb_inflight() == 0, "balanced");
    CHECK(!rf_status_busy_derive(&slot), "BUSY drops when the last I2C seq is done");

    /* lend helpers across the wrap */
    rf_mb_lend_t l = { 0 };
    rf_mb_lend(&l, 0xFFFFu);
    CHECK(!rf_mb_lend_free(&l, 0xFFFEu), "not free before done");
    CHECK(rf_mb_lend_free(&l, 0xFFFFu) && rf_mb_lend_free(&l, 1u), "free at/after done (wrap)");
    rf_mb_lend_release(&l, 0xFFFEu);
    CHECK(l.seq == 0xFFFFu, "release by an older rsp keeps it");
    rf_mb_lend_release(&l, 2u);
    CHECK(l.seq == 0, "release by a newer rsp across the wrap");
    rf_mb_lend(&l, 7);
    memset(&slot, 0, sizeof slot);
    slot.seq_done[RF_SRC_UART] = 6;
    CHECK(!rf_status_lend_free(&slot, RF_SRC_UART, &l), "slot lend check: lent");
    slot.seq_done[RF_SRC_UART] = 7;
    CHECK(rf_status_lend_free(&slot, RF_SRC_UART, &l), "slot lend check: done");
    CHECK(!rf_status_lend_free(&slot, RF_SRC_I2C, &l), "per source");
}

static void test_status_rules(void)
{
    rf_status_slot_t s;
    memset(&s, 0, sizeof s);
    CHECK(!rf_status_busy_derive(&s) && rf_status_i2c_quiet(&s), "idle");
    s.nfc_status = 0x0001;
    CHECK(rf_status_nfc_read(&s) == 0x0001, "no BUSY");
    s.i2c_posted = 3; s.seq_done[RF_SRC_I2C] = 2;
    CHECK(rf_status_busy_derive(&s) && !rf_status_i2c_quiet(&s) && rf_status_nfc_read(&s) == 0x8001,
          "posted != done -> BUSY");
    s.seq_done[RF_SRC_UART] = 3;
    CHECK(rf_status_busy_derive(&s), "other sources never satisfy I2C");
    s.seq_done[RF_SRC_I2C] = 3;
    CHECK(!rf_status_busy_derive(&s) && rf_status_i2c_quiet(&s), "done");
    s.busy_hold = 1;
    CHECK(rf_status_busy_derive(&s) && rf_status_i2c_quiet(&s), "sniff hold");
    s.busy_hold = 0; s.busy_early = 1;
    CHECK(rf_status_busy_derive(&s), "early");
    s.busy_early = 0;
    s.nfc_status = 0x8040;   /* a stored BUSY bit never leaks */
    CHECK(rf_status_nfc_read(&s) == 0x0040, "BUSY is derived, not stored");
    /* wrap: posted 1 after 65535 done */
    s.i2c_posted = 1; s.seq_done[RF_SRC_I2C] = 0xFFFFu;
    CHECK(rf_status_busy_derive(&s), "busy across the wrap");
    CHECK(rf_seq_ge(1, 0xFFFFu) && rf_seq_gt(1, 0xFFFFu) && !rf_seq_gt(5, 5) && rf_seq_ge(5, 5) &&
          rf_seq_ge(0x7FFEu, 0xFFFFu) && !rf_seq_ge(0xFFFFu, 0x7FFEu), "seq compares");
}

/* ------------------------------------------------------------------ pthread SPSC stress */
#define ST_SRCS 3u
#define ST_Q    64u    /* > RF_MB_RSP_DEPTH: per-lane expected-response queue (core1 side) */

typedef struct {
    uint64_t n;
    /* core0 thread results */
    uint64_t c0_popped, c0_aborted, c0_bad, c0_rsp_fail, c0_max_rsp;
    /* core1 thread results */
    uint64_t c1_pushed, c1_refused, c1_rsp, c1_bad, c1_max_inflight, c1_aborted_seen;
    _Atomic uint16_t raised[ST_SRCS];   /* the abort values core1 raised (monotonic) */
} stress_t;

static stress_t g_st;

static uint32_t st_hash(uint32_t i) { return i * 2654435761u ^ 0x5A5A1234u; }

static void *core0_thread(void *arg)
{
    (void)arg;
    uint64_t next_i[RF_LANE_N] = { 0, 0 };
    bool have[RF_LANE_N] = { false, false };
    uint32_t spins = 0;
    rf_req_t q;
    while (g_st.c0_popped < g_st.n) {
        if (!rf_mb_req_pop(&q)) {
            if (++spins > 256u) { spins = 0; sched_yield(); }
            continue;
        }
        spins = 0;
        g_st.c0_popped++;
        uint32_t i = q.a[0];
        rf_lane_t l = rf_mb_lane_for_op(q.op);
        if (q.a[1] != ~i || q.a[2] != st_hash(i) || q.p != (void *)(uintptr_t)(i * 4u + 4u) ||
            q.src >= ST_SRCS || (uint16_t)(q.seq) == 0u || (have[l] && i <= next_i[l]))
            g_st.c0_bad++;
        have[l] = true;
        next_i[l] = i;
        bool ab = rf_mb_req_aborted(&q);
        if (ab) g_st.c0_aborted++;
        rf_rsp_t s;
        s.op = q.op; s.src = q.src; s.seq = q.seq;
        s.nfc_status = (uint16_t)i; s.rx_len = (uint16_t)(i >> 16); s.rc = ab ? RF_RC_ABORTED : RF_RC_OK;
        if (!rf_mb_rsp_push(&s)) g_st.c0_rsp_fail++;
        uint32_t c = rf_mb_rsp_count();
        if (c > g_st.c0_max_rsp) g_st.c0_max_rsp = c;
    }
    return NULL;
}

typedef struct { uint32_t i[ST_Q]; uint16_t seq[ST_Q]; uint8_t src[ST_Q]; uint32_t head, tail; } expq_t;

static void core1_take_rsp(expq_t *eq, const rf_rsp_t *s)
{
    rf_lane_t l = rf_mb_lane_for_op(s->op);
    expq_t *e = &eq[l];
    if (e->head == e->tail) { g_st.c1_bad++; return; }
    uint32_t k = e->tail++ % ST_Q;
    uint32_t i = e->i[k];
    if (s->seq != e->seq[k] || s->src != e->src[k] || s->nfc_status != (uint16_t)i ||
        s->rx_len != (uint16_t)(i >> 16))
        g_st.c1_bad++;
    if (s->rc == RF_RC_ABORTED) {
        g_st.c1_aborted_seen++;
        /* aborted => request lane, and covered by a raise core1 really made */
        uint16_t r = atomic_load(&g_st.raised[s->src]);
        if (l != RF_LANE_REQ || r == 0u || !rf_seq_ge(r, s->seq)) g_st.c1_bad++;
    } else if (s->rc != RF_RC_OK) {
        g_st.c1_bad++;
    }
    g_st.c1_rsp++;
}

static void *core1_thread(void *arg)
{
    (void)arg;
    static expq_t eq[RF_LANE_N];
    memset(eq, 0, sizeof eq);
    uint32_t rng = 0x2040u;
    uint32_t spins = 0;
    rf_rsp_t s;
    for (uint64_t n = 0; n < g_st.n; n++) {
        uint32_t i = (uint32_t)n;
        rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
        rf_lane_t l = (rng & 3u) == 0u ? RF_LANE_FLASH : RF_LANE_REQ;   /* 1/4 flash */
        rf_src_t src = (rf_src_t)((rng >> 8) % ST_SRCS);
        uint16_t seq = rf_mb_next_seq(src);
        rf_req_t q;
        q.op = l == RF_LANE_FLASH ? RF_OP_FAT_FLUSH : RF_OP_XFER;
        q.src = (uint8_t)src; q.seq = seq;
        q.a[0] = i; q.a[1] = ~i; q.a[2] = st_hash(i);
        q.p = (void *)(uintptr_t)(i * 4u + 4u);
        expq_t *e = &eq[l];
        uint32_t k = e->head % ST_Q;
        e->i[k] = i; e->seq[k] = seq; e->src[k] = (uint8_t)src;
        e->head++;
        while (!rf_mb_req_push(l, &q)) {
            g_st.c1_refused++;
            if (rf_mb_rsp_pop(&s)) { core1_take_rsp(eq, &s); spins = 0; }
            else if (++spins > 256u) { spins = 0; sched_yield(); }
        }
        g_st.c1_pushed++;
        uint32_t inf = rf_mb_inflight();
        if (inf > g_st.c1_max_inflight) g_st.c1_max_inflight = inf;
        /* now and then: an abort of this source up to an earlier seq (ACK-abort / Mode write) */
        if ((rng >> 20) % 97u == 0u) {
            uint16_t a = (uint16_t)(seq - 1u - ((rng >> 12) & 3u));
            if (a != 0u) {
                rf_mb_abort_upto(src, a);
                uint16_t cur = atomic_load(&g_st.raised[src]);
                if (cur == 0u || rf_seq_gt(a, cur)) atomic_store(&g_st.raised[src], a);
            }
        }
        while (rf_mb_rsp_pop(&s)) core1_take_rsp(eq, &s);
    }
    while (g_st.c1_rsp < g_st.n) {
        if (rf_mb_rsp_pop(&s)) { core1_take_rsp(eq, &s); spins = 0; }
        else if (++spins > 256u) { spins = 0; sched_yield(); }
    }
    if (eq[0].head != eq[0].tail || eq[1].head != eq[1].tail) g_st.c1_bad++;
    return NULL;
}

static void test_stress(void)
{
    uint64_t n = 10000000u;
    const char *e = getenv("RF_MB_STRESS_N");
    if (e && *e) n = strtoull(e, NULL, 0);
    rf_mb_init();
    memset(&g_st, 0, sizeof g_st);
    g_st.n = n;
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    pthread_t a, b;
    CHECK(pthread_create(&a, NULL, core0_thread, NULL) == 0, "core0 thread");
    CHECK(pthread_create(&b, NULL, core1_thread, NULL) == 0, "core1 thread");
    pthread_join(b, NULL);
    pthread_join(a, NULL);
    clock_gettime(CLOCK_MONOTONIC, &t1);
    double dt = (double)(t1.tv_sec - t0.tv_sec) + (double)(t1.tv_nsec - t0.tv_nsec) * 1e-9;
    CHECK(g_st.c0_popped == n && g_st.c1_pushed == n && g_st.c1_rsp == n, "balance: pushed %llu popped %llu "
          "answered %llu of %llu", (unsigned long long)g_st.c1_pushed, (unsigned long long)g_st.c0_popped,
          (unsigned long long)g_st.c1_rsp, (unsigned long long)n);
    CHECK(g_st.c0_bad == 0 && g_st.c1_bad == 0, "corrupt/out-of-order: core0 %llu core1 %llu",
          (unsigned long long)g_st.c0_bad, (unsigned long long)g_st.c1_bad);
    CHECK(g_st.c0_rsp_fail == 0, "rsp push failed %llu times", (unsigned long long)g_st.c0_rsp_fail);
    CHECK(g_st.c0_max_rsp <= RF_MB_RSP_DEPTH && g_st.c1_max_inflight <= RF_MB_RSP_DEPTH,
          "depth: rsp %llu inflight %llu", (unsigned long long)g_st.c0_max_rsp,
          (unsigned long long)g_st.c1_max_inflight);
    CHECK(g_st.c0_aborted == g_st.c1_aborted_seen, "aborted %llu answered-aborted %llu",
          (unsigned long long)g_st.c0_aborted, (unsigned long long)g_st.c1_aborted_seen);
    CHECK(rf_mb_inflight() == 0 && rf_mb_rsp_count() == 0 && rf_mb_req_count(RF_LANE_REQ) == 0 &&
          rf_mb_req_count(RF_LANE_FLASH) == 0, "empty at the end");
    printf("test_mailbox: stress %llu msgs in %.2f s (lane-full/credit refusals %llu, aborted %llu, max rsp %llu)\n",
           (unsigned long long)n, dt, (unsigned long long)g_st.c1_refused, (unsigned long long)g_st.c0_aborted,
           (unsigned long long)g_st.c0_max_rsp);
}

int main(void)
{
    test_layout();
    test_two_lanes();
    test_full_and_credit();
    test_abort();
    test_always_response_and_lending();
    test_status_rules();
    drain_all();
    test_stress();
    printf("test_mailbox: %d checks, %d failures\n", g_checks, g_fail);
    return g_fail ? EXIT_FAILURE : EXIT_SUCCESS;
}

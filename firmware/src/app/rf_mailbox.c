// SPDX-License-Identifier: MIT
/* Cross-core mailboxes (docs/m3-design.md §3.1). Pure: no SDK headers; see rf_mailbox.h for the
 * ring algorithm and the porting macros. The instance lives in .bss (SRAM). */
#include "rf_mailbox.h"

typedef struct {
    rf_mb_req_ring_t req[RF_LANE_N];      /* core1 -> core0; [RF_LANE_FLASH] popped first */
    rf_mb_rsp_ring_t rsp;                 /* core0 -> core1 */
    volatile uint32_t req_pushed;         /* core1 (thread + ISR, under IRQ save) */
    volatile uint32_t rsp_popped;         /* core1 thread */
    volatile uint16_t abort_upto[RF_SRC_N];   /* core1-written, core0-read */
    uint16_t seq[RF_SRC_N];               /* core1: last issued per source */
    /* S1 review fix (long-lived holds, §15.7): issue index of the newest seq (1 = the first seq ever
     * issued; never wraps in practice: 2^32 requests) and the highest issue index ever covered by a
     * raise. Both core1-written (under IRQ save), core0-read (aligned 32-bit, atomic). */
    volatile uint32_t issued[RF_SRC_N];
    volatile uint32_t abort_idx[RF_SRC_N];
} rf_mb_t;

static rf_mb_t rf_mb;

void rf_mb_init(void)
{
    for (uint32_t l = 0; l < RF_LANE_N; l++) {
        rf_mb.req[l].head = 0u;
        rf_mb.req[l].tail = 0u;
    }
    rf_mb.rsp.head = 0u;
    rf_mb.rsp.tail = 0u;
    rf_mb.req_pushed = 0u;
    rf_mb.rsp_popped = 0u;
    for (uint32_t s = 0; s < RF_SRC_N; s++) {
        rf_mb.abort_upto[s] = 0u;
        rf_mb.seq[s] = 0u;
        rf_mb.issued[s] = 0u;
        rf_mb.abort_idx[s] = 0u;
    }
    RF_MB_BARRIER();
}

bool RF_RAMFUNC(rf_mb_req_push)(rf_lane_t l, const rf_req_t *rq)
{
    bool ok = false;
    if ((uint32_t)l >= RF_LANE_N) return false;
    uint32_t irq = RF_MB_IRQ_SAVE();
    /* In-flight credit: every pushed request will produce exactly one response, so at most
     * RF_MB_RSP_DEPTH may be outstanding (pushed, response not yet popped) for core0's response push
     * never to find the ring full. */
    if ((uint32_t)(rf_mb.req_pushed - rf_mb.rsp_popped) < RF_MB_RSP_DEPTH &&
        rf_mb_req_ring_put(&rf_mb.req[l], rq)) {
        rf_mb.req_pushed = rf_mb.req_pushed + 1u;
        ok = true;
    }
    RF_MB_IRQ_RESTORE(irq);
    return ok;
}

bool rf_mb_req_pop(rf_req_t *rq)
{
    if (rf_mb_req_ring_get(&rf_mb.req[RF_LANE_FLASH], rq)) return true;
    return rf_mb_req_ring_get(&rf_mb.req[RF_LANE_REQ], rq);
}

bool rf_mb_rsp_push(const rf_rsp_t *rs)
{
    bool ok = rf_mb_rsp_ring_put(&rf_mb.rsp, rs);
    RF_MB_ASSERT(ok);   /* the in-flight credit makes a full response ring impossible */
    return ok;
}

bool rf_mb_rsp_pop(rf_rsp_t *rs)
{
    if (!rf_mb_rsp_ring_get(&rf_mb.rsp, rs)) return false;
    rf_mb.rsp_popped = rf_mb.rsp_popped + 1u;
    return true;
}

/* Issue index of the newest issue of the 16-bit seq x at or before index c whose seq is n (n = the seq
 * of index c; seqs run 1..65535, 0 skipped, period 65535). x == 0 is "the seq before 1" = 65535 (what
 * an RM_AB_PREV of seq 1 raises). 0 = never issued. No division: core1 calls it from SRAM (ISR). */
static uint32_t RF_RAMFUNC(mb_idx_of_)(uint32_t c, uint16_t n, uint16_t x)
{
    if (x == 0u) x = 0xFFFFu;
    const uint32_t d = n >= x ? (uint32_t)(n - x) : (uint32_t)n + 0xFFFFu - (uint32_t)x;
    return d >= c ? 0u : c - d;
}

void RF_RAMFUNC(rf_mb_abort_upto)(rf_src_t s, uint16_t seq)
{
    if ((uint32_t)s >= RF_SRC_N) return;
    uint32_t irq = RF_MB_IRQ_SAVE();
    bool changed = false;
    if (rf_seq_gt(seq, rf_mb.abort_upto[s])) {
        RF_MB_BARRIER();
        rf_mb.abort_upto[s] = seq;
        changed = true;
    }
    /* the raise in issue-index form (most recent issue of that seq): checked by rf_mb_abort_check_idx,
     * so a raise of an old seq still covers a hold that old, and the window drag never reaches it */
    const uint32_t i = mb_idx_of_(rf_mb.issued[s], rf_mb.seq[s], seq);
    if (i > rf_mb.abort_idx[s]) {
        RF_MB_BARRIER();
        rf_mb.abort_idx[s] = i;
        changed = true;
    }
    RF_MB_IRQ_RESTORE(irq);
    /* SEV also wakes its sender. Repeating the same abort on every retry of
     * a held I2C trigger would make core1's WFE return immediately forever. */
    if (changed) RF_MB_SEV();
}

uint32_t rf_mb_seq_pin(rf_src_t s, uint16_t seq)
{
    if ((uint32_t)s >= RF_SRC_N) return 0u;
    const uint32_t c = rf_mb.issued[s];   /* one atomic read; the seq of index c follows from it */
    if (c == 0u) return 0u;
    const uint16_t n = (uint16_t)((c - 1u) % 0xFFFFu + 1u);
    return mb_idx_of_(c, n, seq);
}

bool rf_mb_abort_check_idx(rf_src_t s, uint32_t idx)
{
    if ((uint32_t)s >= RF_SRC_N || idx == 0u) return false;
    return rf_mb.abort_idx[s] >= idx;
}

bool rf_mb_abort_check(rf_src_t s, uint16_t seq)
{
    if ((uint32_t)s >= RF_SRC_N) return false;
    return rf_seq_ge(rf_mb.abort_upto[s], seq);
}

bool rf_mb_req_aborted(const rf_req_t *rq)
{
    return rf_mb_lane_for_op(rq->op) == RF_LANE_REQ && rf_mb_abort_check((rf_src_t)rq->src, rq->seq);
}

uint16_t RF_RAMFUNC(rf_mb_next_seq)(rf_src_t s)
{
    if ((uint32_t)s >= RF_SRC_N) return 0u;
    uint32_t irq = RF_MB_IRQ_SAVE();
    uint16_t n = (uint16_t)(rf_mb.seq[s] + 1u);
    if (n == 0u) n = 1u;
    rf_mb.seq[s] = n;
    rf_mb.issued[s] = rf_mb.issued[s] + 1u;
    /* Keep abort_upto within RF_MB_ABORT_WINDOW behind the newest seq. abort_upto never exceeds the
     * last issued seq, so (n - abort_upto) is in [1, 65535]; above the window the raise is stale and
     * is dragged to n - window, which aborts nothing live (at most 2 x REQ_DEPTH + 1 outstanding). */
    uint16_t a = rf_mb.abort_upto[s];
    if ((uint16_t)(n - a) > RF_MB_ABORT_WINDOW) rf_mb.abort_upto[s] = (uint16_t)(n - RF_MB_ABORT_WINDOW);
    RF_MB_IRQ_RESTORE(irq);
    return n;
}

uint32_t rf_mb_req_count(rf_lane_t l)
{
    if ((uint32_t)l >= RF_LANE_N) return 0u;
    return rf_mb_req_ring_count(&rf_mb.req[l]);
}

uint32_t rf_mb_rsp_count(void)
{
    return rf_mb_rsp_ring_count(&rf_mb.rsp);
}

uint32_t rf_mb_inflight(void)
{
    return rf_mb.req_pushed - rf_mb.rsp_popped;
}

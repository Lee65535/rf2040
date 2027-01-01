// SPDX-License-Identifier: MIT
/* Cross-core mailboxes and the status-slot types (docs/m3-design.md §3.1, §3.2; module map §1.1,
 * M3-S1 "ring logic pure"). Pure C: no SDK headers, builds for host gcc (tests/host/test_mailbox.c,
 * pthread stress) and for arm-none-eabi-gcc -mcpu=cortex-m0plus.
 *
 * Roles (L1): core1 (host side) pushes requests and pops responses; core0 (RF + dispatcher + flash)
 * pops requests and pushes responses. Each ring is single-producer / single-consumer across the two
 * cores. The request rings may be pushed from core1's thread AND its ISRs: rf_mb_req_push saves and
 * disables IRQs around the slot claim, so the two core1 producers never interleave (one producer per
 * ring as seen from core0).
 *
 * Ring algorithm (§3.1), static inline over { volatile uint32_t head, tail; T slot[N]; } with
 * free-running 32-bit indices (N a power of 2; count = head - tail):
 *   push: load tail; full? -> false; BARRIER (acquire: the slot store cannot move above the tail load
 *         that freed it; P0 addition, see §15.1); copy the slot; BARRIER; store head + 1; SEV.
 *   pop:  load head; empty? -> false; BARRIER; copy the slot out; BARRIER; store tail + 1.
 * Slot copies are field by field between barriers (no struct assignment, so no memcpy call can
 * appear: the push is RF_RAMFUNC-safe on the firmware build).
 *
 * Porting macros (each overridable with -D or a #define before this header):
 *   RF_MB_BARRIER()        target: `dmb` (+ compiler barrier; what CMSIS __DMB() emits)
 *                          host:   atomic_thread_fence(memory_order_seq_cst)
 *   RF_MB_SEV()            target: `sev`;            host: no-op
 *   RF_MB_IRQ_SAVE()       target: PRIMASK save + `cpsid i`;  host: 0
 *   RF_MB_IRQ_RESTORE(s)   target: PRIMASK restore;  host: no-op
 *   RF_MB_ASSERT(c)        target: no-op;            host: assert(c)
 * "target" = __arm__ (the firmware and the cross-compile check); everything else is "host". The
 * same ring code runs on both, only these five macros differ.
 *
 * Sequence numbers are uint16_t per source and compared wrap-safe ((int16_t)(a - b)); 0 is never
 * issued (rf_mb_next_seq skips it), so 0 can mean "none" (rf_mb_lend_t). */
#ifndef RF_MAILBOX_H
#define RF_MAILBOX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "rf_types.h"   /* RF_RAMFUNC */

/* ---------------------------------------------------------------- porting macros */
#if defined(__arm__)
#ifndef RF_MB_BARRIER
#define RF_MB_BARRIER() __asm volatile("dmb" ::: "memory")
#endif
#ifndef RF_MB_SEV
#define RF_MB_SEV() __asm volatile("sev" ::: "memory")
#endif
#ifndef RF_MB_IRQ_SAVE
static inline uint32_t rf_mb_irq_save_(void)
{
    uint32_t m;
    __asm volatile("mrs %0, primask\n\tcpsid i" : "=r"(m) :: "memory");
    return m;
}
static inline void rf_mb_irq_restore_(uint32_t m)
{
    __asm volatile("msr primask, %0" :: "r"(m) : "memory");
}
#define RF_MB_IRQ_SAVE() rf_mb_irq_save_()
#define RF_MB_IRQ_RESTORE(s) rf_mb_irq_restore_(s)
#endif
#ifndef RF_MB_ASSERT
#define RF_MB_ASSERT(c) ((void)0)
#endif
#else /* host */
#include <stdatomic.h>
#ifndef RF_MB_BARRIER
#define RF_MB_BARRIER() atomic_thread_fence(memory_order_seq_cst)
#endif
#ifndef RF_MB_SEV
#define RF_MB_SEV() ((void)0)
#endif
#ifndef RF_MB_IRQ_SAVE
#define RF_MB_IRQ_SAVE() 0u
#define RF_MB_IRQ_RESTORE(s) ((void)(s))
#endif
#ifndef RF_MB_ASSERT
#include <assert.h>
#define RF_MB_ASSERT(c) assert(c)
#endif
#endif

/* ---------------------------------------------------------------- types (§3.1) */
#define RF_MB_REQ_DEPTH 8u            /* power of 2; per lane */
#define RF_MB_RSP_DEPTH 32u           /* >= 2 lanes x REQ_DEPTH + 1 executing: core0 never finds it full */
_Static_assert((RF_MB_REQ_DEPTH & (RF_MB_REQ_DEPTH - 1u)) == 0u, "REQ depth: power of 2");
_Static_assert((RF_MB_RSP_DEPTH & (RF_MB_RSP_DEPTH - 1u)) == 0u, "RSP depth: power of 2");
_Static_assert(RF_MB_RSP_DEPTH >= 2u * RF_MB_REQ_DEPTH + 1u, "RSP depth rule (§3.1)");

typedef enum { RF_SRC_I2C = 0, RF_SRC_UART = 1, RF_SRC_CDC = 2, RF_SRC_BOOT = 3, RF_SRC_N = 4 } rf_src_t;
typedef enum { RF_LANE_FLASH = 0, RF_LANE_REQ = 1 } rf_lane_t;   /* flash ops: priority lane */
#define RF_LANE_N 2u
/* FIELD off from a disconnected PN532 transport is conditional. An
 * explicit RFOn write is unconditional and leaves a[2] zero. */
#define RF_FIELD_PN532_CLOSE 1u
#define RF_TAG_PN532_CLOSE   1u  /* TAG_STOP a[2]: leave I2C target tunnel, publish a[0] if nonzero */

typedef enum {
    RF_OP_NONE = 0,
    RF_OP_NOP,            /* a[0] NFCStatus to publish, a[1] RxLen: a local completion ordered behind
                             outstanding I2C work (§3.2) */
    RF_OP_FIELD,          /* a[0] 0 off | 1 on; a[1] rf_rd_proto_t; a[2] RF_FIELD_PN532_CLOSE or 0 */
    RF_OP_XFER,           /* p = rf_xfer_job_t (core1 buffers, lent) */
    RF_OP_MF1,            /* p = rf_mf1_job_t (regmap Mode 0x0300 data port, lent) */
    RF_OP_PN532,          /* p = rf_pn532_job_t (PN532 body in/out + the whole pn532_t, lent) */
    RF_OP_TAG_START,      /* a[0] Mode, a[1] RFConfig, a[2] TagAddr; p = staging (lent) */
    RF_OP_TAG_STOP,       /* a[1] session seq or zero for unconditional stop; a[2] RF_TAG_PN532_CLOSE */
    RF_OP_RESET,          /* Mode 0x0000: tag stop + field off */
    RF_OP_SLOT_LOAD,      /* a[0] TagAddr; p = staging (lent) */
    RF_OP_SLOT_PROGRAM,   /* flash lane; a[0] TagAddr; p = staging (lent) */
    RF_OP_FILE_PROGRAM,   /* flash lane; a[0] Mode, a[1] record index; p = staging (lent): FILE-mode
                             EpWrite 1 (§7.3) */
    RF_OP_FAT_FLUSH,      /* flash lane; a[0] 4 KB sector index 0..31 of the volume; p = one MSC cache
                             buffer (lent) */
    RF_OP_FAT_FORMAT,     /* flash lane */
    RF_OP_SETTINGS_SAVE,  /* flash lane; p = rf_settings_t (lent) */
    RF_OP_STORE_BOOT,     /* flash lane, RF_SRC_BOOT: journal replay, stale-log erase, FAT check/format */
    RF_OP_SNIFF_START,    /* a[0] shortcut 0x0005 | 0x0006, a[1] TagAddr */
    RF_OP_SNIFF_STOP,     /* a[0] shortcut 0x0007 | 0x0008 */
    RF_OP_SNIFF_FETCH,    /* p = rx buffer (lent), a[0] max bytes: rf_sniff_rec_get on core0 (§8.3) */
    RF_OP_STATS,          /* M3-S7c /stats: p = rf_stats_c0_t (lent), a[0] its size: core0 copies its own
                             counters (rf_hook_stats_c0, rf_stats.h); rc = bytes; no RF effect */
    RF_OP_AIME,           /* optional CDC reader: p = rf_aime_job_t (lent), NULL closes the session */
    RF_OP_READER,         /* optional CDC console `reader` commands (docs/reader-console.md): p = reader_job_t
                             (lent), one step per request (reader_cmd_step); NULL closes the session
                             (reader_cmd_close; rx_len 1 = it was open). RF_SRC_CDC only, else rejected */
    RF_OP_N
} rf_op_t;

typedef struct { uint8_t op; uint8_t src; uint16_t seq; uint32_t a[3]; void *p; } rf_req_t;
typedef enum { RF_RC_OK = 0, RF_RC_ABORTED = -1, RF_RC_REJECTED = -2 } rf_rc_t;   /* rc < 0: no host reply */
typedef struct { uint8_t op; uint8_t src; uint16_t seq; uint16_t nfc_status; uint16_t rx_len;
                 int32_t rc; } rf_rsp_t;

/* 20 B on the target (32-bit pointer); 16 + pointer anywhere. */
_Static_assert(sizeof(rf_req_t) == 16u + sizeof(void *), "rf_req_t layout");
#if defined(__arm__)
_Static_assert(sizeof(rf_req_t) == 20u, "rf_req_t is 20 B on the target");
#endif
_Static_assert(sizeof(rf_rsp_t) == 12u, "rf_rsp_t is 12 B");
_Static_assert(RF_OP_N <= 256, "op fits rf_req_t.op");
_Static_assert(RF_SRC_N <= 256, "src fits rf_req_t.src");

struct pn532;   /* pn532_t (src/host/pn532_cmd.h, M3-S4) */

typedef struct {                  /* RF_OP_MF1 (§5.9); lives in rm_t, lent with the data port */
    const uint8_t *in; uint16_t n;            /* data port bytes (command layout §5.9) */
    uint8_t *out; uint16_t out_max;           /* data port RX buffer */
} rf_mf1_job_t;

typedef struct {                  /* RF_OP_PN532; one per transport, lent with its pn532_t (§6.2) */
    struct pn532 *pn;                         /* the transport's pn532_t: core0 owns it while lent */
    const uint8_t *in; uint16_t n;            /* D4 cmd params */
    uint8_t *out; uint16_t out_max;           /* D5 cmd+1 ... */
    uint32_t attempt;                         /* continuation state (§3.3), core0-written */
} rf_pn532_job_t;

/* ---------------------------------------------------------------- wrap-safe sequence compare */
static inline bool rf_seq_ge(uint16_t a, uint16_t b) { return (int16_t)(uint16_t)(a - b) >= 0; }
static inline bool rf_seq_gt(uint16_t a, uint16_t b) { return (int16_t)(uint16_t)(a - b) > 0; }

/* Lane of an op (§3.1 "Two request lanes"): the six flash ops go to the priority lane. */
static inline rf_lane_t rf_mb_lane_for_op(uint8_t op)
{
    switch (op) {
    case RF_OP_SLOT_PROGRAM: case RF_OP_FILE_PROGRAM: case RF_OP_FAT_FLUSH:
    case RF_OP_FAT_FORMAT: case RF_OP_SETTINGS_SAVE: case RF_OP_STORE_BOOT:
        return RF_LANE_FLASH;
    default:
        return RF_LANE_REQ;
    }
}

/* ---------------------------------------------------------------- SPSC rings (static inline) */
static inline void rf_mb_req_copy_(rf_req_t *d, const rf_req_t *s)
{
    d->op = s->op; d->src = s->src; d->seq = s->seq;
    d->a[0] = s->a[0]; d->a[1] = s->a[1]; d->a[2] = s->a[2];
    d->p = s->p;
}
static inline void rf_mb_rsp_copy_(rf_rsp_t *d, const rf_rsp_t *s)
{
    d->op = s->op; d->src = s->src; d->seq = s->seq;
    d->nfc_status = s->nfc_status; d->rx_len = s->rx_len; d->rc = s->rc;
}

/* RF_MB_RING_DEFINE(name, T, N, copy): type name##_t and name##_put / _get / _count. The caller
 * guarantees one producer and one consumer (the IRQ save for core1's two producers sits in
 * rf_mb_req_push, not here). */
#define RF_MB_RING_DEFINE(name, T, N, copy)                                                         \
    typedef struct { volatile uint32_t head, tail; T slot[N]; } name##_t;                           \
    static inline uint32_t name##_count(const name##_t *r) { return r->head - r->tail; }           \
    static inline bool name##_put(name##_t *r, const T *v)                                          \
    {                                                                                               \
        uint32_t h = r->head;                                                                       \
        if ((uint32_t)(h - r->tail) >= (N)) return false;                                           \
        RF_MB_BARRIER();                                                                            \
        copy(&r->slot[h & ((N) - 1u)], v);                                                          \
        RF_MB_BARRIER();                                                                            \
        r->head = h + 1u;                                                                           \
        RF_MB_SEV();                                                                                \
        return true;                                                                                \
    }                                                                                               \
    static inline bool name##_get(name##_t *r, T *v)                                                \
    {                                                                                               \
        uint32_t t = r->tail;                                                                       \
        if (r->head == t) return false;                                                             \
        RF_MB_BARRIER();                                                                            \
        copy(v, &r->slot[t & ((N) - 1u)]);                                                          \
        RF_MB_BARRIER();                                                                            \
        r->tail = t + 1u;                                                                           \
        return true;                                                                                \
    }

RF_MB_RING_DEFINE(rf_mb_req_ring, rf_req_t, RF_MB_REQ_DEPTH, rf_mb_req_copy_)
RF_MB_RING_DEFINE(rf_mb_rsp_ring, rf_rsp_t, RF_MB_RSP_DEPTH, rf_mb_rsp_copy_)

/* ---------------------------------------------------------------- the mailbox (§3.1) */
void rf_mb_init(void);                        /* core0, before multicore_launch_core1 */

/* core1, thread or ISR (IRQs saved inside): slot copy, barrier, head++, sev. False if that lane is
 * full, or if core1 already has RF_MB_RSP_DEPTH requests whose responses it has not popped yet (the
 * in-flight credit that makes the §3.1 depth rule hold by construction; P0 addition, §15.1). A false
 * return is handled as "lane full" (§3.1 Full lane). */
bool RF_RAMFUNC(rf_mb_req_push)(rf_lane_t l, const rf_req_t *rq);
bool rf_mb_req_pop(rf_req_t *rq);             /* core0 only: the flash lane first, then the request lane */
bool rf_mb_rsp_push(const rf_rsp_t *rs);      /* core0 only; cannot fail by the credit rule (asserts) */
bool rf_mb_rsp_pop(rf_rsp_t *rs);             /* core1 thread only */

/* core1: abort every request of source s with seq <= seq (monotonic: a lower value is ignored;
 * never cleared). */
void RF_RAMFUNC(rf_mb_abort_upto)(rf_src_t s, uint16_t seq);
/* core0: true if (int16_t)(abort_upto[s] - seq) >= 0; checked between chunks and attempts. Flash-lane
 * requests ignore aborts: use rf_mb_req_aborted() for a popped request. */
bool rf_mb_abort_check(rf_src_t s, uint16_t seq);
bool rf_mb_req_aborted(const rf_req_t *rq);   /* core0: lane REQ && rf_mb_abort_check(src, seq) */

/* Long-lived holds (S1 review fix, §15.7): a tag / sniff session's TAG_START / SNIFF_START and a PN532
 * continuation stay live while same-source requests keep taking seqs (sniff fetches, SLOT_LOAD, ...),
 * so after RF_MB_ABORT_WINDOW of them the window drag of rf_mb_next_seq would move abort_upto past the
 * hold's seq and rf_mb_abort_check would report an abort nobody raised. core0 pins such a request at
 * its start instead: rf_mb_seq_pin maps a recently issued seq (within 65535 issues) to its 32-bit issue
 * index; rf_mb_abort_check_idx is true once a raise covered that index. Every raise is recorded as the
 * issue index of the most recent issue of its seq (so a raise of an old seq still covers a hold that old,
 * e.g. the regmap's TAG_STOP abort of sess_seq), and the window drag does not touch it. */
uint32_t rf_mb_seq_pin(rf_src_t s, uint16_t seq);              /* core0; 0 = never issued */
bool rf_mb_abort_check_idx(rf_src_t s, uint32_t idx);          /* core0: a raise covered idx (idx != 0) */

/* core1: next per-source sequence: 1, 2, ..., 65535, 1, ... (0 is skipped). It also drags a stale
 * abort_upto[s] along so that it never trails the newest seq by more than RF_MB_ABORT_WINDOW: an
 * abort raised once and never again would otherwise compare as "ahead" of seqs 32768 later and
 * abort them (wrap hazard of the monotonic value; P0 addition, §15.1). */
#define RF_MB_ABORT_WINDOW 0x4000u
uint16_t RF_RAMFUNC(rf_mb_next_seq)(rf_src_t s);

uint32_t rf_mb_req_count(rf_lane_t l);        /* either core; a snapshot (diagnostics, tests) */
uint32_t rf_mb_rsp_count(void);
uint32_t rf_mb_inflight(void);                /* core1: requests pushed - responses popped */

/* ---------------------------------------------------------------- lending (§3.1 "Lending") */
/* A buffer named by a request's p is lent to core0 until seq_done[src] >= seq (wrap-safe). The
 * lender keeps one rf_mb_lend_t per buffer; seq 0 = not lent. rf_mb_lend_free is a read-only check
 * (ISR-safe: the I2C ISR uses it before the thread has popped the response); rf_mb_lend_release is
 * called by the thread when it pops the response (rc ABORTED included), so a lend record never goes
 * stale across a seq wrap. */
typedef struct { volatile uint16_t seq; } rf_mb_lend_t;
static inline void rf_mb_lend(rf_mb_lend_t *l, uint16_t seq) { l->seq = seq; }
static inline bool rf_mb_lend_free(const rf_mb_lend_t *l, uint16_t seq_done)
{
    uint16_t s = l->seq;
    return s == 0u || rf_seq_ge(seq_done, s);
}
static inline void rf_mb_lend_release(rf_mb_lend_t *l, uint16_t rsp_seq)
{
    uint16_t s = l->seq;
    if (s != 0u && rf_seq_ge(rsp_seq, s)) l->seq = 0u;
}

/* ---------------------------------------------------------------- status slot (§3.2) */
/* Single source of truth for NFCStatus, RxLen, EpWrite, BUSY. The instance and its spin-locked
 * accessors (rf_status_get / _busy_post / _busy_undo / _busy_early / _done / _clear / _hold / _beat /
 * _idle) are M3-S1 (they need the SDK spin lock); this header gives the layout and the pure rules. */
#define RF_STATUS_BUSY 0x8000u     /* NFCStatus BUSY bit (X_RegPara.h), derived, never stored */

typedef enum {
    RF_C0_IDLE = 0, RF_C0_READER, RF_C0_TAG, RF_C0_SNIFF, RF_C0_FLASH, RF_C0_CONT,
    RF_C0_HOST_READER   /* raw, PN532 or Aime field held outside a console reader session */
} rf_c0_state_t;

typedef struct {
    uint16_t nfc_status;   /* S10 NFCStatus without BUSY; BUSY 0x8000 is derived (below) */
    uint16_t rx_len;       /* S10 RxLen */
    uint8_t  ep_write;     /* S10 EpWrite mirror: 1 while running, 0 when done (Pico_NFC.c:93); 2 stays 2 (§5.8) */
    uint8_t  rx_last_bits; /* rf2040 ext reg 0x0025 */
    uint8_t  c0_state;     /* rf_c0_state_t */
    uint8_t  pers;         /* rf_pers_kind_t running (rf_pers.h), 0 none */
    uint16_t i2c_posted;   /* last I2C seq core1 posted (core1-written) */
    uint16_t seq_done[RF_SRC_N]; /* last completed seq per source (core0-written) */
    uint8_t  busy_hold;    /* 1 while a sniff session holds BUSY (S11 I2C_Function.c:360-373) */
    uint8_t  busy_early;   /* 1 between a trigger write's first data byte and its STOP (§5.10) */
    uint8_t  c0_idle;      /* 1 while core0 waits in __wfe with both lanes empty (watchdog, §3.4) */
    uint8_t  msc_dirty;    /* core1: MSC cache holds unflushed FAT sectors (§7.1) */
    uint16_t sniff_bytes;  /* records pending (sniff) */
    uint32_t heartbeat0;   /* core0 progress (watchdog, §3.4) */
    uint32_t activity;     /* LED event counters (rf frames, host frames) */
} rf_status_slot_t;
_Static_assert(sizeof(rf_status_slot_t) == 32u, "status slot: 32 B, one critical-section copy");

/* BUSY rule (§3.2): an I2C request outstanding, or a sniff hold, or a trigger write in progress. */
static inline bool rf_status_busy_derive(const rf_status_slot_t *s)
{
    return s->i2c_posted != s->seq_done[RF_SRC_I2C] || s->busy_hold != 0u || s->busy_early != 0u;
}
/* NFCStatus as the host reads it: the stored value with BUSY folded in (rf_status_get). */
static inline uint16_t rf_status_nfc_read(const rf_status_slot_t *s)
{
    return (uint16_t)((s->nfc_status & (uint16_t)~RF_STATUS_BUSY) |
                      (rf_status_busy_derive(s) ? RF_STATUS_BUSY : 0u));
}
/* Local-completion rule (§3.2): publish directly only when nothing I2C is outstanding; otherwise post
 * RF_OP_NOP so the value lands behind the work it followed. */
static inline bool rf_status_i2c_quiet(const rf_status_slot_t *s)
{
    return s->i2c_posted == s->seq_done[RF_SRC_I2C];
}
/* Lent-buffer check against the slot (§3.1): free once seq_done[src] >= lent seq. */
static inline bool rf_status_lend_free(const rf_status_slot_t *s, rf_src_t src, const rf_mb_lend_t *l)
{
    return rf_mb_lend_free(l, s->seq_done[src]);
}

#endif /* RF_MAILBOX_H */

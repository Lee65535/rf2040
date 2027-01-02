// SPDX-License-Identifier: MIT
/* S10 I2C register file engine (docs/m3-design.md §5.1-§5.4, §5.7-§5.10). Pure; see regmap.h for the
 * two halves, the status-slot hooks and the deviations. Register addresses and values per
 * X_I2C.h / X_RegPara.h / X_Ver.h (MIT, (c) 2026 MCUer); no S10/S11 code is reproduced. */
#include "regmap.h"

#include "nfcstatus.h"
#include "pn532_cmd.h"
#include "rf_ratio.h"    /* RF_SYS_PER_FC (version string) */
#include "sniff14a.h"    /* rf_sniff_mode_built: tag-on is optional in the deferred-mode test */

/* ---------------------------------------------------------------- porting */
/* Thread exclusion (§15.7 S1b decision): the default stays PRIMASK (every core1 IRQ masked, I2C
 * included) for the decode of one transaction. core1's other IRQs (USB 0x80, the 1 ms tick 0xC0) have
 * no sub-10 us deadline, so an I2C-only NVIC mask buys nothing yet; an override stays possible. */
#ifndef RM_THREAD_LOCK
#define RM_THREAD_LOCK() RF_MB_IRQ_SAVE()
#define RM_THREAD_UNLOCK(s) RF_MB_IRQ_RESTORE(s)
#endif
/* LogPort byte source (0x2080): one byte of the core log rings (rf_log_port_byte, RF_RAMFUNC, M3-S1b),
 * 0 when they are empty. */
#ifndef RM_LOGPORT_BYTE
#include "rf_log.h"
#define RM_LOGPORT_BYTE(m) ((void)(m), rf_log_port_byte())
#endif
#define RM_CBARRIER() __asm volatile("" ::: "memory")   /* ISR and thread share core1: compiler only */
#define RM_AI static inline __attribute__((always_inline))

/* store result bits */
#define RM_PUT_EP    0x01u   /* stored the EpWrite byte (0x0029) */
#define RM_PUT_TRUNC 0x02u   /* data port byte beyond 256 */
#define RM_PUT_DROP  0x04u   /* refused: lent buffer */

/* ---------------------------------------------------------------- small always-inline helpers */
RM_AI bool rm_seq_ge_(uint16_t a, uint16_t b) { return (int16_t)(uint16_t)(a - b) >= 0; }
RM_AI bool rm_lend_free_(const rf_mb_lend_t *l, uint16_t done)
{
    uint16_t s = l->seq;
    return s == 0u || rm_seq_ge_(done, s);
}
/* M3-S3: Mode and Shortcut (0x0004 / 0x0014, one bit apart) are tested with one masked compare. Five
 * plain equalities let GCC fold {0x0004, 0x0014, 0x0020} into a bit test whose bitmap (0x10010001)
 * lands in the literal pool of the ISR half, and check_ramfunc --no-flash-data cannot tell that word
 * from an XIP pointer (§15.10). Same set of addresses. */
_Static_assert((RM_A_MODE | 0x0010u) == RM_A_SHORTCUT && (RM_A_MODE & 0x0010u) == 0u, "Mode / Shortcut pair");
RM_AI bool rm_trig_start_(uint16_t a)
{
    return (a & (uint16_t)~0x0010u) == RM_A_MODE || a == RM_A_RFON || a == RM_A_DATA || a == RM_A_SETCTL;
}
RM_AI bool rm_in_window_(uint32_t a) { return a >= RM_WINDOW && a < RM_WINDOW + RM_WINDOW_LEN; }
RM_AI bool rm_in_set_(uint32_t a) { return a >= RM_A_SET && a < RM_A_SET + RM_SET_LEN; }

/* ---------------------------------------------------------------- ISR half (RAM) */
static void RF_RAMFUNC(rm_snapshot_)(rm_snap_t *s, uint16_t *done)
{
    rf_status_slot_t sl;
    rf_status_get(&sl);
    bool busy = sl.i2c_posted != sl.seq_done[RF_SRC_I2C] || sl.busy_hold != 0u || sl.busy_early != 0u;
    s->st = (uint16_t)((sl.nfc_status & 0x7FFFu) | (busy ? 0x8000u : 0u));
    s->rxlen = sl.rx_len;
    s->lastbits = sl.rx_last_bits;
    s->ep = sl.ep_write;
    if (done) *done = sl.seq_done[RF_SRC_I2C];
}

static uint16_t RF_RAMFUNC(rm_seq_done_)(void)
{
    rf_status_slot_t sl;
    rf_status_get(&sl);
    return sl.seq_done[RF_SRC_I2C];
}

/* Store byte i of a write that started at `start` (§5.1 auto-increment rules). The data port does
 * not advance; everything else lands at start + i. RO and unmapped bytes are ignored (G-10). */
static uint8_t RF_RAMFUNC(rm_store_)(rm_t *m, uint16_t start, uint16_t i, uint8_t b, uint16_t done)
{
    if (start == RM_A_DATA) {
        if (i >= RM_DATA_MAX) return RM_PUT_TRUNC;
        m->tx[i] = b;
        return 0u;
    }
    uint32_t a = (uint32_t)start + i;
    /* the window and the settings shadow are bounded by the region of the start address: a byte past
     * its end is dropped and counted (as data-port excess), never stored into the next region */
    if ((rm_in_window_(start) && !rm_in_window_(a)) || (rm_in_set_(start) && !rm_in_set_(a)))
        return RM_PUT_TRUNC;
    if (a < RM_SYS_LEN) {
        /* 0x0000-0x0003 versions RO; 0x0010-0x0013 NFCStatus (write = clear, decoded by start
         * address) and RxLen RO: not stored */
        if (a >= RM_A_MODE && (a < RM_A_NFCSTATUS || a >= RM_A_SHORTCUT)) m->sys[a] = b;
        return 0u;
    }
    if (a >= RM_A_RFON && a < RM_A_MISC_END) {
        if (a == RM_A_RXLASTBITS) return 0u;              /* rf2040 RO */
        m->misc[a - RM_A_RFON] = b;
        return a == RM_A_EPWRITE ? RM_PUT_EP : 0u;
    }
    if (rm_in_window_(a)) {
        if (!rm_in_window_(start)) return 0u;             /* a write from below the window: ignored */
        if (!rm_lend_free_(&m->lent_win, done)) return RM_PUT_DROP;   /* lent mid-write: per byte */
        if (m->window) m->window[a - RM_WINDOW] = b;
        return 0u;
    }
    if (rm_in_set_(a)) {
        if (!rm_in_set_(start)) return 0u;
        if (!rm_lend_free_(&m->lent_set, done)) return RM_PUT_DROP;
        m->set_shadow[a - RM_A_SET] = b;
        return 0u;
    }
    if (a == RM_A_SETCTL && start == RM_A_SETCTL) m->set_ctl = b;
    return 0u;
}

/* Read byte i of a read that starts at `start`. */
static uint8_t RF_RAMFUNC(rm_load_)(rm_t *m, uint16_t start, uint16_t i, const rm_snap_t *s)
{
    if (start == RM_A_DATA) return i < RM_DATA_MAX ? m->rx[i] : 0u;
    if (start == RM_A_LOGPORT) return RM_LOGPORT_BYTE(m);
    uint32_t a = (uint32_t)start + i;
    if (a < RM_SYS_LEN) {
        if (a >= RM_A_NFCSTATUS && a < RM_A_SHORTCUT) {   /* NFCStatus, RxLen: the snapshot (arith-
                                                           metic, so no switch table appears) */
            uint16_t v = a < RM_A_RXLEN ? s->st : s->rxlen;
            return (uint8_t)((a & 1u) ? (v >> 8) : v);
        }
        return m->sys[a];
    }
    if (a < RM_A_RFON) return 0u;
    if (a < RM_A_MISC_END) {
        if (a == RM_A_RXLASTBITS) return s->lastbits;
        if (a == RM_A_EPWRITE && m->ep_seq != 0u) return s->ep;   /* 1 while running, 0 when done */
        return m->misc[a - RM_A_RFON];
    }
    /* window, shadow and version reads stay inside the region of the start address (0 past it) */
    if (rm_in_window_(a)) return (m->window && rm_in_window_(start)) ? m->window[a - RM_WINDOW] : 0u;
    if (rm_in_set_(a)) return rm_in_set_(start) ? m->set_shadow[a - RM_A_SET] : 0u;
    if (a >= RM_A_VER && a < RM_A_VER + RM_VER_LEN && start >= RM_A_VER) return m->ver[a - RM_A_VER];
    return 0u;
}

/* 16-bit LE value of the register image at a register start address. */
static uint16_t RF_RAMFUNC(rm_image16_)(const rm_t *m, uint16_t a)
{
    if (a + 1u < RM_SYS_LEN) return (uint16_t)(m->sys[a] | ((uint16_t)m->sys[a + 1u] << 8));
    if (a >= RM_A_RFON && a < RM_A_MISC_END) {
        uint16_t v = m->misc[a - RM_A_RFON];
        if (a + 1u < RM_A_MISC_END) v = (uint16_t)(v | ((uint16_t)m->misc[a + 1u - RM_A_RFON] << 8));
        return v;
    }
    if (a == RM_A_SETCTL) return m->set_ctl;
    return 0u;
}

RM_AI void rm_put16_(uint8_t *img, uint16_t a, uint16_t v)
{
    img[a] = (uint8_t)v;
    img[a + 1u] = (uint8_t)(v >> 8);
}

/* X_InitI2cReg (X_I2C.c:138-158) on the image: TagAddr and EpWrite kept. Explicit stores, so no
 * memset call can appear in the RAM function that inlines it. */
RM_AI void rm_reset_regs_locked_(rm_t *m)
{
    rm_put16_(m->sys, RM_A_MODE, RM_MODE_DEFAULT);
    rm_put16_(m->sys, RM_A_RFCONFIG, 0u);
    rm_put16_(m->sys, RM_A_FWI, RM_FWI_DEFAULT);
    rm_put16_(m->sys, RM_A_TXCRCEN, 0u);
    rm_put16_(m->sys, RM_A_RXCRCEN, 0u);
    m->misc[RM_A_RFON - RM_A_RFON] = 0u;                   /* RFOn..Slot */
    m->misc[RM_A_TXLASTBIT - RM_A_RFON] = 0u;
    m->misc[RM_A_THRU - RM_A_RFON] = 0u;
    m->misc[RM_A_EGT - RM_A_RFON] = 0u;
    m->misc[RM_A_SLOT - RM_A_RFON] = 0u;
}

/* Register-image effects of a trigger, applied at its commit, in bus order (§15.3 review fixes): the
 * Mode 0x0000 register reset and the sniff Shortcuts' Mode mirror. The request side is decoded later
 * by the thread (possibly after a wait_flash / lane-full hold); a register the host writes after this
 * commit is never overwritten by that late decode. */
RM_AI void rm_commit_effects_(rm_t *m, uint16_t start, uint16_t v)
{
    if (start == RM_A_MODE) {
        if (v == RM_MODE_DEFAULT) rm_reset_regs_locked_(m);
    } else if (start == RM_A_SHORTCUT) {
        /* Mode := 0x0404 (S11 :362, :370) only for a sniff mode this image builds. An unsupported
         * Shortcut (e.g. tag-on in the deferred-mode regression test) answers 0x0041 and changes
         * nothing (M3-S6 review fix) */
        if (v == RM_SC_TAGOFFSNIFF || (v == RM_SC_TAGONSNIFF && rf_sniff_mode_built(RM_SC_TAGONSNIFF)))
            rm_put16_(m->sys, RM_A_MODE, RM_MODE_SNIFF);
        else if (v == RM_SC_TAGONSNIFF_Q || v == RM_SC_TAGOFFSNIFF_Q)
            rm_put16_(m->sys, RM_A_MODE, RM_MODE_DEFAULT); /* Mode := 0 (S11 :377, :386) */
    }
}

/* Commit one write transaction (bus STOP, implicit STOP, or the tunnel's rm_commit_at). Only
 * actionable transactions enter txq: a trigger start address, NFCStatus (clear) or a write that
 * stored EpWrite. Returns false if txq was full (the transaction is lost and counted). */
static bool RF_RAMFUNC(rm_commit_txn_)(rm_t *m, uint16_t start, uint16_t len, uint16_t flags)
{
    bool act = rm_trig_start_(start) || start == RM_A_NFCSTATUS || (flags & RM_TX_EPWRITE_COVERED);
    if (!act || len == 0u) return true;
    rm_txn_t t;
    t.start = start;
    t.len = len;
    if (start == RM_A_DATA) {
        m->tx_len = len > RM_DATA_MAX ? (uint16_t)RM_DATA_MAX : len;
        t.first_val = (uint16_t)(m->tx[0] | (len > 1u ? (uint32_t)m->tx[1] << 8 : 0u));
    } else {
        t.first_val = rm_image16_(m, start);
    }
    if (flags & RM_TX_EPWRITE_COVERED) flags = (uint16_t)((flags & 0x00FFu) | ((uint16_t)m->misc[9] << 8));
    t.flags = flags;
    uint8_t h = m->txq_head;
    if ((uint8_t)(h - m->txq_tail) >= RM_TXQ_DEPTH) {
        m->lost = m->lost + 1u;
        m->dropped = m->dropped + 1u;
        return false;
    }
    rm_txn_t *d = &m->txq[h & (RM_TXQ_DEPTH - 1u)];
    d->start = t.start; d->len = t.len; d->first_val = t.first_val; d->flags = t.flags;
    if (start == RM_A_DATA) m->tx_hold = 1u;
    rm_commit_effects_(m, start, t.first_val);
    RM_CBARRIER();
    m->txq_head = (uint8_t)(h + 1u);
    return true;
}

static void RF_RAMFUNC(rm_bus_commit_)(rm_t *m)
{
    if (m->phase == 3u && m->wr_drop == 0u) rm_commit_txn_(m, m->wr_start, m->wr_len, m->wr_flags);
    m->phase = 0u;
}

void RF_RAMFUNC(rm_isr_start)(rm_t *m)
{
    m->bus.idx = 0u;
    m->snap_ok = 0u;
}

void RF_RAMFUNC(rm_isr_restart)(rm_t *m)
{
    m->bus.idx = 0u;
    m->snap_ok = 0u;
}

void RF_RAMFUNC(rm_isr_write_byte)(rm_t *m, uint8_t b, bool first)
{
    if (first) {                       /* AH of a new write: an open write is committed first */
        if (m->phase == 2u || m->phase == 3u) rm_bus_commit_(m);
        m->ah = b;
        m->phase = 1u;
        return;
    }
    if (m->phase == 1u) {              /* AL: the start address (big-endian, X_I2C.c:83-91) */
        m->wr_start = (uint16_t)(((uint16_t)m->ah << 8) | b);
        m->bus.addr = m->wr_start;
        m->bus.idx = 0u;
        m->wr_len = 0u;
        m->phase = 2u;
        return;
    }
    if (m->phase == 2u) {              /* first data byte: admission, early BUSY (§5.3, §5.10) */
        uint16_t a = m->wr_start;
        m->wr_drop = 0u;
        m->wr_trig = 0u;
        m->wr_flags = 0u;
        m->wr_done = rm_seq_done_();
        if ((a == RM_A_DATA && (m->tx_hold != 0u || !rm_lend_free_(&m->lent_tx, m->wr_done))) ||
            (rm_in_window_(a) && !rm_lend_free_(&m->lent_win, m->wr_done)) ||
            (rm_in_set_(a) && !rm_lend_free_(&m->lent_set, m->wr_done))) {
            m->wr_drop = 1u;
            m->dropped = m->dropped + 1u;
        } else if (rm_trig_start_(a)) {
            m->wr_trig = 1u;
            m->early = 1u;
            rf_status_busy_early(true);
        }
        m->phase = 3u;
    }
    if (m->phase != 3u) {              /* stray byte (no address) */
        m->dropped = m->dropped + 1u;
        return;
    }
    uint16_t i = m->wr_len;
    if (i != 0xFFFFu) m->wr_len = (uint16_t)(i + 1u);
    if (m->wr_drop != 0u) return;
    uint8_t r = rm_store_(m, m->wr_start, i, b, m->wr_done);
    if (r & RM_PUT_EP) {
        m->wr_flags = (uint8_t)(m->wr_flags | RM_TX_EPWRITE_COVERED);
        if (m->wr_trig == 0u) {        /* a block covering EpWrite is a trigger too (§5.10) */
            m->wr_trig = 1u;
            m->early = 1u;
            rf_status_busy_early(true);
        }
    }
    if ((r & RM_PUT_TRUNC) && !(m->wr_flags & RM_TX_TRUNC)) {
        m->wr_flags = (uint8_t)(m->wr_flags | RM_TX_TRUNC);
        m->dropped = m->dropped + 1u;
    }
}

uint8_t RF_RAMFUNC(rm_isr_read_byte)(rm_t *m)
{
    if (m->phase == 2u || m->phase == 3u) rm_bus_commit_(m);   /* implicit STOP (RD_REQ) */
    if (m->snap_ok == 0u) {
        rm_snapshot_(&m->snap, (uint16_t *)0);
        m->snap_ok = 1u;
    }
    m->phase = 4u;
    uint16_t i = m->bus.idx;
    uint8_t v = rm_load_(m, m->bus.addr, i, &m->snap);
    if (i != 0xFFFFu) m->bus.idx = (uint16_t)(i + 1u);
    return v;
}

void RF_RAMFUNC(rm_isr_stop)(rm_t *m)
{
    if (m->phase == 2u || m->phase == 3u) rm_bus_commit_(m);
    m->phase = 0u;
}

/* ---------------------------------------------------------------- thread half (flash) */
#define RM_L_TX  0x01u
#define RM_L_RX  0x02u
#define RM_L_WIN 0x04u
#define RM_L_SET 0x08u
#define RM_HOLD  1
#define RM_DONE  0

uint16_t rm_reg16(rm_t *m, uint16_t addr)
{
    if (addr + 1u >= RM_SYS_LEN) return 0u;
    return (uint16_t)(m->sys[addr] | ((uint16_t)m->sys[addr + 1u] << 8));
}

void rm_reset_regs(rm_t *m)
{
    uint32_t s = RM_THREAD_LOCK();
    rm_reset_regs_locked_(m);
    RM_THREAD_UNLOCK(s);
    if (m->be && m->be->status_clear) m->be->status_clear(m->ctx);   /* NFCStatus = 0 */
}

void rm_init(rm_t *m, uint8_t *window, const rm_backend_t *be, void *ctx)
{
    uint8_t *p = (uint8_t *)m;
    for (uint32_t i = 0; i < sizeof *m; i++) p[i] = 0u;
    m->window = window;
    m->be = be;
    m->ctx = ctx;
    rm_put16_(m->sys, RM_A_HWVER, RM_HWVER);
    rm_put16_(m->sys, RM_A_FWVER, RM_FWVER);
    static const char ver[] = "rf2040 M3 r";
    uint32_t k = 0;
    for (; ver[k] != '\0' && k < RM_VER_LEN; k++) m->ver[k] = (uint8_t)ver[k];
    m->ver[k++] = (uint8_t)('0' + RF_SYS_PER_FC / 10);
    m->ver[k] = (uint8_t)('0' + RF_SYS_PER_FC % 10);
    rm_reset_regs(m);
}

void rm_set_tunnel_pn(rm_t *m, struct pn532 *pn)
{
    uint32_t s = RM_THREAD_LOCK();
    m->tunnel_pn = pn;
    RM_THREAD_UNLOCK(s);
}

void rm_settings_set(rm_t *m, const uint8_t rec[RM_SET_LEN])
{
    uint32_t s = RM_THREAD_LOCK();
    for (uint32_t i = 0; i < RM_SET_LEN; i++) m->set_shadow[i] = rec[i];
    RM_THREAD_UNLOCK(s);
}

/* Preserve unrelated, uncommitted host edits. A later host save already
 * in flight owns its shadow and supersedes this console save. */
void rm_settings_rgb_set(rm_t *m, const rf_settings_t *rgb)
{
    uint32_t s = RM_THREAD_LOCK();
    if (rm_lend_free_(&m->lent_set, rm_seq_done_())) {
        m->set_shadow[offsetof(rf_settings_t, led_level)] = rgb->led_level;
        m->set_shadow[offsetof(rf_settings_t, led_mode)] = rgb->led_mode;
        m->set_shadow[offsetof(rf_settings_t, led_speed)] = rgb->led_speed;
        for (unsigned i = 0; i < 3; i++) m->set_shadow[offsetof(rf_settings_t, led_rgb) + i] = rgb->led_rgb[i];
    }
    RM_THREAD_UNLOCK(s);
}

void rm_settings_byte_set(rm_t *m, uint32_t idx, uint8_t v)
{
    uint32_t s = RM_THREAD_LOCK();
    if (idx < RM_SET_LEN) m->set_shadow[idx] = v;
    RM_THREAD_UNLOCK(s);
}

/* final-review fixes 1/2 (§15.20): the tunnel's outstanding RF_OP_PN532. Returns 0 when none is
 * outstanding (or it has completed and only its response is unpopped), its seq when it is the oldest
 * outstanding I2C request (abort_upto(seq) then hits it alone: every earlier I2C seq is done, and I2C
 * seqs complete in order), RM_TUN_WAIT while earlier I2C work is still outstanding (bounded one-shot ops,
 * which the S3 rule never aborts: the caller holds and retries). */
#define RM_TUN_WAIT 0x10000u   /* seqs are 1..0xFFFF (rf_mb_next_seq skips 0) */
static uint32_t rm_tun_abortable_(const rm_t *m, const rf_status_slot_t *sl)
{
    if (m->tun_seq == 0u) return 0u;
    const uint16_t done = sl->seq_done[RF_SRC_I2C];
    if (rf_seq_ge(done, m->tun_seq)) return 0u;
    return rf_seq_ge(done, m->tun_prev) ? (uint32_t)m->tun_seq : RM_TUN_WAIT;
}

/* Post one I2C request (§3.1/§3.2 ordering): lend, abort, busy_post, push; on a failed push undo
 * BUSY and the lends and report HOLD (the transaction stays in txq and keeps its seq). Returns the
 * seq, 0 = HOLD. */
#define RM_AB_NONE 0u          /* rm_post_ abort argument: no abort */
#define RM_AB_PREV 0x10000u    /* abort_upto(seq - 1); 1..0xFFFF = abort_upto(that seq) */
static uint16_t rm_post_(rm_t *m, rf_lane_t lane, uint8_t op, uint32_t a0, uint32_t a1, uint32_t a2,
                         void *p, uint8_t lends, uint32_t abort)
{
    const rm_backend_t *be = m->be;
    if (lane == RF_LANE_FLASH) {
        if (be->flash_allowed && !be->flash_allowed(m->ctx)) return 0u;
        /* core0 pops the flash lane first: an I2C flash op posted behind outstanding I2C request-lane
         * work would complete before it, seq_done[I2C] would go backwards and BUSY (posted != done)
         * would stick. So it waits until the I2C work is done (the mirror of wait_flash; §15.3). */
        rf_status_slot_t sl;
        rf_status_get(&sl);
        if (sl.i2c_posted != sl.seq_done[RF_SRC_I2C]) {
            /* final-review fix 1 (§15.20): a tunnel PN532 command (InListPassiveTarget, MaxRetries 0xFF)
             * never ends by itself, and this held trigger blocks every later one, the aborting Mode
             * write included. The flash trigger is the host's next command, so it aborts the command in
             * flight, as a new PN532 frame does on UART / CDC (§3.1); then it posts once that answered */
            const uint32_t t = rm_tun_abortable_(m, &sl);
            if (t != 0u && t != RM_TUN_WAIT) be->abort_upto(m->ctx, (uint16_t)t);
            return 0u;
        }
    }
    uint16_t seq = m->hold_seq;
    if (seq == 0u) {
        seq = be->next_seq(m->ctx);
        m->hold_seq = seq;
    }
    rf_req_t rq;
    rq.op = op; rq.src = (uint8_t)RF_SRC_I2C; rq.seq = seq;
    rq.a[0] = a0; rq.a[1] = a1; rq.a[2] = a2;
    rq.p = p;
    uint16_t o_tx = m->lent_tx.seq, o_rx = m->lent_rx.seq, o_win = m->lent_win.seq, o_set = m->lent_set.seq;
    if (lends & RM_L_TX) rf_mb_lend(&m->lent_tx, seq);
    if (lends & RM_L_RX) rf_mb_lend(&m->lent_rx, seq);
    if (lends & RM_L_WIN) rf_mb_lend(&m->lent_win, seq);
    if (lends & RM_L_SET) rf_mb_lend(&m->lent_set, seq);
    if (abort != RM_AB_NONE)
        be->abort_upto(m->ctx, abort == RM_AB_PREV ? (uint16_t)(seq - 1u) : (uint16_t)abort);
    be->busy_post(m->ctx, seq, m->misc[RM_A_EPWRITE - RM_A_RFON]);
    if (!be->post(m->ctx, lane, &rq)) {
        /* i2c_posted back to the last seq that really was posted (seq - 1 of the undo is that value
         * plus one), so a seq burnt by an earlier hold never leaves BUSY stuck */
        be->busy_undo(m->ctx, (uint16_t)(m->last_posted + 1u));
        m->lent_tx.seq = o_tx; m->lent_rx.seq = o_rx; m->lent_win.seq = o_win; m->lent_set.seq = o_set;
        return 0u;
    }
    m->last_posted = seq;
    m->hold_seq = 0u;
    return seq;
}

/* Local completion (§3.2): publish now when no I2C work is outstanding, else RF_OP_NOP behind it. */
static int rm_local_(rm_t *m, uint16_t st, uint16_t rx_len)
{
    rf_status_slot_t sl;
    rf_status_get(&sl);
    if (m->hold_seq == 0u && sl.i2c_posted == sl.seq_done[RF_SRC_I2C]) {
        m->be->status_local(m->ctx, st, rx_len);
        return RM_DONE;
    }
    return rm_post_(m, RF_LANE_REQ, RF_OP_NOP, st, rx_len, 0u, (void *)0, 0u, RM_AB_NONE) ? RM_DONE : RM_HOLD;
}

/* final-review fix 2 (§15.20): a trigger that leaves the tunnel (every Mode write, §5.7; a sniff start)
 * stops the tunnel's outstanding PN532 command. Mode 0x0000 and a tag Mode do it through their
 * abort_upto(seq - 1); the Reader / MF1 reader / unsupported Modes and the sniff start abort nothing
 * else, so they abort the tunnel command alone. RM_TUN_WAIT: hold (earlier one-shot I2C ops first). */
static uint32_t rm_tun_leave_(const rm_t *m)
{
    rf_status_slot_t sl;
    rf_status_get(&sl);
    return rm_tun_abortable_(m, &sl);
}

static int rm_dec_mode_(rm_t *m, uint16_t v)
{
    uint16_t rfc = rm_reg16(m, RM_A_RFCONFIG), tag = rm_reg16(m, RM_A_TAGADDR);
    if (v == RM_MODE_DEFAULT) {   /* stop everything (S11 :170-172); the register reset was applied at
                                     the commit (rm_commit_effects_), only NFCStatus is cleared here */
        if (!rm_post_(m, RF_LANE_REQ, RF_OP_RESET, 0u, 0u, 0u, (void *)0, 0u, RM_AB_PREV)) return RM_HOLD;
        m->be->status_clear(m->ctx);
        m->session = 0u; m->sniff = 0u; m->pn532_tunnel = m->tun_target = 0u;
        return RM_DONE;
    }
    if (v == RM_MODE_READER || v == RM_MODE_MF1RD) {      /* the field state is kept */
        /* only the running session is stopped: TAG_STOP, aborting up to the seq that started it (a
         * TAG_START / SNIFF_START still queued is skipped). With no session nothing is aborted, so
         * one-shot ops queued before (FIELD, SLOT_LOAD, XFER) complete in order (§15.3 review fixes).
         * The tunnel's outstanding PN532 command is aborted too (fix 2, §15.20) */
        const uint32_t t = rm_tun_leave_(m);
        if (t == RM_TUN_WAIT) return RM_HOLD;
        if (m->tun_target || m->session || m->sniff) {
            /* TgInitAsTarget may have completed or been rejected. Close
             * only this tunnel or the previous tag/sniff session, by seq. */
            uint16_t old = m->session ? m->sess_seq : m->sniff ? m->sniff_seq : 0u;
            uint16_t ab = old;
            if (t != 0u && (!ab || rf_seq_ge((uint16_t)t, ab))) ab = (uint16_t)t;
            if (!rm_post_(m, RF_LANE_REQ, RF_OP_TAG_STOP, 0u, old,
                          m->tun_target ? RF_TAG_PN532_CLOSE : 0u, (void *)0, 0u, ab)) return RM_HOLD;
        } else if (t != 0u) {
            m->be->abort_upto(m->ctx, (uint16_t)t);
        }
        m->session = 0u; m->sniff = 0u; m->pn532_tunnel = m->tun_target = 0u;
        return RM_DONE;
    }
    rf_pers_desc_t d;
    const rf_pers_desc_t *pd = m->be->lookup(m->ctx, v, rfc, &d);
    if (pd == (const rf_pers_desc_t *)0 || (pd->src == RF_PERS_SRC_SLOT && (tag & 0x0FFFu) != 0u)) {
        /* unsupported / misaligned: 0x0040 only. No abort and a running session keeps running (S11
         * ignores an unknown Mode), the same whether the 0x0040 is direct or a NOP (§15.3). It still
         * leaves the tunnel, so the tunnel's PN532 command alone is aborted (fix 2, §15.20; the NOP
         * then lands behind its aborted response) */
        const uint32_t t = rm_tun_leave_(m);
        if (t == RM_TUN_WAIT) return RM_HOLD;
        if (m->tun_target) {
            if (!rm_post_(m, RF_LANE_REQ, RF_OP_TAG_STOP, RM_ST_NOTEXEC, 0u, RF_TAG_PN532_CLOSE,
                          (void *)0, 0u, t)) return RM_HOLD;
        } else {
            if (t != 0u) m->be->abort_upto(m->ctx, (uint16_t)t);
            if (rm_local_(m, RM_ST_NOTEXEC, 0u) == RM_HOLD) return RM_HOLD;
        }
        m->pn532_tunnel = m->tun_target = 0u;
        return RM_DONE;
    }
    uint16_t seq = rm_post_(m, RF_LANE_REQ, RF_OP_TAG_START, v, rfc, tag, m->window, RM_L_WIN, RM_AB_PREV);
    if (!seq) return RM_HOLD;
    m->session = 1u; m->sess_seq = seq; m->sniff = 0u; m->pn532_tunnel = m->tun_target = 0u;
    m->sess_mode = v; m->sess_tag = tag;
    return RM_DONE;
}

static int rm_dec_shortcut_(rm_t *m, uint16_t code)
{
    if ((code >= 0x0001u && code <= 0x0004u) || (code >= 0x0009u && code <= 0x000Fu))
        return rm_local_(m, RM_ST_UNSUPPORTED, 0u);   /* key recovery: out of scope (L4, G-22) */
    /* A sniff mode disabled at compile time answers 0x0041 locally, as above. There is no
     * request, so a running session, BUSY and Mode stay as they are (M3-S6 review fix: posted, the
     * dispatcher's RF-op rule stopped the running session first) */
    if ((code == RM_SC_TAGONSNIFF || code == RM_SC_TAGOFFSNIFF) && !rf_sniff_mode_built(code))
        return rm_local_(m, RM_ST_UNSUPPORTED, 0u);
    if (code == RM_SC_TAGONSNIFF || code == RM_SC_TAGOFFSNIFF) {
        /* it leaves the tunnel: abort the tunnel's PN532 command alone, else the SNIFF_START would wait
         * behind an endless InListPassiveTarget continuation (fix 2, §15.20) */
        const uint32_t t = rm_tun_leave_(m);
        if (t == RM_TUN_WAIT) return RM_HOLD;
        uint16_t seq = rm_post_(m, RF_LANE_REQ, RF_OP_SNIFF_START, code, rm_reg16(m, RM_A_TAGADDR), 0u,
                                (void *)0, 0u, t != 0u ? t : RM_AB_NONE);
        if (!seq) return RM_HOLD;                         /* Mode := 0x0404 was mirrored at the commit */
        m->sniff = 1u; m->sniff_seq = seq; m->session = 0u; m->pn532_tunnel = m->tun_target = 0u;
        return RM_DONE;
    }
    if (code == RM_SC_TAGONSNIFF_Q || code == RM_SC_TAGOFFSNIFF_Q) {
        if (!rm_post_(m, RF_LANE_REQ, RF_OP_SNIFF_STOP, code, 0u,
                      m->tun_target ? RF_TAG_PN532_CLOSE : 0u, (void *)0, 0u, RM_AB_PREV))
            return RM_HOLD;                               /* Mode := 0 was mirrored at the commit */
        m->sniff = 0u;
        m->pn532_tunnel = m->tun_target = 0u;
        return RM_DONE;
    }
    if (code == RM_SC_PN532KILLER) {                      /* enter the tunnel [inf, G-25] */
        if (rm_local_(m, RM_ST_DONE, 0u) == RM_HOLD) return RM_HOLD;
        m->pn532_tunnel = 1u;
        return RM_DONE;
    }
    return rm_local_(m, RM_ST_NOTEXEC, 0u);
}

static int rm_dec_rfon_(rm_t *m, uint8_t v)
{
    uint16_t mode = rm_reg16(m, RM_A_MODE);
    uint32_t on = (v == 1u && (mode == RM_MODE_READER || mode == RM_MODE_MF1RD)) ? 1u : 0u;   /* G-26 */
    uint32_t proto = m->sys[RM_A_RFCONFIG + 1u];
    return rm_post_(m, RF_LANE_REQ, RF_OP_FIELD, on, proto, 0u, (void *)0, 0u, RM_AB_NONE)
               ? RM_DONE : RM_HOLD;
}

static int rm_dec_data_(rm_t *m, const rm_txn_t *t)
{
    uint16_t mode = rm_reg16(m, RM_A_MODE);
    uint16_t n = t->len > RM_DATA_MAX ? (uint16_t)RM_DATA_MAX : t->len;
    if (m->sniff && mode == RM_MODE_SNIFF && (t->first_val & 0xFFu) == 0u)   /* sniff fetch (§8.3) */
        return rm_post_(m, RF_LANE_REQ, RF_OP_SNIFF_FETCH, RM_DATA_MAX, 0u, 0u, m->rx, RM_L_RX, RM_AB_NONE)
                   ? RM_DONE : RM_HOLD;
    if (m->pn532_tunnel) {                                 /* PN532 tunnel (§5.7, §6.2) */
        if (m->be->tunnel_local && m->hold_seq == 0u && rm_lend_free_(&m->lent_rx, rm_seq_done_())) {
            uint16_t r = m->be->tunnel_local(m->ctx, m->tx, n, m->rx, RM_DATA_MAX);
            if (r != RM_TUNNEL_NOT_LOCAL) return rm_local_(m, RM_ST_PN532_DONE, r);
        }
        if (m->tunnel_pn == (struct pn532 *)0) return rm_local_(m, RM_ST_NOTEXEC, 0u);
        m->pjob.pn = m->tunnel_pn;
        m->pjob.in = m->tx; m->pjob.n = n;
        m->pjob.out = m->rx; m->pjob.out_max = RM_DATA_MAX;
        m->pjob.attempt = 0u;
        const bool init_target = n >= 2u && m->tx[0] == PN532_TFI_HOST && m->tx[1] == PN532_CMD_TG_INIT;
        const uint16_t prev = m->last_posted;
        const uint16_t seq = rm_post_(m, RF_LANE_REQ, RF_OP_PN532, 0u, 0u, 0u, &m->pjob, RM_L_TX | RM_L_RX,
                                      RM_AB_NONE);
        if (!seq) return RM_HOLD;
        if (init_target) m->tun_target = 1u;
        m->tun_seq = seq; m->tun_prev = prev;               /* fixes 1/2 (§15.20) */
        return RM_DONE;
    }
    if (mode == RM_MODE_READER) {                          /* reader exchange (§5.6) */
        uint8_t proto = m->sys[RM_A_RFCONFIG + 1u];
        if (!nfc_proto_built(proto)) return rm_local_(m, RM_ST_PARAM, 0u);
        uint16_t txc = rm_reg16(m, RM_A_TXCRCEN), rxc = rm_reg16(m, RM_A_RXCRCEN);
        uint16_t fwi = rm_reg16(m, RM_A_FWI);
        rf_xfer_job_t *j = &m->xjob;
        j->proto = proto;
        j->flags = nfc_xfer_flags(proto, txc, rxc, m->misc[RM_A_THRU - RM_A_RFON]);
        j->tx_last_bits = (uint8_t)(m->misc[RM_A_TXLASTBIT - RM_A_RFON] & 7u);
        j->egt = nfc_xfer_egt(m->misc[RM_A_EGT - RM_A_RFON]);
        j->slot = nfc_xfer_slot(proto, txc, m->misc[RM_A_SLOT - RM_A_RFON]);
        j->fwi = (uint8_t)(fwi > 0xFFu ? 0xFFu : fwi);
        /* 14A FWI > 255 does not fit the job byte: pass the §5.6 window explicitly (S1 still clamps
         * it to the engine cap minus the TX duration) */
        j->wait_nfc = (proto == RF_RD_14A && fwi > 0xFFu && (j->flags & RF_XF_TX_CRC))
                          ? nfc_window_14a(fwi, true, 0u) : 0u;
        j->tx_len = n; j->rx_max = RM_DATA_MAX;
        j->tx = m->tx; j->rx = m->rx;
        return rm_post_(m, RF_LANE_REQ, RF_OP_XFER, 0u, 0u, 0u, j, RM_L_TX | RM_L_RX, RM_AB_NONE)
                   ? RM_DONE : RM_HOLD;
    }
    if (mode == RM_MODE_MF1RD) {                           /* MF1 reader (§5.9) */
        m->mjob.in = m->tx; m->mjob.n = n;
        m->mjob.out = m->rx; m->mjob.out_max = RM_DATA_MAX;
        return rm_post_(m, RF_LANE_REQ, RF_OP_MF1, 0u, 0u, 0u, &m->mjob, RM_L_TX | RM_L_RX, RM_AB_NONE)
                   ? RM_DONE : RM_HOLD;
    }
    return rm_local_(m, RM_ST_NOTEXEC, 0u);         /* G-27 */
}

static int rm_dec_setctl_(rm_t *m, uint8_t v)
{
    if (v == 1u) {
        uint16_t seq = rm_post_(m, RF_LANE_FLASH, RF_OP_SETTINGS_SAVE, 0u, 0u, 0u, m->set_shadow, RM_L_SET,
                                RM_AB_NONE);
        if (!seq) return RM_HOLD;
        m->wait_flash = 1u; m->wait_seq = seq;
        return RM_DONE;
    }
    if (v == 2u || v == 3u) {
        bool ok = m->be->settings_ctl && rm_lend_free_(&m->lent_set, rm_seq_done_()) && m->hold_seq == 0u &&
                  m->be->settings_ctl(m->ctx, v, m->set_shadow);
        return rm_local_(m, ok ? RM_ST_DONE : RM_ST_NOTEXEC, 0u);
    }
    return RM_DONE;
}

static int rm_dec_epwrite_(rm_t *m, uint8_t v)
{
    uint16_t mode = rm_reg16(m, RM_A_MODE), tag = rm_reg16(m, RM_A_TAGADDR);
    bool file = (mode >> 8) == (RM_MODE_FILE >> 8);
    uint8_t *ep = &m->misc[RM_A_EPWRITE - RM_A_RFON];
    if (v == 1u) {
        uint16_t seq;
        if (file) {   /* FILE mode: the staging record back to the FAT record TagAddr (§7.3); the MSC
                         cache flush before it is the backend's flash_allowed/M3-S5 concern */
            seq = rm_post_(m, RF_LANE_FLASH, RF_OP_FILE_PROGRAM, mode, tag, 0u, m->window, RM_L_WIN,
                           RM_AB_NONE);
        } else {
            if ((tag & 0x0FFFu) != 0u) {                   /* §5.8 step 1 */
                if (rm_local_(m, RM_ST_NOTEXEC, 0u) == RM_HOLD) return RM_HOLD;
                if (*ep == 1u) *ep = 0u;
                return RM_DONE;
            }
            seq = rm_post_(m, RF_LANE_FLASH, RF_OP_SLOT_PROGRAM, tag, 0u, 0u, m->window, RM_L_WIN,
                           RM_AB_NONE);
        }
        if (!seq) return RM_HOLD;
        m->wait_flash = 1u; m->wait_seq = seq; m->ep_seq = seq;
        return RM_DONE;
    }
    if (v == 2u) {
        if (!file && (tag & 0x0FFFu) != 0u) return rm_local_(m, RM_ST_NOTEXEC, 0u);   /* stays 2 */
        uint16_t seq = rm_post_(m, RF_LANE_REQ, RF_OP_SLOT_LOAD, tag, mode, 0u, m->window, RM_L_WIN,
                                RM_AB_NONE);
        if (!seq) return RM_HOLD;
        m->ep_seq = seq;
        return RM_DONE;
    }
    return RM_DONE;                                        /* other values: stored, no action */
}

/* Decode one committed transaction (§5.4). HOLD leaves it at the head of txq. */
static int rm_decode_(rm_t *m, const rm_txn_t *t)
{
    if (m->wait_flash) return RM_HOLD;                     /* behind an I2C flash op (§3.1, §5.4) */
    if (m->hold_stage == 0u) {
        int r = RM_DONE;
        uint16_t a = t->start;
        if (a == RM_A_MODE) {
            /* Normal bus writes sample TagAddr at decode. A console
             * selection names a particular record: do not let a newer
             * bus write redirect it while this transaction was held. */
            const bool console = (t->flags & RM_TX_CONSOLE) != 0u;
            /* RESET has no record operand and its register effects have
             * already committed. Always post it in order, even if a host
             * has since prepared a new address or selected another mode. */
            if (console && t->first_val != RM_MODE_DEFAULT &&
                (rm_reg16(m, RM_A_MODE) != t->first_val ||
                 rm_reg16(m, RM_A_TAGADDR) != m->console_tag)) return RM_DONE;
            r = rm_dec_mode_(m, t->first_val);
            if (console && r == RM_DONE &&
                (t->first_val == RM_MODE_DEFAULT || (m->session && m->sess_seq == m->last_posted)))
                m->console_seq = m->last_posted;
        } else if (a == RM_A_NFCSTATUS) m->be->status_clear(m->ctx);
        else if (a == RM_A_SHORTCUT) r = rm_dec_shortcut_(m, t->first_val);
        else if (a == RM_A_RFON) r = rm_dec_rfon_(m, (uint8_t)t->first_val);
        else if (a == RM_A_DATA) {
            r = rm_dec_data_(m, t);
            if (r == RM_DONE) m->tx_hold = 0u;
        } else if (a == RM_A_SETCTL) r = rm_dec_setctl_(m, (uint8_t)t->first_val);
        if (r == RM_HOLD) return RM_HOLD;
        m->hold_stage = 1u;
    }
    if (t->flags & RM_TX_EPWRITE_COVERED) {
        if (m->wait_flash) return RM_HOLD;
        if (rm_dec_epwrite_(m, RM_TX_EPVAL(t->flags)) == RM_HOLD) return RM_HOLD;
    }
    return RM_DONE;
}

void rm_thread_poll(rm_t *m)
{
    bool held = false;
    for (;;) {
        uint32_t s = RM_THREAD_LOCK();
        if (m->lost != m->lost_seen && m->hold_seq == 0u && m->hold_stage == 0u) {
            /* transactions lost to a full txq (§3.1 Full lane): report once, ordered as a local completion */
            if (rm_local_(m, RM_ST_NOTEXEC, 0u) == RM_DONE) m->lost_seen = m->lost;
        }
        if (m->txq_tail == m->txq_head) {
            RM_THREAD_UNLOCK(s);
            break;
        }
        RM_CBARRIER();
        rm_txn_t t = m->txq[m->txq_tail & (RM_TXQ_DEPTH - 1u)];
        int r = rm_decode_(m, &t);
        if (r == RM_DONE) {
            m->txq_tail = (uint8_t)(m->txq_tail + 1u);
            m->hold_seq = 0u;
            m->hold_stage = 0u;
        }
        if (r == RM_HOLD) {
            held = true;
            m->poll_held = 1u;                             /* fix 5 (§15.20): rm_quiet */
            m->poll_tail = m->txq_tail;
        }
        RM_THREAD_UNLOCK(s);
        if (r == RM_HOLD) break;
    }
    if (!held) m->poll_held = 0u;
    /* early BUSY (§5.10): released once every committed trigger is decoded (posted requests keep BUSY
     * through i2c_posted) and no trigger write is open on the bus */
    uint32_t s = RM_THREAD_LOCK();
    if (m->early && m->txq_tail == m->txq_head && !(m->phase == 3u && m->wr_trig)) {
        m->early = 0u;
        rf_status_busy_early(false);
    }
    RM_THREAD_UNLOCK(s);
}

void rm_thread_complete(rm_t *m, const rf_rsp_t *rs)
{
    if (rs->src != (uint8_t)RF_SRC_I2C) return;
    uint32_t s = RM_THREAD_LOCK();
    rf_mb_lend_release(&m->lent_tx, rs->seq);
    rf_mb_lend_release(&m->lent_rx, rs->seq);
    rf_mb_lend_release(&m->lent_win, rs->seq);
    rf_mb_lend_release(&m->lent_set, rs->seq);
    if (m->wait_flash && rf_seq_ge(rs->seq, m->wait_seq)) m->wait_flash = 0u;
    if (m->tun_seq != 0u && rf_seq_ge(rs->seq, m->tun_seq)) m->tun_seq = 0u;   /* fixes 1/2 (§15.20) */
    if (m->ep_seq != 0u && rf_seq_ge(rs->seq, m->ep_seq)) {
        uint8_t *ep = &m->misc[RM_A_EPWRITE - RM_A_RFON];
        if ((rs->op == RF_OP_SLOT_PROGRAM || rs->op == RF_OP_FILE_PROGRAM) && *ep == 1u) *ep = 0u;
        m->ep_seq = 0u;
    }
    bool failed = rs->rc != (int32_t)RF_RC_OK || (rs->nfc_status & RM_ST_NOTEXEC) != 0u;
    if (rs->op == RF_OP_TAG_START && m->session && rs->seq == m->sess_seq && failed) m->session = 0u;
    if (rs->op == RF_OP_SNIFF_START && m->sniff && rs->seq == m->sniff_seq && failed) m->sniff = 0u;
    RM_THREAD_UNLOCK(s);
}

bool rm_try_mode(rm_t *m, uint16_t prev_mode, uint16_t prev_tag, uint16_t mode, uint16_t tag)
{
    /* A bus write cannot split the two words or take the last queue slot.
     * Decode later through the usual Mode path, including the staging loan
     * and the FAT fence. Never poll the regmap from inside a USB callback. */
    const uint32_t irq = RM_THREAD_LOCK();
    bool ok = false;
    if (m->phase == 0u && m->txq_head == m->txq_tail && !m->wait_flash && !m->hold_seq &&
        !m->lent_win.seq && rm_reg16(m, RM_A_MODE) == prev_mode && rm_reg16(m, RM_A_TAGADDR) == prev_tag) {
        rm_put16_(m->sys, RM_A_MODE, mode);
        rm_put16_(m->sys, RM_A_TAGADDR, tag);
        /* Empty queue, interrupts masked and a valid trigger, so this
         * always commits. Verify publication as the bus readers see it. */
        m->console_tag = tag;
        m->console_seq = 0u;
        rm_commit_txn_(m, RM_A_MODE, 4u, RM_TX_CONSOLE);
        ok = m->txq_head != m->txq_tail;
    }
    RM_THREAD_UNLOCK(irq);
    return ok;
}

bool rm_idle(rm_t *m)
{
    uint32_t s = RM_THREAD_LOCK();
    bool idle = m->txq_tail == m->txq_head && !m->wait_flash;
    RM_THREAD_UNLOCK(s);
    return idle;
}

bool rm_quiet(rm_t *m)
{
    uint32_t s = RM_THREAD_LOCK();
    bool q = m->txq_tail == m->txq_head || (m->poll_held != 0u && m->poll_tail == m->txq_tail);
    RM_THREAD_UNLOCK(s);
    return q;
}

/* ---------------------------------------------------------------- PN532 tunnel accessors */
uint8_t rm_read_at(rm_t *m, rm_cursor_t *c)
{
    uint32_t s = RM_THREAD_LOCK();
    rm_snap_t sn;
    rm_snapshot_(&sn, (uint16_t *)0);
    uint8_t v = rm_load_(m, c->addr, c->idx, &sn);
    if (c->idx != 0xFFFFu) c->idx++;
    RM_THREAD_UNLOCK(s);
    return v;
}

void rm_write_at(rm_t *m, rm_cursor_t *c, uint8_t b)
{
    uint32_t s = RM_THREAD_LOCK();
    uint16_t done = rm_seq_done_();
    if (c->idx == 0u) {
        uint16_t a = c->addr;
        c->flags = 0u;
        if ((a == RM_A_DATA && (m->tx_hold != 0u || !rm_lend_free_(&m->lent_tx, done))) ||
            (rm_in_window_(a) && !rm_lend_free_(&m->lent_win, done)) ||
            (rm_in_set_(a) && !rm_lend_free_(&m->lent_set, done))) {
            c->flags = RM_CUR_DROP;
            m->dropped++;
        }
    }
    if (!(c->flags & RM_CUR_DROP)) {
        uint8_t r = rm_store_(m, c->addr, c->idx, b, done);
        if (r & RM_PUT_EP) c->flags |= RM_CUR_EP;
        if ((r & RM_PUT_TRUNC) && !(c->flags & RM_CUR_TRUNC)) {
            c->flags |= RM_CUR_TRUNC;
            m->dropped++;
        }
    }
    if (c->idx != 0xFFFFu) c->idx++;
    RM_THREAD_UNLOCK(s);
}

void rm_commit_at(rm_t *m, rm_cursor_t *c, uint16_t start, uint16_t len)
{
    uint32_t s = RM_THREAD_LOCK();
    if (!(c->flags & RM_CUR_DROP)) {
        uint16_t f = RM_TX_TUNNEL;
        if (c->flags & RM_CUR_EP) f |= RM_TX_EPWRITE_COVERED;
        if (c->flags & RM_CUR_TRUNC) f |= RM_TX_TRUNC;
        rm_commit_txn_(m, start, len, f);
    }
    c->idx = 0u;
    c->flags = 0u;
    RM_THREAD_UNLOCK(s);
}

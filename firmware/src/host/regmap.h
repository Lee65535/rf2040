// SPDX-License-Identifier: MIT
/* S10 I2C slave register file engine (docs/m3-design.md §5.1-§5.4, §5.7-§5.10; gaps §10). Pure: no SDK
 * headers; runs on core1. Register addresses and values per X_I2C.h / X_RegPara.h / X_Ver.h
 * (MIT, (c) 2026 MCUer); behaviour facts from S11 X_I2C.c and I2C_Function.c. No S10/S11 code is
 * reproduced.
 *
 * Two halves (§5.3):
 *  - rm_isr_*: byte events from the I2C slave ISR (src/host/i2c_slave.c, M3-S3 driver, not in this
 *    pure slice). RF_RAMFUNC, no libc, no division, no switch (Thumb-1 switch tables call flash libgcc
 *    helpers), no const tables, no function pointers. They store register bytes, enforce the
 *    write-admission rules (lent buffers, §5.3), take the NFCStatus/RxLen snapshot (§5.1), raise
 *    BUSY early (§5.10) and commit actionable write transactions into the committed-transaction ring
 *    txq (16 deep, ISR -> thread SPSC). They never decode triggers.
 *  - rm_thread_* (flash): decode committed transactions by start address (§5.4), post requests through
 *    rm_backend_t, apply the §3.2 local-completion rule, hold triggers behind an outstanding I2C
 *    flash-lane op (wait_flash, §3.1) or a full lane, and do the completion bookkeeping
 *    (rm_thread_complete). The PN532 tunnel (§6.2, M3-S4) reaches the register file through
 *    rm_read_at / rm_write_at / rm_commit_at on its own cursor; it never touches the bus cursor.
 *
 * Status slot. The ISR half reads the status slot with rf_status_get and raises BUSY early with
 * rf_status_busy_early (§3.2; both are check_ramfunc roots, implemented by M3-S1 with the SDK spin lock;
 * declared below). The thread half reads it with rf_status_get for the local-completion rule; every
 * write to the slot goes through the backend (busy_post / busy_undo / status_local / status_clear).
 * Host tests link tests/host/m3_fake_status.c instead of the S1 implementation.
 *
 * Thread exclusion (§5.3). Every thread-side entry point runs its access to rm_t inside
 * RM_THREAD_LOCK()/RM_THREAD_UNLOCK(). Default: host no-op; __arm__ PRIMASK save + cpsid i (masks all
 * of core1's IRQs, which includes I2Cn_IRQ; the driver may override both macros with an NVIC mask of
 * I2Cn_IRQ only). One decoded transaction (a few backend calls) is the longest locked stretch.
 *
 * Ordering rules (the BUSY rule "i2c_posted != seq_done[I2C]" needs I2C completions in seq order):
 *  - request-lane triggers wait behind an outstanding I2C flash-lane op (wait_flash, §3.1);
 *  - an I2C flash-lane op (EpWrite 1, SettingsCtl 1) waits until no I2C request is outstanding,
 *    because core0 pops the flash lane first and would otherwise complete it before older I2C work;
 *  - a held transaction keeps its seq across retries; a failed post undoes BUSY back to the last seq
 *    really posted (busy_undo(last_posted + 1)).
 * Only actionable transactions enter txq (trigger start address, NFCStatus, or a write that stored
 * EpWrite); plain register writes act on the image at once (S11 "latest value": a held Mode decodes
 * with RFConfig/TagAddr as they are then; the Mode/Shortcut/RFOn/SettingsCtl value itself comes from
 * the transaction). The image effects of a trigger (Mode 0x0000 register reset, the sniff Shortcuts'
 * Mode mirror 0x0404 / 0) are applied at its commit, in bus order, never at a later decode, so a
 * register written after the trigger keeps the host's value.
 * Abort scope (§15.3, §15.20): Mode 0x0000 and tag Modes raise abort_upto(seq - 1).
 * Reader/MF1-reader Modes stop a running session. Unsupported Modes leave that session alone.
 * Both also abort a pending tunnel command, as do a sniff start and an eligible flash trigger.
 * These targeted aborts wait for earlier one-shot requests to finish.
 * Window and settings-shadow writes/reads stay inside the region
 * of their start address (excess bytes dropped and counted).
 *
 * Deviations from the §5.3 sketch (recorded in §15): rm_backend_t has extension hooks after the six
 * contract members; rm_cursor_t carries a flags byte; the lent_seq_* fields are rf_mb_lend_t; the
 * settings shadow is the raw 32-byte record (rf_settings.h is M3-S2); rm_t has the job structs, the
 * held-transaction state and the session/sniff tracking; rm_txn_t.flags carries the stored EpWrite
 * value in its high byte. */
#ifndef REGMAP_H
#define REGMAP_H

#include <stdbool.h>
#include <stdint.h>

#include "rf_types.h"     /* RF_RAMFUNC, rf_status_t */
#include "rf_settings.h"
#include "rf_mailbox.h"   /* rf_req_t, rf_rsp_t, rf_lane_t, rf_status_slot_t, rf_mb_lend_t, jobs */
#include "rf_pers.h"      /* rf_pers_desc_t */
#include "rf_reader.h"    /* rf_xfer_job_t */

/* ---------------------------------------------------------------- addresses (S10 X_I2C.h) */
#define RM_DATA_MAX     256u
#define RM_WINDOW       0x1000u
#define RM_WINDOW_LEN   4096u

#define RM_A_HWVER      0x0000u   /* RO 0x6123 (X_Ver.h:4) */
#define RM_A_FWVER      0x0002u   /* RO 0x6930 (X_Ver.h:5) */
#define RM_A_MODE       0x0004u
#define RM_A_TAGADDR    0x0006u
#define RM_A_RFCONFIG   0x0008u
#define RM_A_FWI        0x000Au
#define RM_A_TXCRCEN    0x000Cu
#define RM_A_RXCRCEN    0x000Eu
#define RM_A_NFCSTATUS  0x0010u   /* R; a write clears (G-11) */
#define RM_A_RXLEN      0x0012u   /* RO */
#define RM_A_SHORTCUT   0x0014u   /* W, trigger */
#define RM_A_SYS_END    0x0016u   /* 0x0016-0x001F: writes ignored, reads 0 */
#define RM_A_RFON       0x0020u
#define RM_A_TXLASTBIT  0x0021u
#define RM_A_THRU       0x0022u
#define RM_A_EGT        0x0023u
#define RM_A_SLOT       0x0024u
#define RM_A_RXLASTBITS 0x0025u   /* Resv0 -> rf2040 RxLastBits, RO */
#define RM_A_EPWRITE    0x0029u
#define RM_A_MISC_END   0x002Au
#define RM_A_DATA       0x0100u   /* data port: TX on write, RX on read; the address does not advance */
#define RM_A_SET        0x2000u   /* rf2040 settings shadow 0x2000-0x201F (the rf_settings_t record) */
#define RM_A_SETCTL     0x2020u   /* rf2040 SettingsCtl: 1 save, 2 reload, 3 defaults */
#define RM_A_VER        0x2040u   /* rf2040 version, 16 B ASCII, NUL padded */
#define RM_A_LOGPORT    0x2080u   /* rf2040 LogPort stream (rf_log_drain, M3-S1) */

#define RM_SYS_LEN      0x16u
#define RM_MISC_LEN     0x0Au
#define RM_SET_LEN      32u
#define RM_VER_LEN      16u
#define RM_TXQ_DEPTH    16u       /* power of 2 */

#define RM_HWVER        0x6123u
#define RM_FWVER        0x6930u
#define RM_FWI_DEFAULT  0x0009u   /* X_I2C.c:146 */

/* Mode values (X_RegPara.h:6-10) */
#define RM_MODE_DEFAULT 0x0000u
#define RM_MODE_READER  0x0100u
#define RM_MODE_TAG     0x0200u
#define RM_MODE_MF1RD   0x0300u
#define RM_MODE_FILE    0x0400u
#define RM_MODE_SNIFF   0x0404u   /* Mode mirror of Shortcut 0x0005/0x0006 (S11 :362, :370) */

/* Shortcut codes (X_RegPara.h:95-112) */
#define RM_SC_TAGONSNIFF    0x0005u
#define RM_SC_TAGOFFSNIFF   0x0006u
#define RM_SC_TAGONSNIFF_Q  0x0007u
#define RM_SC_TAGOFFSNIFF_Q 0x0008u
#define RM_SC_PN532KILLER   0x0020u

/* ---------------------------------------------------------------- types */
#define RM_TUNNEL_NOT_LOCAL 0xFFFFu

typedef struct {                 /* thread-side backend (flash code) */
    bool (*post)(void *ctx, rf_lane_t l, const rf_req_t *rq);    /* rf_mb_req_push */
    bool (*busy_post)(void *ctx, uint16_t seq, uint8_t ep_write);/* rf_status_busy_post (before post) */
    void (*busy_undo)(void *ctx, uint16_t seq);                  /* after a failed post */
    void (*status_local)(void *ctx, uint16_t st, uint16_t rx_len);/* publish now; the regmap calls it
                                                                    only when no I2C work is outstanding
                                                                    (it applies the §3.2 rule itself and
                                                                    posts RF_OP_NOP otherwise) */
    void (*status_clear)(void *ctx);                             /* rf_status_clear */
    const rf_pers_desc_t *(*lookup)(void *ctx, uint16_t mode, uint16_t rfconfig, rf_pers_desc_t *d);
                                                                 /* rf_pers_lookup; NULL = unsupported */
    /* ---- extensions (M3-S3 pure, §15.3) ---- */
    uint16_t (*next_seq)(void *ctx);                             /* rf_mb_next_seq(RF_SRC_I2C) */
    void (*abort_upto)(void *ctx, uint16_t seq);                 /* rf_mb_abort_upto(RF_SRC_I2C, seq) */
    bool (*flash_allowed)(void *ctx);   /* usb_msc_flash_allowed() (§4.1 rule 6); NULL = always. While
                                           false, flash-lane triggers wait in txq with BUSY set */
    bool (*settings_ctl)(void *ctx, uint8_t code, uint8_t shadow[RM_SET_LEN]);
                                        /* SettingsCtl 2 (reload the active record) / 3 (defaults, RAM)
                                           into the shadow (M3-S2); NULL or false -> 0x0040 */
    uint16_t (*tunnel_local)(void *ctx, const uint8_t *in, uint16_t n, uint8_t *out, uint16_t out_max);
                                        /* M3-S4 pn532_local_exec for the I2C tunnel: the answer length,
                                           or RM_TUNNEL_NOT_LOCAL -> RF_OP_PN532 to core0. NULL = never */
} rm_backend_t;

typedef struct {                 /* one committed write transaction (ISR -> thread) */
    uint16_t start;              /* start address */
    uint16_t len;                /* data bytes written (the full count, also beyond 256) */
    uint16_t first_val;          /* register start: the 16-bit LE image value at `start` after the
                                    write; data port: tx[0] | tx[1] << 8 */
    uint16_t flags;              /* RM_TX_* (low byte) | stored EpWrite value << 8 when covered */
} rm_txn_t;
#define RM_TX_EPWRITE_COVERED 0x0001u   /* the write stored a byte at 0x0029 */
#define RM_TX_TRUNC           0x0002u   /* data port > 256 B (excess dropped + counted, G-9) */
#define RM_TX_TUNNEL          0x0004u   /* committed by rm_commit_at (PN532 tunnel) */
#define RM_TX_CONSOLE         0x0008u   /* sole outstanding console Mode + TagAddr pair */
#define RM_TX_EPVAL(f)        ((uint8_t)((f) >> 8))

typedef struct { uint16_t addr, idx; uint8_t flags; } rm_cursor_t;   /* the PN532 tunnel uses its own */
#define RM_CUR_DROP  0x01u       /* the current virtual transaction's data was refused (lent) */
#define RM_CUR_TRUNC 0x02u       /* data port > 256 B */
#define RM_CUR_EP    0x04u       /* stored the EpWrite byte */

typedef struct { uint16_t st, rxlen; uint8_t lastbits, ep; } rm_snap_t;   /* status snapshot (§5.1) */

typedef struct {
    /* register images (S10 structs, little-endian u16 fields) */
    uint8_t  sys[RM_SYS_LEN];    /* I2cSysReg (X_I2C.h:25-39) */
    uint8_t  misc[RM_MISC_LEN];  /* I2cMiscReg (X_I2C.h:54-65) */
    uint8_t  tx[RM_DATA_MAX];    uint16_t tx_len;
    uint8_t  rx[RM_DATA_MAX];
    uint8_t *window;             /* staging, RM_WINDOW_LEN */
    uint8_t  set_shadow[RM_SET_LEN] __attribute__((aligned(4)));  /* rf_settings_t bytes (§4.2) */
    uint8_t  set_ctl;
    uint8_t  ver[RM_VER_LEN];
    /* bus side (ISR only) */
    rm_cursor_t bus;             /* the real I2C master's cursor */
    uint16_t wr_start, wr_len;
    uint8_t  phase;              /* 0 idle, 1 got AH, 2 got AL, 3 data, 4 reading */
    uint8_t  ah;
    uint8_t  wr_drop;            /* this write's data was refused (lent / pending) */
    uint8_t  wr_trig;            /* this write raised BUSY early */
    uint8_t  wr_flags;           /* RM_TX_* of the open write */
    uint8_t  snap_ok;            /* snapshot taken for this read */
    rm_snap_t snap;              /* NFCStatus (BUSY folded), RxLen, RxLastBits, ep_write at the first
                                    read byte of a transaction */
    uint16_t wr_done;            /* seq_done[I2C] at the first data byte (admission) */
    volatile uint8_t early;      /* the ISR raised rf_status_busy_early(true); the thread releases it */
    /* lending (§3.1): free once seq_done[I2C] >= seq; released by rm_thread_complete */
    rf_mb_lend_t lent_tx, lent_rx, lent_win, lent_set;
    volatile uint8_t tx_hold;    /* a committed data-port write is not decoded yet (ISR sets) */
    volatile uint16_t ep_seq;    /* outstanding EpWrite op (0 none): 0x0029 reads the slot's ep_write */
    /* committed transactions, SPSC ISR (and tunnel, IRQs masked) -> thread */
    rm_txn_t txq[RM_TXQ_DEPTH]; volatile uint8_t txq_head, txq_tail;
    volatile uint32_t lost;      /* actionable transactions dropped because txq was full */
    uint32_t lost_seen;
    /* thread state */
    uint8_t  tun_target;         /* a TgInitAsTarget was posted during this tunnel */
    uint8_t  pn532_tunnel;       /* Shortcut 0x0020 active (§5.7) */
    uint8_t  wait_flash;         /* an I2C flash-lane op is outstanding; later triggers wait */
    uint16_t wait_seq;
    uint8_t  session;            /* a tag session was started (TAG_START posted, not failed/stopped) */
    uint8_t  sniff;              /* a sniff session was started (Shortcut 0x0005/0x0006) */
    uint16_t sess_seq, sniff_seq;
    uint16_t hold_seq;           /* seq allocated for the head transaction (kept across retries) */
    uint8_t  hold_stage;         /* 0 start-address action pending, 1 only the EpWrite action left */
    uint16_t last_posted;        /* last I2C seq posted (0 none) */
    uint32_t dropped;            /* refused writes, truncated data, lost transactions (diagnostics) */
    struct pn532 *tunnel_pn;     /* the tunnel's pn532_t (M3-S4); NULL -> data writes answer 0x0040 */
    rf_xfer_job_t xjob;          /* RF_OP_XFER (lent with tx/rx) */
    rf_mf1_job_t  mjob;          /* RF_OP_MF1 */
    rf_pn532_job_t pjob;         /* RF_OP_PN532 */
    const rm_backend_t *be; void *ctx;
    /* M3 final-review fixes 1/2 (§15.20; appended so every earlier field keeps its offset): the tunnel's
     * outstanding RF_OP_PN532 (0 none; cleared when its response is popped) and the last I2C seq posted
     * before it. A trigger that leaves the tunnel or a held I2C flash-lane trigger aborts it once it is
     * the oldest outstanding I2C request (seq_done[I2C] >= tun_prev), so no earlier one-shot op is hit */
    uint16_t tun_seq, tun_prev;
    /* final-review fix 5 (§15.20): where the last rm_thread_poll stopped (rm_quiet) */
    uint8_t  poll_held;          /* it left a transaction at the head of txq (HOLD) */
    uint8_t  poll_tail;          /* txq_tail at that moment */
    uint16_t console_tag;        /* selected record, checked again when decoding Mode */
    uint16_t console_seq;        /* actual posted seq, 0 until posted or if superseded */
    uint16_t sess_mode, sess_tag; /* actual TAG_START operands, independent of later register writes */
} rm_t;

/* ---------------------------------------------------------------- status slot (§3.2, M3-S1) */
void rf_status_get(rf_status_slot_t *out);   /* either core; RAM (check_ramfunc root) */
void rf_status_busy_early(bool on);          /* core1 ISR; RAM */

/* ---------------------------------------------------------------- ISR half (RF_RAMFUNC) */
void    RF_RAMFUNC(rm_isr_start)(rm_t *m);       /* START: read index 0 */
void    RF_RAMFUNC(rm_isr_restart)(rm_t *m);     /* RESTART: read index 0, address kept */
void    RF_RAMFUNC(rm_isr_write_byte)(rm_t *m, uint8_t b, bool first);
                                                 /* first = FIRST_DATA_BYTE (the AH byte): commits a
                                                    previous write still open (implicit STOP) */
uint8_t RF_RAMFUNC(rm_isr_read_byte)(rm_t *m);   /* commits a pending write first (implicit STOP) */
void    RF_RAMFUNC(rm_isr_stop)(rm_t *m);        /* commit if a write is open */

/* ---------------------------------------------------------------- thread half (flash) */
void    rm_init(rm_t *m, uint8_t *window, const rm_backend_t *be, void *ctx);
void    rm_reset_regs(rm_t *m);                  /* X_InitI2cReg (X_I2C.c:138-158): TagAddr kept */
void    rm_thread_poll(rm_t *m);                 /* txq -> trigger table §5.4 -> requests */
void    rm_thread_complete(rm_t *m, const rf_rsp_t *rs);   /* one popped response (other sources ignored) */
void    rm_set_tunnel_pn(rm_t *m, struct pn532 *pn);       /* M3-S4: the tunnel's pn532_t */
void    rm_settings_set(rm_t *m, const uint8_t rec[RM_SET_LEN]);   /* load the shadow (boot snapshot) */
void    rm_settings_rgb_set(rm_t *m, const rf_settings_t *rgb);
void    rm_settings_byte_set(rm_t *m, uint32_t idx, uint8_t v);    /* update one shadow byte (core1) */
/* Queue a Mode + TagAddr write from the console only if the sampled
 * register pair is still current and no host transaction is in progress. */
bool    rm_try_mode(rm_t *m, uint16_t prev_mode, uint16_t prev_tag, uint16_t mode, uint16_t tag);
bool    rm_idle(rm_t *m);                        /* txq empty, nothing held, no flash wait */
/* final-review fix 5 (§15.20): nothing the thread can decode before an outside event: txq empty (a
 * wait_flash with an empty txq included), or the head was held by the last rm_thread_poll and is still
 * the head. A hold ends only on a core0 response (__sev), the 1 ms tick or an IRQ, or on core1 state that
 * the caller checks itself (rf_core1_may_sleep); a transaction committed behind a held head cannot be
 * decoded before it. core1 may __wfe when this is true. */
bool    rm_quiet(rm_t *m);

/* PN532 tunnel accessors (§6.2): explicit cursor, never the bus cursor. A virtual transaction is
 * c->addr = start, c->idx = 0, c->flags = 0, then rm_write_at per byte, then rm_commit_at(start, len),
 * then rm_thread_poll. Reads take a fresh status snapshot per byte. */
uint8_t rm_read_at(rm_t *m, rm_cursor_t *c);
void    rm_write_at(rm_t *m, rm_cursor_t *c, uint8_t b);
void    rm_commit_at(rm_t *m, rm_cursor_t *c, uint16_t start, uint16_t len);

/* 16-bit register image accessors (thread; tests) */
uint16_t rm_reg16(rm_t *m, uint16_t addr);       /* sys image, LE */

#endif /* REGMAP_H */

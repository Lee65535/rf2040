// SPDX-License-Identifier: MIT
/* core0 dispatcher (docs/m3-design.md §3.3; M3-S1b). core0, flash; never inside a timed region (it calls
 * the engines, which mask IRQs themselves).
 *
 * Loop (rf_dispatch_iter, one iteration; rf_dispatch_main = beat + iterate forever):
 *   0. rf_status_beat (heartbeat0, watchdog liveness §3.4).
 *   1. A request held behind a same-source continuation whose continuation has ended runs first (FIFO);
 *      else rf_mb_req_pop (flash lane first). Aborted (request lane, rf_mb_req_aborted): nothing
 *      executed, rc RF_RC_ABORTED. Otherwise the §3.3 conflict rules, then the op table. Exactly one
 *      rf_rsp_t per popped request; rf_status_done (seq_done + the I2C publish) before rf_mb_rsp_push.
 *   2. Else one step of the running continuation (PN532 retries: one attempt per pn532_job_step), or one
 *      chunk of the tag session (rf_pers_run, RF_APP_TAG_CHUNK_US) or of the sniff session (M3-S6
 *      hook); the abort of the session's / continuation's request is checked first.
 *   3. Else rf_status_idle(1); __wfe when both lanes are still empty; rf_status_idle(0).
 *
 * As built (§15.7 S1b):
 *  - Same-source requests behind a running continuation are HELD (in order, up to RF_APP_DEFER_MAX,
 *    static-asserted >= the in-flight credit RF_MB_RSP_DEPTH, so the queue cannot fill) and run after
 *    it ends; a held request runs only when no earlier request of its source is still held, other
 *    sources' requests keep flowing. Completing them first would move seq_done[src] past the
 *    continuation's seq (BUSY would drop early on I2C, then stick when the older seq completes). The
 *    §3.3 table's "same source X: impossible" holds for PN532 frames (the pn532_t is lent), not for an
 *    I2C NOP. Their abort is checked when they run (rc RF_RC_ABORTED).
 *  - RF requests (FIELD, XFER, MF1, PN532, TAG_START, SNIFF_START, and RESET, which switches the field
 *    off) of another source end the continuation with its "nothing found" answer (pn532_job_finish)
 *    and stop a tag / sniff session. PN532 RFConfiguration field-on takes the radio. Field-off
 *    closes only the requesting port's field or target, even during another port's polling gap.
 *    Other RFConfiguration items only update the requesting session. The I2C RFON register
 *    still switches the field off globally. TAG_STOP stops the sessions only. A new initiator releases
 *    the previous field before activation. Raw XFER and MF1 requests inherit it.
 *  - Flash ops: SLOT_PROGRAM / FILE_PROGRAM stop the tag session (a flash-slot session is exported into
 *    the staging buffer first, §5.8 step 2); FAT_FLUSH / SETTINGS_SAVE / FAT_FORMAT / STORE_BOOT pause it
 *    (rf_pers_stop, the op, rf_pers_resume: same personality, RAM state, no reload). A continuation
 *    resumes after any flash op that ran, with its field re-applied (rf_reader_field).
 *  - Continuation abort (checked between attempts): rc RF_RC_ABORTED.
 *  - Long-lived holds (S1 review fix, §15.7): the tag session's TAG_START, the sniff session's
 *    SNIFF_START and the continuation's request are pinned at their start (rf_mb_seq_pin) and their abort
 *    is rf_mb_abort_check_idx, never the windowed rf_mb_abort_check: same-source requests that do not
 *    stop them (sniff fetches, SLOT_LOAD, settings) keep taking seqs, and after RF_MB_ABORT_WINDOW of
 *    them the window drag would otherwise stop a session nobody aborted.
 *  - §1.2 check (S1 review fix): before every XFER, PN532 attempt, tag chunk and sniff chunk the TIMER
 *    ARMED bit of the default pool's hardware alarm must be clear; a violation is counted
 *    (stats.alarm_armed) and the first one logged (rf_log). Every build, not only debug ones.
 *  - I2C publishes: NOP a[0]/a[1]; XFER nfcstatus_from_job; MF1 the hook's; PN532 0x0080 + RxLen = the
 *    answer length; SNIFF_FETCH DONE + RxLen = bytes; any rejected / failed request 0x0040 (RxLen 0).
 *    FIELD, TAG_START (started), TAG_STOP, RESET, SLOT_LOAD (loaded) leave NFCStatus unchanged. */
#ifndef RF_DISPATCH_H
#define RF_DISPATCH_H

#include <stdbool.h>
#include <stdint.h>

#include "rf_mailbox.h"
#include "rf_pers.h"
#include "sniff_rec.h"

typedef struct {
    uint32_t iters, reqs, aborted, rejected, deferred;
    uint32_t cont_started, cont_steps, cont_finished, cont_aborted;
    uint32_t chunks, sess_started, sess_stopped, sess_paused, idles;
    uint32_t alarm_armed;   /* §1.2 check: default-pool alarm armed at an engine start (want 0) */
} rf_dispatch_stats_t;

void rf_dispatch_init(void);                  /* core0, before core1 launch (after rf_mb_init) */
bool rf_dispatch_iter(void);                  /* one loop iteration; false = it went idle (WFE) */
void rf_dispatch_main(void) __attribute__((noreturn));

/* For the PN532 backend (M3-S4 rf_pn532_be: pn532_be_t.abort / .beat): the abort of the request whose
 * work is running now, and a heartbeat between attempts. */
bool rf_dispatch_cur_aborted(void);
void rf_dispatch_beat(void);

/* The sniff record ring (§8.3) that RF_OP_SNIFF_FETCH drains (rf_sniff_rec_get). M3-S6 initialises it
 * (rf_sniff_ring_init over rf_arena.sniff.rec) at SNIFF_START and calls rf_dispatch_sniff_ring_set(true);
 * FETCH without a ready ring answers 0x0040. */
rf_sniff_ring_t *rf_dispatch_sniff_ring(void);
void rf_dispatch_sniff_ring_set(bool ready);

const rf_dispatch_stats_t *rf_dispatch_stats(void);
/* Core0 only: current or last successfully started tag session. */
const rf_pers_stats_t *rf_dispatch_tag_stats(void);

#endif /* RF_DISPATCH_H */

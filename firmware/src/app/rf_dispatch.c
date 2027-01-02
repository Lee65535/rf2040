// SPDX-License-Identifier: MIT
/* core0 dispatcher (docs/m3-design.md §3.3; M3-S1b). See rf_dispatch.h for the loop and the as-built
 * rules. core0, flash. */
#include <stddef.h>

#include "rf_dispatch.h"

#include "rf_app_cfg.h"
#include "rf_app_hooks.h"
#include "rf_status.h"
#include "rf_reader.h"
#include "rf_pers.h"
#include "rf_pers_lookup.h"
#include "nfcstatus.h"
#include "pn532_cmd.h"
#include "pn532_target.h"
#include "pn532_glue.h"
#if RF2040_AIME_CMD
#include "rf_aime_job.h"
#include "rf_pn532_be.h"
#endif
#if RF2040_READER_CMD
#include "reader_cmd.h"
#endif
#include "sniff_rec.h"

#include "hal/rf_carrier.h"
#include "hal/rf_modulate.h"

#include "rf_log.h"

#if defined(RF_FIRMWARE)
#include "pico/time.h"
#include "hardware/structs/timer.h"
#define DISP_WFE() __asm volatile("wfe" ::: "memory")
/* §1.2: the default pool's hardware alarm (TIMER_IRQ_3, core0's own sleeps only) */
static bool alarm_armed(void)
{
    return (timer_hw->armed & (1u << alarm_pool_hardware_alarm_num(alarm_pool_get_default()))) != 0u;
}
#else
void rf_dispatch_host_wfe(void);   /* fwtest: the core0 "sleep" (advances the model) */
#define DISP_WFE() rf_dispatch_host_wfe()
bool rf_dispatch_host_alarm_armed(void);   /* fwtest: the TIMER ARMED bit model */
#define alarm_armed() rf_dispatch_host_alarm_armed()
#endif

#define SLOT_BYTES 4096u   /* staging / one flash slot (RM_WINDOW_LEN, §5.8) */
/* The hold queue never fills: core1 has at most RF_MB_RSP_DEPTH requests without a popped response
 * (rf_mb_req_push's in-flight credit), one of which is the continuation. */
_Static_assert(RF_APP_DEFER_MAX >= RF_MB_RSP_DEPTH, "hold queue >= the in-flight credit");

typedef struct {
    /* the request whose work runs now (abort check for the PN532 backend) */
    rf_req_t cur;
    bool cur_valid;
    uint32_t cur_pin;   /* != 0: cur is the continuation, checked by its issue index */
    /* tag session (RF_C0_TAG) */
    bool sess;
    rf_req_t sess_rq;
    uint32_t sess_pin;   /* rf_mb_seq_pin of sess_rq (long-lived holds, rf_mailbox.h) */
    rf_pers_desc_t sess_desc;
    rf_pers_stats_t stats;
    /* sniff session (RF_C0_SNIFF, M3-S6 hook) */
    bool sniff;
    rf_req_t sniff_rq;
    uint32_t sniff_pin;
    /* continuation (RF_C0_CONT): one PN532 job */
    bool cont;
    uint8_t tg_owner;    /* source + 1 of the passive PN532 target, never a reader field */
    uint8_t pn_owner;    /* source + 1 of the PN532 field, zero after another RF owner takes over */
    uint8_t raw_owner;   /* source + 1 of FIELD on or a raw transfer that inherited the field */
    rf_req_t cont_rq;
    uint32_t cont_pin;
    const pn532_be_t *be;
    void *be_ctx;
    /* requests held behind a same-source continuation (per-source FIFO order) */
    rf_req_t defq[RF_APP_DEFER_MAX];
    uint32_t def_n;
    uint8_t def_src_n[RF_SRC_N];
    bool sniff_ring_ok;
#if RF2040_AIME_CMD
    aime_cmd_t aime;
#endif
#if RF2040_READER_CMD
    reader_sess_t reader;   /* the USB console's reader session (RF_OP_READER, docs/reader-console.md) */
#endif
} disp_t;

static disp_t D;
static uint8_t s_pn_scratch[PN532_BODY_MAX];   /* pn532_job_step / _finish (out_max < 265, §15.6) */
static rf_sniff_ring_t s_sniff_ring;
static rf_dispatch_stats_t S;

/* ---------------------------------------------------------------- helpers */

/* §1.2 safety check (S1 review fix): no default-pool alarm may be pending when an engine starts (the
 * m0sim ISR injection treats a live one as a pessimistic what-if only). One register read; in every
 * build (not only debug: it is cheap), counted, the first one logged. */
static void alarm_check(void)
{
    if (alarm_armed()) {
        static const char m[] = "disp: default-pool alarm armed at engine start (§1.2)\n";
        if (S.alarm_armed++ == 0u) (void)rf_log_write(m, (int)(sizeof m - 1u));
    }
}

static void respond(const rf_req_t *rq, bool publish, uint16_t st, uint16_t rx_len, uint8_t lb, int32_t rc)
{
    pn532_publish_owners(D.pn_owner, D.tg_owner);
    rf_status_done_ep((rf_src_t)rq->src, rq->seq, publish, st, rx_len, lb,
                      rq->op == RF_OP_SLOT_PROGRAM || rq->op == RF_OP_FILE_PROGRAM);
    rf_rsp_t rs;
    rs.op = rq->op;
    rs.src = rq->src;
    rs.seq = rq->seq;
    rs.nfc_status = st;
    rs.rx_len = rx_len;
    rs.rc = rc;
    (void)rf_mb_rsp_push(&rs);
}

static void reject(const rf_req_t *rq)
{
    S.rejected++;
    respond(rq, true, RM_ST_NOTEXEC, 0u, 0u, (int32_t)RF_RC_REJECTED);
}

static bool host_field(void)
{
#if RF2040_READER_CMD
    if (D.reader.radio_on) return true;
#endif
#if RF2040_AIME_CMD
    if (D.aime.radio_on) return true;
#endif
    return D.raw_owner || D.pn_owner;
}

static bool pn_owns_session(uint8_t src)
{
    return D.pn_owner == src + 1u || D.tg_owner == src + 1u;
}

static void c0_state(void)
{
    uint8_t st = RF_C0_IDLE, pers = 0u;
    if (pn532_target_running()) {
        st = RF_C0_TAG;
        pers = RF_PERS_PN532;
    } else if (D.cont) {
        st = RF_C0_CONT;
    } else if (D.sniff) {
        st = RF_C0_SNIFF;
    } else if (D.sess) {
        st = RF_C0_TAG;
        pers = (uint8_t)D.sess_desc.kind;
    }
#if RF2040_READER_CMD
    /* The console owns its session even between field activations. */
    else if (D.reader.open) {
        st = RF_C0_READER;
    }
#endif
    /* A completed command can leave RF on while the dispatcher sleeps.
     * Keep the field visible without claiming USB console ownership. */
    else if (host_field()) {
        st = RF_C0_HOST_READER;
    }
    pn532_publish_owners(D.pn_owner, D.tg_owner);
    rf_status_c0(st, pers);
}

/* Non-field RFConfiguration items update only the lent PN532 instance.
 * Explicit field-off runs the backend itself and needs no second release. */
typedef enum { PN_RADIO, PN_CONFIG_ONLY, PN_FIELD_OFF, PN_NO_SESSION, PN_ALREADY_OFF } pn_action_t;
static pn_action_t pn_action(const rf_req_t *rq)
{
    if (rq->op != RF_OP_PN532) return PN_RADIO;
    const rf_pn532_job_t *j = rq->p;
    if (!j || !j->pn || !j->in || j->n < 2u || j->in[0] != PN532_TFI_HOST) return PN_CONFIG_ONLY;
    const uint8_t cmd = j->in[1];
    /* Only a valid TgInitAsTarget may take the radio. Other Tg commands
     * check the session on core 0 without disturbing another owner. */
    if (pn532_is_target_cmd(cmd))
        return cmd == PN532_CMD_TG_INIT && pn532_target_init_valid(j->pn, j->in, j->n)
               ? PN_RADIO : PN_CONFIG_ONLY;
    if (cmd == PN532_CMD_RF_CONFIGURATION) {
        if (j->n < 4u || j->in[2] != 1u) return PN_CONFIG_ONLY;
        if (j->in[3] & 1u) return PN_RADIO;
        /* Only close this port's session. A poll on another port can
         * own the radio even with the field off between attempts. */
        return pn_owns_session(rq->src) || D.raw_owner == rq->src + 1u ? PN_FIELD_OFF : PN_ALREADY_OFF;
    }
    if (cmd == PN532_CMD_IN_LIST_PASSIVE)
        return pn532_in_list_valid(j->in, j->n) && j->in[3] != 4u
               ? PN_RADIO : PN_CONFIG_ONLY;
    if (cmd == PN532_CMD_IN_AUTO_POLL)
        return pn532_auto_poll_uses_rf(j->in, j->n) ? PN_RADIO : PN_CONFIG_ONLY;
    if (cmd == PN532_CMD_POWER_DOWN)
        return j->n >= 3u && j->n <= 4u && pn_owns_session(rq->src)
               ? PN_RADIO : PN_CONFIG_ONLY;
    if (cmd == PN532_CMD_IN_RELEASE && D.tg_owner == rq->src + 1u)
        return j->n == 3u && j->in[2] <= 1u ? PN_RADIO : PN_CONFIG_ONLY;
    /* A raw transceive can start an idle reader, but cannot take over
     * another port, a console session or a paused poll. */
    if (cmd == PN532_CMD_IN_COMMUNICATE_THRU && j->n >= 3u && !j->pn->field_on &&
        !host_field() && !D.tg_owner && !D.cont && !D.sess && !D.sniff
#if RF2040_READER_CMD
        && !D.reader.open
#endif
    ) return PN_RADIO;
    /* A selection belongs to the host that acquired it. A late command
     * cannot inherit another reader's field or cancel its continuation. */
    return D.pn_owner == rq->src + 1u ? PN_RADIO : PN_NO_SESSION;
}

/* A new initiator needs a reset card even when its profile is the same.
 * Use the same backend for raw FIELD requests and post-flash restores.
 * It records even a failed 1.0.0 start that drops the carrier internally,
 * so the next initiator observes t_RESET across host boundaries.
 * Release before loading a new image: validation can fail before the tag
 * engine ever touches the carrier or releases 1.0.0's LED hold. */
#if defined(RF_FIRMWARE) && defined(__GNUC__) && !defined(__clang__)
__attribute__((noinline, noclone))   /* stable indirect call site for stack_depth_app.cfg */
#endif
static rf_status_t host_set_field(rf_rd_proto_t proto, bool on)
{
    void *ctx = NULL;
    const pn532_be_t *be = (const pn532_be_t *)rf_hook_pn532_be(&ctx);
    if (be && be->field) return be->field(ctx, proto, on);
    return rf_reader_field(proto, on);
}

static bool is_rf_op(uint8_t op)
{
    return op == RF_OP_FIELD || op == RF_OP_XFER || op == RF_OP_MF1 || op == RF_OP_PN532 ||
           op == RF_OP_TAG_START || op == RF_OP_SNIFF_START || op == RF_OP_RESET;
}

static void tg_stop(void)
{
    pn532_target_stop();
    D.tg_owner = 0u;
}

static void sess_stop(void)
{
    tg_stop();
    if (D.sess) {
        rf_pers_stop();
        rf_load_off();
        D.sess = false;
        S.sess_stopped++;
    }
    if (D.sniff) {
        rf_hook_sniff_stop();
        D.sniff = false;
    }
}

static void cont_respond(uint16_t n)
{
    const bool i2c = D.cont_rq.src == (uint8_t)RF_SRC_I2C;
    D.cont = false;
    respond(&D.cont_rq, i2c, RM_ST_PN532_DONE, n, 0u, (int32_t)n);
}

/* Also check at pre-emption: the next RF request can arrive before cont_step
 * sees an abort. A cancelled I2C tunnel must not publish PN532_DONE. */
static bool cont_abort_pending(void)
{
    if (!rf_mb_abort_check_idx((rf_src_t)D.cont_rq.src, D.cont_pin)) return false;
    if (D.tg_owner == D.cont_rq.src + 1u) {
        tg_stop();
        ((rf_pn532_job_t *)D.cont_rq.p)->pn->target_mode = false;
    }
    D.cont = false;
    S.cont_aborted++;
    respond(&D.cont_rq, false, 0u, 0u, 0u, (int32_t)RF_RC_ABORTED);
    return true;
}

/* another source's RF request: the continuation answers "nothing found" (InList NbTg 0, §3.3) */
static void cont_finish(void)
{
    if (!D.cont || cont_abort_pending()) return;
    rf_pn532_job_t *j = (rf_pn532_job_t *)D.cont_rq.p;
    const uint16_t n = pn532_job_finish(j, s_pn_scratch);
    S.cont_finished++;
    cont_respond(n);
}

/* A popped request must wait if its source has a continuation running or requests already held. */
static bool def_needed(const rf_req_t *rq)
{
    return (D.cont && rq->src == D.cont_rq.src) || (rq->src < RF_SRC_N && D.def_src_n[rq->src] != 0u);
}

static bool def_push(const rf_req_t *rq)
{
    if (D.def_n >= RF_APP_DEFER_MAX || rq->src >= RF_SRC_N) return false;   /* > the in-flight credit */
    rf_mb_req_copy_(&D.defq[D.def_n], rq);
    D.def_n++;
    D.def_src_n[rq->src]++;
    S.deferred++;
    return true;
}

/* The first held request whose source has no continuation running (per-source order is kept: an
 * earlier request of the same source would have been picked first). */
static bool def_pick(rf_req_t *rq)
{
    for (uint32_t i = 0; i < D.def_n; i++) {
        if (D.cont && D.defq[i].src == D.cont_rq.src) continue;
        rf_mb_req_copy_(rq, &D.defq[i]);
        for (uint32_t k = i + 1u; k < D.def_n; k++) rf_mb_req_copy_(&D.defq[k - 1u], &D.defq[k]);
        D.def_n--;
        D.def_src_n[rq->src]--;
        return true;
    }
    return false;
}

/* ---------------------------------------------------------------- ops */

#if RF2040_AIME_CMD
static void op_aime(const rf_req_t *rq)
{
    if (rq->src != RF_SRC_CDC) { reject(rq); return; }
    rf_aime_job_t *j = rq->p;
    if (j == NULL) {                             /* DTR edge, after any old job returned */
        aime_cmd_close(&D.aime, rf_pn532_be());
        respond(rq, false, 0u, 0u, 0u, RF_RC_OK);
        return;
    }
    const uint8_t cmd = aime_cmd(&j->rx);
    if (cmd == AIME_CMD_RADIO_ON && !D.aime.radio_on) {
        /* All other radio commands require a live Aime session. A stale
         * poll, read or close after a takeover must leave the new owner
         * alone, even if the host sends it before noticing the loss. */
        if (host_field()) (void)host_set_field(RF_RD_NONE, false);
        D.raw_owner = 0u;
        D.pn_owner = 0u;
#if RF2040_READER_CMD
        reader_cmd_lost(&D.reader);   /* the Aime reader takes the field (docs/reader-console.md §3) */
#endif
        sess_stop();
        cont_finish();
        alarm_check();
    }
    const int n = aime_cmd_handle(&D.aime, &j->rx, rf_pn532_be(), j->out, sizeof j->out);
    respond(rq, false, 0u, n > 0 ? (uint16_t)n : 0u, 0u, n);
}
#endif

#if RF2040_READER_CMD
/* RF_OP_READER (docs/reader-console.md §1, §3): one step of the USB console's `reader` command, or (p NULL)
 * the console's close (DTR edge, binary protocol lock). CDC only.
 *  - `reader open` stops whatever holds the RF front end exactly as an RF op from a host does (tag / sniff
 *    session, another source's PN532 continuation answered "nothing found", the Aime selection and keys) and
 *    then runs its step (which opens the session). Every other step stops nothing: with the session open
 *    nothing else can own the front end (each RF op / radio Aime command ended the session first), and with
 *    it lost the step answers `err reader-closed` without touching the field, so the new owner keeps it.
 *  - The backend is the PN532 one (rf_hook_pn532_be: rf_pn532_be() in the app, as RF_OP_PN532 gets it), its
 *    abort is this request's own (rf_dispatch_cur_aborted: D.cur). rx_len = the step's out_len; rc as
 *    reader_cmd_step's (RF_RC_ABORTED: out_len 0, nothing to print).
 *  - Close: reader_cmd_close only while the session is open (a lost session's field belongs to the new
 *    owner); rx_len 1 tells core1 the session WAS open (its §3 emulation restart rule).
 *  - `reader close` reports the board's mode: job->a0 = 1 (`ok mode=emulate`) when a tag session or
 *    PN532 target runs (the close does not stop either), else `ok
 *    mode=idle`, which core1 replaces with `ok mode=emulate` when it restarts the emulation itself. */
static void op_reader(const rf_req_t *rq)
{
    if (rq->src != (uint8_t)RF_SRC_CDC) { reject(rq); return; }
    void *ctx = (void *)0;
    const pn532_be_t *be = (const pn532_be_t *)rf_hook_pn532_be(&ctx);
    reader_job_t *j = (reader_job_t *)rq->p;
    if (j == (reader_job_t *)0) {
        const bool was = D.reader.open;
        if (was && be != (const pn532_be_t *)0) reader_cmd_close(&D.reader, be, ctx);
        else if (was) reader_cmd_lost(&D.reader);   /* no backend (cannot happen in the app): no field call */
        respond(rq, false, 0u, was ? 1u : 0u, 0u, (int32_t)RF_RC_OK);
        return;
    }
    if (be == (const pn532_be_t *)0) { reject(rq); return; }
    if (j->cmd == (uint8_t)RDC_CLOSE) {
        /* The console's last reply may predate a takeover. Only the owner
         * may ask core1 to restart boot emulation after this close. */
        j->owner_ok = D.reader.open ? 1u : 0u;
        j->a0 = D.sess || pn532_target_running() ? 1u : 0u;
    }
    if (j->cmd == (uint8_t)RDC_OPEN && j->owner_ok) {
        /* reader_cmd_step resets the field itself on a fresh open. */
        D.raw_owner = 0u;
        D.pn_owner = 0u;
#if RF2040_AIME_CMD
        aime_cmd_init(&D.aime);
#endif
        sess_stop();
        cont_finish();
    }
    alarm_check();
    const int32_t rc = reader_cmd_step(&D.reader, j, be, ctx);
    const uint16_t n = rc == (int32_t)RF_RC_OK && j->out_len <= READER_OUT_MAX ? j->out_len : 0u;
    respond(rq, false, 0u, n, 0u, rc);
}
#endif

#if RF2040_ARCADE
#include "arcade_v.inc"
#endif

static void op_pn532(const rf_req_t *rq)
{
    void *ctx = (void *)0;
    const pn532_be_t *be = (const pn532_be_t *)rf_hook_pn532_be(&ctx);
    rf_pn532_job_t *j = (rf_pn532_job_t *)rq->p;
    if (be == (const pn532_be_t *)0 || j == (rf_pn532_job_t *)0 || j->pn == (struct pn532 *)0) {
        reject(rq);
        return;
    }
    /* Only the lent instance may be inspected on this core. A different
     * owner can have stopped the old field at any time since the last loan.
     * InList must start it again, even if the requested profile matches. */
    const uint8_t owner = (uint8_t)(rq->src + 1u);
    if (D.pn_owner != owner && (j->pn->field_on || j->pn->tg_active))
        pn532_field_failed(j->pn, RF_FIELD_OFF);
    if (D.tg_owner != owner) j->pn->target_mode = false;
    j->attempt = 0u;
    alarm_check();
    uint16_t n = pn532_job_step(j, be, ctx, s_pn_scratch);
#if RF2040_ARCADE
    if (rq->src == RF_SRC_CDC && rq->a[2] == 1 && n == 3 && j->out_max >= 12 &&
        j->n == 9 && j->in[1] == PN532_CMD_IN_LIST_PASSIVE && j->in[3] == 1 &&
        j->out[2] == 0 && j->pn->field_on)
        n = arcade_v_scan(j, be, ctx);
#endif
    if (j->pn->target_mode) D.tg_owner = owner;
    else if (D.tg_owner == owner) D.tg_owner = 0u;
    if (j->pn->field_on) D.pn_owner = owner;
    else if (D.pn_owner == owner) D.pn_owner = 0u;
    if (n == PN532_EXEC_AGAIN) {
        D.cont = true;
        rf_mb_req_copy_(&D.cont_rq, rq);
        D.cont_pin = rf_mb_seq_pin((rf_src_t)rq->src, rq->seq);
        D.be = be;
        D.be_ctx = ctx;
        S.cont_started++;
        return;
    }
    respond(rq, rq->src == (uint8_t)RF_SRC_I2C, RM_ST_PN532_DONE, n, 0u, (int32_t)n);
}

/* *torn: a flash slot whose commit record does not match (RF_SLOT_TORN, §4.3): delivered, but TAG_START
 * and EpWrite 2 answer 0x0040 (M3-S2). */
static bool read_image(const rf_pers_desc_t *d, uint32_t tag, uint8_t *dst, bool *torn)
{
    *torn = false;
    if (dst == (uint8_t *)0) return false;
    if (d->src == RF_PERS_SRC_FILE) return rf_hook_file_read(d, tag, dst, SLOT_BYTES);   /* M3-S5: rf_store.c */
    return rf_hook_slot_read(tag, dst, SLOT_BYTES, torn);
}

static void op_tag_start(const rf_req_t *rq)
{
    rf_pers_desc_t d;
    uint8_t *img = (uint8_t *)rq->p;
    bool torn = false;
    if (!rf_pers_lookup((uint16_t)rq->a[0], (uint16_t)rq->a[1], &d) || !read_image(&d, rq->a[2], img, &torn) ||
        torn) {
        respond(rq, true, RM_ST_NOTEXEC, 0u, 0u, (int32_t)RF_RC_OK);
        return;
    }
    if (d.kind == RF_PERS_SNIFF_MF1 || rf_pers_start(&d, img, SLOT_BYTES) != RF_OK) {
        respond(rq, true, RM_ST_NOTEXEC, 0u, 0u, (int32_t)RF_RC_OK);
        return;
    }
    if (d.kind != RF_PERS_NONE) {
        D.stats = (rf_pers_stats_t){ 0 };
        D.sess = true;
        rf_mb_req_copy_(&D.sess_rq, rq);
        D.sess_pin = rf_mb_seq_pin((rf_src_t)rq->src, rq->seq);
        D.sess_desc = d;
        S.sess_started++;
    }
    respond(rq, false, 0u, 0u, 0u, (int32_t)RF_RC_OK);
}

static void op_slot_load(const rf_req_t *rq)
{
    const uint16_t mode = (uint16_t)rq->a[1];
    bool ok, torn = false;
    if ((mode >> 8) == RF_PERS_MODE_FILE) {
        rf_pers_desc_t d;
        ok = rf_pers_lookup(mode, 0u, &d) && read_image(&d, rq->a[0], (uint8_t *)rq->p, &torn);
    } else {
        ok = rq->p != (void *)0 && rf_hook_slot_read(rq->a[0], (uint8_t *)rq->p, SLOT_BYTES, &torn);
    }
    if (ok && !torn) {
        respond(rq, false, 0u, 0u, 0u, (int32_t)RF_RC_OK);
    } else {
        respond(rq, true, RM_ST_NOTEXEC, 0u, 0u, (int32_t)RF_RC_OK);
    }
}

static void op_flash(const rf_req_t *rq)
{
    /* The flash park can lose frames. A host-driven exchange cannot be
     * resumed from an image or with a freshly driven reader field. */
    if (D.tg_owner) {
        tg_stop();
        cont_finish();
    }
    const bool stop = rq->op == RF_OP_SLOT_PROGRAM || rq->op == RF_OP_FILE_PROGRAM;
    bool paused = false;
    if (stop) {
        /* §5.8 step 2: a flash-slot session is exported into staging first (reader writes persist). M3-S5
         * review fix (D-S5.11): so is a FILE session of the same tag type before a FILE_PROGRAM (§7.3; the
         * record layouts are the §4.4 slot layouts), so a reader's writes reach the file record too */
        const bool exp_slot = rq->op == RF_OP_SLOT_PROGRAM && D.sess_desc.src == RF_PERS_SRC_SLOT;
        const bool exp_file = rq->op == RF_OP_FILE_PROGRAM && D.sess_desc.src == RF_PERS_SRC_FILE &&
                              D.sess_desc.tag_type == (uint8_t)rq->a[0];
        if (D.sess && (exp_slot || exp_file) && rq->p != (void *)0) {
            rf_pers_stop();
            (void)rf_pers_export((uint8_t *)rq->p, SLOT_BYTES);
        }
        sess_stop();
    } else if (D.sess) {
        rf_pers_stop();
        paused = true;
        S.sess_paused++;
    }
    uint16_t st = 0u;
    const int32_t rc = rf_hook_flash_op(rq, &st);   /* M3-S2: rf_store.c */
    if (paused) {
        (void)rf_pers_resume();
    }
    if (D.cont && rc != (int32_t)RF_RC_REJECTED) {
        pn532_t *pn = ((rf_pn532_job_t *)D.cont_rq.p)->pn;
        if (pn->field_on) {
            rf_reader_defer_probes(true);
            const rf_status_t fs = host_set_field((rf_rd_proto_t)pn->field_proto, true);
            rf_reader_defer_probes(false);
            if (fs != RF_OK) {
                /* A failed idle check leaves the field off. Finish the lent
                 * command now rather than retrying with a stale target. */
                pn532_field_failed(pn, fs);
                D.pn_owner = 0u;
                cont_finish();
            }
        }
    }
#if RF2040_READER_CMD
    /* the console's reader session resumes with its field re-applied, as the continuation does */
    if (D.reader.open && D.reader.radio_on && rc != (int32_t)RF_RC_REJECTED &&
        host_set_field((rf_rd_proto_t)D.reader.proto, true) != RF_OK) {
        reader_cmd_lost(&D.reader);   /* a paced read may no longer rely on its prior selection */
    }
#endif
    if (rc == (int32_t)RF_RC_REJECTED) {
        reject(rq);
        return;
    }
    respond(rq, st != 0u, st, 0u, 0u, rc);
}

static void execute(const rf_req_t *rq)
{
    S.reqs++;
    if (rf_mb_req_aborted(rq)) {
        S.aborted++;
        respond(rq, false, 0u, 0u, 0u, (int32_t)RF_RC_ABORTED);
        return;
    }
    const bool close = rq->op == RF_OP_FIELD && !rq->a[0] && rq->a[2] == RF_FIELD_PN532_CLOSE;
    if (close && !pn_owns_session(rq->src)) {
        /* The DTR edge or HSU reconnect belongs to an older RF session.
         * Consume it before the usual RF preemption and status changes. */
        respond(rq, false, 0u, 0u, 0u, RF_RC_OK);
        return;
    }
    rf_mb_req_copy_(&D.cur, rq);
    D.cur_valid = true;
    D.cur_pin = 0u;
    const bool field_was_on = host_field();
    const pn_action_t action = pn_action(rq);
    if (action == PN_NO_SESSION || action == PN_ALREADY_OFF) {
        rf_pn532_job_t *j = rq->p;
        if (j->pn->field_on || j->pn->tg_active) pn532_field_failed(j->pn, RF_FIELD_OFF);
        if (D.tg_owner != rq->src + 1u) j->pn->target_mode = false;
        uint16_t n = 0;
        if (action == PN_ALREADY_OFF && j->out_max >= 2u) {
            j->out[0] = PN532_TFI_PN;
            j->out[1] = PN532_CMD_RF_CONFIGURATION + 1u;
            n = 2u;
        } else if (j->out_max >= 3u) {
            n = pn532_build_status(j->in[1], PN532_ST_RELEASED, j->out);
        }
        respond(rq, rq->src == RF_SRC_I2C, RM_ST_PN532_DONE, n, 0u, (int32_t)n);
        D.cur_valid = false;
        return;
    }
    if (is_rf_op(rq->op) && action != PN_CONFIG_ONLY) {
        const bool same_pn = rq->op == RF_OP_PN532 && D.pn_owner == rq->src + 1u;
        const bool inherit = rq->op == RF_OP_XFER || rq->op == RF_OP_MF1;
        if (field_was_on && !same_pn && !inherit && rq->op != RF_OP_FIELD && action != PN_FIELD_OFF)
            (void)host_set_field(RF_RD_NONE, false);
        D.raw_owner = inherit && field_was_on ? (uint8_t)(rq->src + 1u) : 0u;
        if (!same_pn) D.pn_owner = 0u;
#if RF2040_AIME_CMD
        /* A new RF owner invalidates the old selection and supplied keys. A later CDC
         * disconnect must never turn off that owner's field. */
        aime_cmd_init(&D.aime);
#endif
#if RF2040_READER_CMD
        /* The field was released above or intentionally passed to the
         * new owner. The console learns of the loss on its next command. */
        reader_cmd_lost(&D.reader);
#endif
        sess_stop();
        cont_finish();   /* another source's continuation (same-source requests were held) */
    }
    switch (rq->op) {
    case RF_OP_NOP:
        respond(rq, true, (uint16_t)rq->a[0], (uint16_t)rq->a[1], 0u, (int32_t)RF_RC_OK);
        break;
    case RF_OP_FIELD: {
        const bool on = rq->a[0] != 0u;
        const rf_status_t st = host_set_field(on ? (rf_rd_proto_t)rq->a[1] : RF_RD_NONE, on);
        if (on && st == RF_OK) D.raw_owner = (uint8_t)(rq->src + 1u);
        /* Invalid profiles are rejected before touching the old field. */
        if (on && st == RF_PARAM && field_was_on) (void)host_set_field(RF_RD_NONE, false);
        if (st == RF_OK) respond(rq, false, 0u, 0u, 0u, (int32_t)RF_RC_OK);
        else respond(rq, true, st == RF_TIMEOUT ? RM_ST_TIMEOUT : RM_ST_PARAM, 0u, 0u, (int32_t)RF_RC_OK);
        break;
    }
    case RF_OP_XFER: {
        const rf_xfer_job_t *j = (const rf_xfer_job_t *)rq->p;
        if (j == (const rf_xfer_job_t *)0) { reject(rq); break; }
        rf_xfer_out_t o;
        alarm_check();
        (void)rf_reader_xfer(j, &o);
        uint16_t rl = 0u;
        const uint16_t st = nfcstatus_from_job(j, &o, &rl);
        rf_status_activity(1u);
        respond(rq, true, st, rl, o.rx_last_bits, (int32_t)RF_RC_OK);
        break;
    }
    case RF_OP_MF1: {
        uint16_t st = 0u, rl = 0u;
        if (rq->p != (void *)0) alarm_check();           /* M3-S3: its exchanges are reader XFERs (§1.2) */
        const int32_t rc = rq->p != (void *)0 ? rf_hook_mf1_exec((rf_mf1_job_t *)rq->p, &st, &rl)
                                              : (int32_t)RF_RC_REJECTED;
        if (rc == (int32_t)RF_RC_REJECTED) reject(rq);   /* no job (M3-S3 rf_mf1_exec always runs one) */
        else respond(rq, true, st, rl, 0u, rc);
        break;
    }
    case RF_OP_PN532:
        op_pn532(rq);
        break;
#if RF2040_AIME_CMD
    case RF_OP_AIME:
        op_aime(rq);
        break;
#endif
#if RF2040_READER_CMD
    case RF_OP_READER:
        op_reader(rq);
        break;
#endif
    case RF_OP_TAG_START:
        op_tag_start(rq);
        break;
    case RF_OP_TAG_STOP: {
        if (rq->a[2] == RF_TAG_PN532_CLOSE && D.tg_owner == rq->src + 1u) tg_stop();
        const rf_req_t *old = D.sess ? &D.sess_rq : D.sniff ? &D.sniff_rq : NULL;
        const bool unconditional = !rq->a[1] && !rq->a[2];
        if (old && (unconditional || (old->src == rq->src && old->seq == rq->a[1]))) sess_stop();
        respond(rq, rq->a[0] != 0u, (uint16_t)rq->a[0], 0u, 0u, RF_RC_OK);
        break;
    }
    case RF_OP_RESET:
        sess_stop();
        rf_field_release();
        rf_load_off();
        respond(rq, false, 0u, 0u, 0u, (int32_t)RF_RC_OK);
        break;
    case RF_OP_SLOT_LOAD:
        op_slot_load(rq);
        break;
    case RF_OP_SLOT_PROGRAM:
    case RF_OP_FILE_PROGRAM:
    case RF_OP_FAT_FLUSH:
    case RF_OP_FAT_FORMAT:
    case RF_OP_SETTINGS_SAVE:
    case RF_OP_STORE_BOOT:
        op_flash(rq);
        break;
    case RF_OP_SNIFF_START: {
        const int32_t rc = rf_hook_sniff_start(rq);   /* M3-S6: src/sniff/sniff14a.c */
        if (rc == (int32_t)RF_RC_OK) {
            D.sniff = true;
            rf_mb_req_copy_(&D.sniff_rq, rq);
            D.sniff_pin = rf_mb_seq_pin((rf_src_t)rq->src, rq->seq);
            respond(rq, false, 0u, 0u, 0u, rc);
        } else if (rc == RF_HOOK_SNIFF_UNSUPPORTED) {   /* mode not built (D-S6.7): 0x0041. The regmap answers
                                                           such a Shortcut locally (review fix); kept for any
                                                           other producer */
            S.rejected++;
            respond(rq, true, RM_ST_UNSUPPORTED, 0u, 0u, (int32_t)RF_RC_REJECTED);
        } else {
            reject(rq);
        }
        break;
    }
    case RF_OP_SNIFF_STOP:
        if (rq->a[2] == RF_TAG_PN532_CLOSE && D.tg_owner == rq->src + 1u) tg_stop();
        if (D.sniff) {
            rf_hook_sniff_stop();
            D.sniff = false;
        }
        /* §5.7 rows 0x0007 / 0x0008 (S11 :375-392): Mode 0 and DONE, RxLen 0, with or without a session
         * (M3-S6 review fix: was not published, so a host that cleared NFCStatus never saw DONE) */
        respond(rq, true, RM_ST_DONE, 0u, 0u, (int32_t)RF_RC_OK);
        break;
    case RF_OP_SNIFF_FETCH: {
        if (!D.sniff_ring_ok || rq->p == (void *)0) { reject(rq); break; }
        const uint32_t n = rf_sniff_rec_get(&s_sniff_ring, (uint8_t *)rq->p, rq->a[0]);
        respond(rq, true, RM_ST_DONE, (uint16_t)n, 0u, (int32_t)n);
        break;
    }
    case RF_OP_STATS: {   /* M3-S7c /stats: core0's own counters into the lent buffer (rf_stats.h); no RF effect */
        const uint32_t n = rf_hook_stats_c0(rq->p, rq->a[0]);
        if (n == 0u) { reject(rq); break; }
        respond(rq, false, 0u, (uint16_t)n, 0u, (int32_t)n);
        break;
    }
    default:
        reject(rq);
        break;
    }
    D.cur_valid = false;
    c0_state();
}

/* ---------------------------------------------------------------- background work */

static void cont_step(void)
{
    rf_mb_req_copy_(&D.cur, &D.cont_rq);
    D.cur_valid = true;
    D.cur_pin = D.cont_pin;
    S.cont_steps++;
    if (!cont_abort_pending()) {
        rf_pn532_job_t *j = (rf_pn532_job_t *)D.cont_rq.p;
        alarm_check();
        rf_reader_defer_probes(true);
        const uint16_t n = pn532_job_step(j, D.be, D.be_ctx, s_pn_scratch);
        rf_reader_defer_probes(false);
        D.pn_owner = j->pn->field_on ? (uint8_t)(D.cont_rq.src + 1u) : 0u;
        if (!j->pn->target_mode && D.tg_owner == D.cont_rq.src + 1u) D.tg_owner = 0u;
        if (n != PN532_EXEC_AGAIN) cont_respond(n);
    }
    D.cur_valid = false;
    c0_state();
}

static void sess_step(void)
{
    if (rf_mb_abort_check_idx((rf_src_t)D.sess_rq.src, D.sess_pin)) {
        sess_stop();
        c0_state();
        return;
    }
    S.chunks++;
    alarm_check();
    const uint32_t f0 = D.stats.frames;
    if (rf_pers_run(RF_APP_TAG_CHUNK_US, &D.stats) == RF_PARAM && !rf_pers_running()) {
        D.sess = false;   /* the personality is gone (cannot happen while the session flag is set) */
        c0_state();
    }
    rf_status_activity(D.stats.frames - f0);
}

static void sniff_step(void)
{
    if (rf_mb_abort_check_idx((rf_src_t)D.sniff_rq.src, D.sniff_pin) || !rf_hook_sniff_active()) {
        sess_stop();
        c0_state();
        return;
    }
    alarm_check();
    rf_hook_sniff_step(RF_APP_SNIFF_CHUNK_US);
}

/* ---------------------------------------------------------------- loop */

/* rf_pers' dead-air threshold recalibration stops as soon as a request waits (S1 review fix) */
static bool req_waiting(void)
{
    return rf_mb_req_count(RF_LANE_FLASH) != 0u || rf_mb_req_count(RF_LANE_REQ) != 0u;
}

void rf_dispatch_init(void)
{
    tg_stop();
    uint8_t *p = (uint8_t *)&D;
    for (uint32_t i = 0; i < sizeof D; i++) p[i] = 0u;
#if RF2040_AIME_CMD
    aime_cmd_init(&D.aime);
#endif
#if RF2040_READER_CMD
    reader_cmd_init(&D.reader);
#endif
    p = (uint8_t *)&S;
    for (uint32_t i = 0; i < sizeof S; i++) p[i] = 0u;
    rf_pers_set_cal_cancel(req_waiting);
    /* the reader's threshold search and peak probe stop at once when the running request is aborted
     * (docs/c2-fix-contract.md §1 R2) */
    rf_reader_set_cancel(rf_dispatch_cur_aborted);
    c0_state();
}

bool rf_dispatch_iter(void)
{
    S.iters++;
    rf_status_beat();
#if RF2040_READER_CMD && RF2040_CARRIER_V1_0_0
    /* Close the idle window before even a raw transfer can inherit the field. */
    if (D.reader.open && !rf_leds_reader_gap(false)) return true;
#endif
    rf_req_t rq;
    if (D.def_n != 0u && def_pick(&rq)) {
        execute(&rq);
        return true;
    }
    if (rf_mb_req_pop(&rq)) {
        if (def_needed(&rq) && def_push(&rq)) return true;
        execute(&rq);
        return true;
    }
    if (D.cont) {
        cont_step();
        return true;
    }
    if (pn532_target_running()) {
        alarm_check();
        pn532_target_step();
        if (!pn532_target_running()) {
            D.tg_owner = 0u;
            c0_state();
        }
        return true;
    }
    if (D.sniff) {
        sniff_step();
        return true;
    }
    if (D.sess) {
        sess_step();
        return true;
    }
    S.idles++;
#if RF2040_READER_CMD && RF2040_CARRIER_V1_0_0
    if (D.reader.open) (void)rf_leds_reader_gap(true);
#endif
    rf_status_idle(true);
    if (rf_mb_req_count(RF_LANE_FLASH) == 0u && rf_mb_req_count(RF_LANE_REQ) == 0u) {
        DISP_WFE();
    }
    rf_status_idle(false);
    return false;
}

void rf_dispatch_main(void)
{
    for (;;) {
        (void)rf_dispatch_iter();
    }
}

bool rf_dispatch_cur_aborted(void)
{
    if (!D.cur_valid) return false;
    if (D.cur_pin != 0u) return rf_mb_abort_check_idx((rf_src_t)D.cur.src, D.cur_pin);
    return rf_mb_req_aborted(&D.cur);
}

void rf_dispatch_beat(void)
{
    rf_status_beat();
}

rf_sniff_ring_t *rf_dispatch_sniff_ring(void)
{
    return &s_sniff_ring;
}

void rf_dispatch_sniff_ring_set(bool ready)
{
    D.sniff_ring_ok = ready;
}

const rf_pers_stats_t *rf_dispatch_tag_stats(void)
{
    return &D.stats;
}

const rf_dispatch_stats_t *rf_dispatch_stats(void)
{
    return &S;
}

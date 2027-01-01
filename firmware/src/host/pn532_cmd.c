// SPDX-License-Identifier: MIT
/* PN532 command layer (docs/m3-design.md §6.2). Pure: no SDK, no libc calls (byte loops). See
 * pn532_cmd.h for the layering, the body convention and the status encoding. */
#include <stddef.h>
#include <stdatomic.h>

#include "pn532_cmd.h"
#include "pn532_isodep.h"
#include "pn532_target.h"

/* ---------------------------------------------------------------- small helpers (no libc) */
static void bzero8(void *d, uint32_t n)
{
    uint8_t *p = (uint8_t *)d;
    for (uint32_t i = 0; i < n; i++) p[i] = 0u;
}

static void bcopy8(uint8_t *d, const uint8_t *s, uint32_t n)   /* forward copy: d <= s or disjoint */
{
    for (uint32_t i = 0; i < n; i++) d[i] = s[i];
}

static bool beq(const uint8_t *a, const uint8_t *b, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++)
        if (a[i] != b[i]) return false;
    return true;
}

/* ---------------------------------------------------------------- pure helpers */
uint8_t pn532_status_from_rf(rf_status_t st)
{
    switch (st) {
    case RF_OK:        return PN532_ST_OK;
    case RF_NORESP:
    case RF_TIMEOUT:   return PN532_ST_TIMEOUT;
    case RF_CRCERR:    return PN532_ST_CRC;
    case RF_PARITYERR: return PN532_ST_PARITY;
    case RF_FRAMEERR:  return PN532_ST_FRAMING;
    case RF_COLLISION: return PN532_ST_COLLISION;
    case RF_OVERFLOW:  return PN532_ST_RF_OVERFLOW;
    case RF_FIELD_OFF: return PN532_ST_FIELD;
    case RF_AUTHERR:   return PN532_ST_AUTH;
    case RF_NAK:       return PN532_ST_AUTH;        /* [inf] MIFARE 4-bit NAK (§15.4) */
    case RF_PARAM:     return PN532_ST_NOT_ACCEPT;
    default:           return PN532_ST_NOT_ACCEPT;
    }
}

uint32_t pn532_timeout_nfc(uint8_t code)
{
    if (code == 0u || code > 16u) return PN532_WAIT_CAP_NFC;   /* "no timeout": the engine cap */
    uint32_t w = PN532_100US_NFC << (code - 1u);              /* 100 us * 2^(n-1) */
    return w > PN532_WAIT_CAP_NFC ? PN532_WAIT_CAP_NFC : w;
}

uint8_t pn532_ciu_flags(const pn532_t *p, uint8_t proto, uint8_t *tx_last_bits)
{
    uint8_t f = 0u;
    if (p->ciu[PN532_CIU_TXMODE] & 0x80u) f |= RF_XF_TX_CRC;
    if (p->ciu[PN532_CIU_RXMODE] & 0x80u) f |= RF_XF_RX_CRC;
    uint8_t tlb = 0u;
    if (proto == RF_RD_14A) {
        /* ParityDisable: no parity generated on TX and the received parity bit is handled like a
         * data bit (PN532 CIU ManualRCV) -> both directions raw (§15.4: RX_RAW_PAR added) */
        if (p->ciu[PN532_CIU_MANUALRCV] & 0x10u) f |= (uint8_t)(RF_XF_PARITY_OFF | RF_XF_RX_RAW_PAR);
        tlb = (uint8_t)(p->ciu[PN532_CIU_BITFRAMING] & 0x07u);
    }
    if (tx_last_bits) *tx_last_bits = tlb;
    return f;
}

uint16_t pn532_build_status(uint8_t cmd, uint8_t st, uint8_t *out)
{
    /* TgInitAsTarget starts with Mode. A status here looks like a successful activation. */
    if (cmd == PN532_CMD_TG_INIT) return 0u;
    out[0] = PN532_TFI_PN;
    out[1] = (uint8_t)(cmd + 1u);
    out[2] = (cmd == PN532_CMD_IN_LIST_PASSIVE || cmd == PN532_CMD_IN_AUTO_POLL) ? 0u : st;
    return 3u;
}

uint32_t pn532_baud_from_code(uint8_t code)
{
    if (code == 0x04u) return 115200u;
    if (code == 0x07u) return 921600u;
    return 0u;
}

/* ---------------------------------------------------------------- instance */
void pn532_init(pn532_t *p)
{
    bzero8(p, sizeof *p);
    p->max_retry_atr = 0xFFu;            /* UM0701 power-on defaults (RFConfiguration items 2, 4, 5) */
    p->max_retry_psl = 0x01u;
    p->max_retry_passive = 0xFFu;
    p->max_rty_com = 0x00u;
    p->t_atr = 0x0Bu;                    /* 102.4 ms */
    p->t_retry = 0x0Au;                  /* 51.2 ms -> engine cap 50 ms */
    p->params = PN532_PAR_DEFAULT;
    p->ciu[PN532_CIU_MODE] = 0x3Bu;
    p->ciu[PN532_CIU_TXCONTROL] = 0x80u;
    p->ciu[0x05] = 0x40u;               /* TxAuto */
    p->ciu[0x39] = 0x26u;               /* FeLeeCa FIFOData reset value */
    p->ciu[PN532_CIU_TXMODE] = 0x80u;    /* 106 kbps type A, CRC on [inf] */
    p->ciu[PN532_CIU_RXMODE] = 0x80u;
    p->ciu[PN532_CIU_CONTROL] = 0x10u;   /* initiator */
    p->ciu[PN532_CIU_COLL] = 0xA0u;      /* ValuesAfterColl, CollPosNotValid */
    p->tg_proto = RF_RD_NONE;
    p->field_proto = RF_RD_NONE;
    p->wm_proto = RF_RD_NONE;
    p->baud_code = 0xFFu;
}

bool pn532_is_local(uint8_t cmd)
{
    if (pn532_is_target_cmd(cmd)) return false;
    switch (cmd) {
    case PN532_CMD_RF_CONFIGURATION:
    case PN532_CMD_POWER_DOWN:
    case PN532_CMD_IN_AUTO_POLL:
    case PN532_CMD_IN_SELECT:
    case PN532_CMD_IN_LIST_PASSIVE:
    case PN532_CMD_IN_DATA_EXCHANGE:
    case PN532_CMD_IN_COMMUNICATE_THRU:
    case PN532_CMD_IN_DESELECT:
    case PN532_CMD_IN_RELEASE:
        return false;
    default:
        return true;   /* the L rows, the "not supported" rows and unknown codes (no RF) */
    }
}

static bool is_unsupported(uint8_t cmd)
{
    switch (cmd) {
    case PN532_CMD_IN_JUMP_FOR_PSL: case PN532_CMD_IN_PSL: case PN532_CMD_IN_ATR:
    case PN532_CMD_IN_JUMP_FOR_DEP:
    case PN532_CMD_RF_REGULATION_TEST:
        return true;
    default:
        return false;
    }
}

/* the reader profile of the work mode: the regmap RFConfig high byte, 0 -> 14A (PN532 default) */
static uint8_t work_proto(const pn532_t *p)
{
    return p->wm_proto != RF_RD_NONE ? p->wm_proto : (uint8_t)RF_RD_14A;
}

/* Do not infer a profile from the reset values. The register tunnel can
 * select profiles outside the PN532 set, including ISO 15693. */
static uint8_t raw_proto(const pn532_t *p)
{
    if (p->ciu_profile) {
        const uint8_t tx = p->ciu[PN532_CIU_TXMODE] & 0x73u;
        const uint8_t rx = p->ciu[PN532_CIU_RXMODE] & 0x73u;
        if (tx != rx) return RF_RD_NONE;
        switch (tx) {
        case 0x00u: return RF_RD_14A;
        case 0x03u: return RF_RD_14B;
        case 0x12u: return RF_RD_FELICA212;
        case 0x22u: return RF_RD_FELICA424;
        default: return RF_RD_NONE;
        }
    }
    return p->tg_active ? p->tg_proto : work_proto(p);
}

static void release_target(pn532_t *p, bool field_lost)
{
    if ((p->tg_active || p->tg_sleeping) && field_lost) p->tg_released = 1u;
    p->tg_sleeping = false;
    p->tg_resume_iso_dep = false;
    p->mf_authenticated = false;
    p->tg_active = 0u;
    p->tg_uid_len = 0u;
    p->tg_sak = 0u;
    p->tg_iso_dep = 0u;
}

void pn532_field_failed(pn532_t *p, rf_status_t st)
{
    /* A failed 1.0.0 idle check shuts down even a previously active field.
     * The next InList must enable it again, including for the old profile. */
    p->field_on = false;
    p->ciu[PN532_CIU_TXCONTROL] &= (uint8_t)~3u;
    p->field_proto = RF_RD_NONE;
    p->last_err = pn532_status_from_rf(st);
    release_target(p, true);
}

/* Never write to an unleased instance from core 0. This independent
 * snapshot carries no pointers and grants no permission to use RF. */
static _Atomic uint32_t owners;

void pn532_publish_owners(uint8_t reader, uint8_t target)
{
    atomic_store_explicit(&owners, reader | ((uint32_t)target << 8), memory_order_relaxed);
}

void pn532_sync_owner(pn532_t *p, uint8_t src)
{
    const uint32_t snapshot = atomic_load_explicit(&owners, memory_order_relaxed);
    if (p->field_on && (snapshot & 0xffu) != src + 1u) pn532_field_failed(p, RF_FIELD_OFF);
    if (p->target_mode && (snapshot >> 8) != src + 1u) {
        p->target_mode = false;
        p->last_err = PN532_ST_RELEASED;
    }
}

/* ---------------------------------------------------------------- regmap tunnel (own cursor) */
#define RM_DATA_PORT 0x0100u
#define RM_RFCONFIG_HI 0x0009u

void pn532_prepare_lend(pn532_t *p, rm_t *rm, rm_cursor_t *cur)
{
    if (rm == 0 || cur == 0) return;
    cur->addr = RM_RFCONFIG_HI;
    cur->idx = 0u;
    p->wm_proto = rm_read_at(rm, cur);
}

typedef struct { uint8_t open; uint16_t start, cnt; } tun_txn_t;

/* next address that continues the open virtual transaction: the data port streams at one address */
static uint16_t tun_next(const tun_txn_t *t)
{
    return t->start == RM_DATA_PORT ? (uint16_t)RM_DATA_PORT : (uint16_t)(t->start + t->cnt);
}

static void tun_commit(rm_t *rm, rm_cursor_t *cur, tun_txn_t *t)
{
    if (t->open && t->cnt != 0u) rm_commit_at(rm, cur, t->start, t->cnt);
    t->open = 0u;
}

static uint8_t ciu_read(const pn532_t *p, uint8_t r)
{
    uint8_t v = p->ciu[r];
    if (r == PN532_CIU_STATUS2)
        v = (uint8_t)((v & ~0x08u) | (p->tg_active && p->mf_authenticated ? 0x08u : 0u));
    return v;
}

/* ---------------------------------------------------------------- local commands (core1) */
static uint16_t local_read_register(pn532_t *p, rm_t *rm, rm_cursor_t *cur, const uint8_t *in, uint16_t n,
                                    uint8_t *out)
{
    if (n < 4u || ((n - 2u) & 1u) != 0u) return 0u;
    uint16_t o = 2u;
    tun_txn_t t = { 0u, 0u, 0u };
    for (uint16_t i = 2u; i + 1u < n; i += 2u) {
        uint16_t a = (uint16_t)((uint16_t)in[i] << 8 | in[i + 1u]);
        uint8_t v = 0u;
        if (a >= PN532_CIU_BASE && a < PN532_CIU_BASE + PN532_CIU_LEN) {
            v = ciu_read(p, (uint8_t)(a - PN532_CIU_BASE));
            t.open = 0u;
        } else if (a < PN532_RM_ADDR_END && rm != 0 && cur != 0) {
            if (!(t.open && a == tun_next(&t))) {   /* a new virtual read: re-anchor the cursor */
                cur->addr = a;
                cur->idx = 0u;
                t.open = 1u; t.start = a; t.cnt = 0u;
            }
            v = rm_read_at(rm, cur);
            t.cnt++;
        } else {
            t.open = 0u;                            /* other addresses read 0x00 */
        }
        out[o++] = v;
    }
    return o;
}

static uint16_t local_write_register(pn532_t *p, rm_t *rm, rm_cursor_t *cur, const uint8_t *in, uint16_t n)
{
    if (n < 5u || ((n - 2u) % 3u) != 0u) return 0u;
    bool tun = rm != 0 && cur != 0;
    bool rfcfg = false;
    tun_txn_t t = { 0u, 0u, 0u };
    for (uint16_t i = 2u; i + 2u < n; i += 3u) {
        uint16_t a = (uint16_t)((uint16_t)in[i] << 8 | in[i + 1u]);
        uint8_t v = in[i + 2u];
        if (a >= PN532_CIU_BASE && a < PN532_CIU_BASE + PN532_CIU_LEN) {
            if (tun) tun_commit(rm, cur, &t);
            p->ciu[a - PN532_CIU_BASE] = v;
            if (a == PN532_CIU_BASE + PN532_CIU_TXMODE || a == PN532_CIU_BASE + PN532_CIU_RXMODE)
                p->ciu_profile = true;
        } else if (a < PN532_RM_ADDR_END && tun) {
            if (!(t.open && a == tun_next(&t))) {   /* consecutive triplets form one transaction */
                tun_commit(rm, cur, &t);
                cur->addr = a;
                cur->idx = 0u;
                t.open = 1u; t.start = a; t.cnt = 0u;
            }
            rm_write_at(rm, cur, v);
            t.cnt++;
            if (a == 0x0008u || a == RM_RFCONFIG_HI) {
                rfcfg = true;
                p->ciu_profile = false;
            }
        } else {
            if (tun) tun_commit(rm, cur, &t);       /* other addresses: ignored */
        }
    }
    if (tun) {
        tun_commit(rm, cur, &t);
        if (rfcfg) pn532_prepare_lend(p, rm, cur);  /* work mode (T5.3) visible to the next R command */
    }
    return 2u;
}

static uint16_t local_general_status(const pn532_t *p, uint8_t *out)
{
    uint16_t o = 2u;
    out[o++] = p->last_err;
    out[o++] = p->field_on ? 1u : 0u;
    out[o++] = p->tg_active ? 1u : 0u;
    if (p->tg_active) {
        const uint8_t rate = p->tg_proto == RF_RD_FELICA212 ? 1u : p->tg_proto == RF_RD_FELICA424 ? 2u : 0u;
        out[o++] = 1u;                          /* Tg */
        out[o++] = rate;                       /* BrRx: 106 / 212 / 424 */
        out[o++] = rate;                       /* BrTx */
        out[o++] = rate ? 0x10u : 0x00u;       /* FeliCa / 14443-3 A and B */
    }
    out[o++] = 0x00u;                           /* SAM status */
    return o;
}

uint16_t pn532_local_exec(pn532_t *p, rm_t *rm, rm_cursor_t *cur, const uint8_t *in, uint16_t n, uint8_t *out)
{
    if (n < 2u || in[0] != PN532_TFI_HOST) return 0u;
    uint8_t cmd = in[1];
    out[0] = PN532_TFI_PN;
    out[1] = (uint8_t)(cmd + 1u);
    switch (cmd) {
    case PN532_CMD_DIAGNOSE:
        if (n < 3u) return 0u;
        if (in[2] == 0x00u) {                   /* communication line test: echo NumTst + data */
            bcopy8(out + 2, in + 2, (uint32_t)(n - 2u));
            return n;
        }
        return pn532_build_status(cmd, PN532_ST_NOT_ACCEPT, out);
    case PN532_CMD_GET_FIRMWARE_VERSION:
        if (n != 2u) return 0u;
        out[2] = 0x32u; out[3] = 0x01u; out[4] = 0x06u; out[5] = 0x07u;   /* IC, Ver, Rev, Support */
        return 6u;
    case PN532_CMD_GET_GENERAL_STATUS:
        if (n != 2u) return 0u;
        return local_general_status(p, out);
    case PN532_CMD_READ_REGISTER:
        return local_read_register(p, rm, cur, in, n, out);
    case PN532_CMD_WRITE_REGISTER:
        return local_write_register(p, rm, cur, in, n);
    case PN532_CMD_READ_GPIO:
        if (n != 2u) return 0u;
        out[2] = p->gpio[0];
        out[3] = p->gpio[1];
        out[4] = 0u;  /* virtual interface selection inputs */
        return 5u;
    case PN532_CMD_WRITE_GPIO:
        if (n != 4u) return 0u;
        /* Latch each enabled port separately. These values never drive board pins. */
        for (unsigned i = 0; i < 2u; i++)
            if (in[2u + i] & 0x80u) p->gpio[i] = in[2u + i] & 0x7Fu;
        return 2u;
    case PN532_CMD_SET_SERIAL_BAUD_RATE:
        if (n != 3u) return 0u;
        if (pn532_baud_from_code(in[2]) == 0u) return pn532_build_status(cmd, PN532_ST_NOT_ACCEPT, out);
        p->baud_code = in[2];                   /* applied after the host's ACK of this answer */
        return 2u;
    case PN532_CMD_SET_PARAMETERS:
        if (n != 3u) return 0u;
        p->params = in[2];
        return 2u;
    case PN532_CMD_SAM_CONFIGURATION:
        if (n < 3u || n > 5u) return 0u;
        if (in[2] != 0x01u) return pn532_build_status(cmd, PN532_ST_NOT_ACCEPT, out);
        p->sam_done = true;
        return 2u;
    default:
        if (is_unsupported(cmd)) return pn532_build_status(cmd, PN532_ST_NOT_ACCEPT, out);
        return 0u;                              /* unknown code, or an R command: syntax error frame */
    }
}

/* ---------------------------------------------------------------- R commands (core0) */
static bool be_aborted(const pn532_be_t *be, void *c)
{
    return be->abort != 0 && be->abort(c);
}

static uint8_t clamp_code(uint8_t v) { return v > 16u ? 16u : v; }

static uint16_t rf_configuration(pn532_t *p, const pn532_be_t *be, void *c, const uint8_t *in, uint16_t n)
{
    if (n < 4u) return 0u;
    uint8_t item = in[2];
    const uint8_t *d = in + 3;
    uint16_t dn = (uint16_t)(n - 3u);
    switch (item) {
    case 0x01u:                                 /* RF field; bit1 AutoRFCA ignored */
        if (d[0] & 0x01u) {
            uint8_t proto = work_proto(p);
            rf_status_t st = be->field(c, (rf_rd_proto_t)proto, true);
            if (st == RF_OK) {
                if (p->field_on && p->field_proto != proto) release_target(p, true);
                p->field_on = true;
                p->ciu[PN532_CIU_TXCONTROL] |= 3u;
                p->field_proto = proto;
                p->last_err = PN532_ST_OK;
            } else if (st == RF_PARAM) {
                /* An unsupported work mode is rejected before touching the old field. */
                p->last_err = pn532_status_from_rf(st);
            } else {
                pn532_field_failed(p, st);
            }
        } else {
            uint8_t proto = p->field_proto != RF_RD_NONE ? p->field_proto : work_proto(p);
            (void)be->field(c, (rf_rd_proto_t)proto, false);
            p->field_on = false;
            p->ciu[PN532_CIU_TXCONTROL] &= (uint8_t)~3u;
            release_target(p, true);
        }
        return 2u;
    case 0x02u:                                 /* RFU, ATR_RES timeout, retry timeout */
        if (dn < 3u) return 0u;
        p->t_atr = clamp_code(d[1]);
        p->t_retry = clamp_code(d[2]);
        return 2u;
    case 0x04u:                                 /* MaxRtyCOM */
        p->max_rty_com = d[0];
        return 2u;
    case 0x05u:                                 /* MxRtyATR, MxRtyPSL, MxRtyPassiveActivation */
        if (dn < 3u) return 0u;
        p->max_retry_atr = d[0];
        p->max_retry_psl = d[1];
        p->max_retry_passive = d[2];
        return 2u;
    case 0x0Au: case 0x0Bu: case 0x0Cu: case 0x0Du: {   /* analog settings: stored, no effect */
        uint8_t *dst = item == 0x0Au ? p->an_a : item == 0x0Bu ? p->an_f : item == 0x0Cu ? p->an_b : p->an_dep;
        uint32_t cap = item == 0x0Au ? sizeof p->an_a : item == 0x0Bu ? sizeof p->an_f :
                       item == 0x0Cu ? sizeof p->an_b : sizeof p->an_dep;
        bcopy8(dst, d, dn < cap ? dn : cap);
        return 2u;
    }
    default:
        return 0u;                              /* any other item: syntax error frame */
    }
}

static bool uid_len_ok(uint16_t l) { return l == 4u || l == 7u || l == 10u; }

bool pn532_in_list_valid(const uint8_t *in, uint16_t n)
{
    if (n < 4u || in[2] < 1u || in[2] > 2u || in[3] > 4u) return false;
    const uint16_t len = n - 4u;
    switch (in[3]) {
    case 0u:
        /* Also accept the original rf2040 form with the cascade tags removed. */
        return !len || uid_len_ok(len) || (len == 8u && in[4] == 0x88u) ||
               (len == 12u && in[4] == 0x88u && in[8] == 0x88u);
    case 1u: case 2u:
        return !len || (len == 5u && !in[4] && in[7] <= 2u && in[8] <= 15u &&
                        !(in[8] & (in[8] + 1u)));
    case 3u: return len <= 1u;
    default: return true;
    }
}

/* InListPassiveTarget accepts both the PN532 wire form and a plain UID.
 * Only the wire form carries CT at the start of non-final levels. */
static uint8_t plain_uid(const uint8_t *filter, uint16_t len, uint8_t *uid)
{
    if (len == 12u) {
        bcopy8(uid, filter + 1, 3u);
        bcopy8(uid + 3, filter + 5, 7u);
        return 10u;
    }
    if (len == 8u) { ++filter; --len; }
    bcopy8(uid, filter, len);
    return (uint8_t)len;
}

static rf_status_t poll_424(const pn532_be_t *be, void *c, const uint8_t *params, uint8_t *r, uint16_t *n)
{
    uint8_t tx[6] = { 6u };
    bcopy8(tx + 1, params, 5u);
    const rf_xfer_job_t j = { .proto = RF_RD_FELICA424, .flags = RF_XF_TX_CRC | RF_XF_RX_CRC,
        .slot = params[4], .tx = tx, .tx_len = sizeof tx, .rx = r, .rx_max = *n };
    rf_xfer_out_t o = {0};
    const rf_status_t rc = be->xfer(c, &j, &o);
    if (o.rx_len > *n) return RF_OVERFLOW;
    *n = o.rx_len;
    return rc;
}

/* Reset a card that may have changed state despite a lost reply. Keep
 * the indirect calls in the existing stack-depth check roots. */
static inline __attribute__((always_inline)) rf_status_t cycle_field(const pn532_be_t *be, void *c,
                                                                     rf_rd_proto_t proto)
{
    (void)be->field(c, proto, false);
    return be->field(c, proto, true);
}

/* One activation only. The caller controls retry count, cadence and output format.
 * A failed reselect never transfers the old selection to a different card. */
static uint16_t list_one(pn532_t *p, const pn532_be_t *be, void *c, uint8_t brty,
                         const uint8_t *id, uint16_t idn, uint8_t *out, bool reselect, bool rats)
{
    out[2] = 0u;
    uint8_t proto = brty == 0u ? RF_RD_14A : brty == 1u ? RF_RD_FELICA212 :
                    brty == 2u ? RF_RD_FELICA424 : RF_RD_14B;
    if (!p->field_on || p->field_proto != proto) {
        rf_status_t fs = be->field(c, (rf_rd_proto_t)proto, true);
        if (fs != RF_OK) {
            pn532_field_failed(p, fs);
            return 3u;                          /* no field: nothing to list, no retry */
        }
        p->field_on = true;
        p->field_proto = proto;
        p->ciu[PN532_CIU_TXCONTROL] |= 3u;
    }

    rf_status_t st = RF_NORESP;
    bool found = false;
    uint16_t o = 4u;                            /* D5 4B NbTg Tg ... */
    if (brty == 0x00u) {
        uint8_t uid[10], atqa[2] = { 0u, 0u }, sak = 0u, al = 0u;
        const uint8_t wanted = plain_uid(id, idn, uid);
        uint8_t ul = wanted;
        /* Keep the normalized UID for verification even with a backend
         * that returns the first card it sees. The reply overwrites it. */
        bcopy8(out + 8, uid, wanted);

        uint8_t *ats = out + 18;                /* the furthest the ATS can start; moved down below */
        /* REQA, not WUPA (review fix, §15.11 D-S4.13): a HALTed card stays silent, as libnfc's
         * nfc_initiator_list_passive_targets loop (select, InDeselect = HLTA, select again, stop at a UID
         * seen before) needs to list a second card; a field cycle (RFConfiguration item 1) wakes it */
        st = be->a_activate(c, reselect || idn, uid, &ul, atqa, &sak, rats ? ats : 0, &al);
        if (st == RF_OK && uid_len_ok(ul) && (!wanted || (wanted == ul && beq(out + 8, uid, ul)))) {
            if (!rats || !(sak & 0x20u)) al = 0u;
            if (al > PN532_ATS_MAX) al = (uint8_t)PN532_ATS_MAX;
            out[o++] = atqa[1];                 /* SENS_RES as the PN532 sends it: MSB first */
            out[o++] = atqa[0];
            out[o++] = sak;
            out[o++] = ul;
            uint16_t ats_at = (uint16_t)(o + ul);
            p->tg_iso_dep = pn532_iso_ats(p, ats, al);
            bcopy8(out + ats_at, ats, al);      /* ats_at <= 18: forward copy is safe */
            bcopy8(out + o, uid, ul);
            o = (uint16_t)(ats_at + al);
            p->tg_sak = sak;
            bcopy8(p->tg_uid, uid, ul);
            p->tg_uid_len = ul;
            found = true;
        } else if (st == RF_OK) {
            st = RF_NORESP;                     /* another UID than the requested one */
        }
    } else if (brty == 1u || brty == 2u) {
        static const uint8_t default_poll[5] = { 0, 0xFF, 0xFF, 1, 0 };
        if (!idn) id = default_poll;
        uint16_t sc = (uint16_t)((uint16_t)id[1] << 8 | id[2]);
        uint8_t r[24];
        uint16_t rn = sizeof r;
        st = brty == 1u ? be->f_poll(c, sc, id[3], id[4], r, &rn) : poll_424(be, c, id, r, &rn);
        if (st == RF_OK && reselect && (rn < 10u || !beq(p->tg_uid, r + 2, 8u))) st = RF_NORESP;
        if (st == RF_OK && (rn == 18u || rn == 20u) && r[0] == rn && r[1] == 0x01u) {
            bcopy8(p->tg_poll, id, 5u);
            bcopy8(out + o, r, rn);             /* POL_RES: LEN 01 IDm PMm [RD] */
            o = (uint16_t)(o + rn);
            bcopy8(p->tg_uid, r + 2, 8u);
            p->tg_uid_len = 8u;
            found = true;
        } else if (st == RF_OK) {
            st = RF_FRAMEERR;
        }
    } else {
        uint8_t a[16];
        uint16_t an = sizeof a;
        const uint8_t afi = idn ? id[0] : 0u;
        st = be->b_reqb(c, afi, a, &an);
        if (st == RF_OK && reselect && (an < 5u || !beq(p->tg_uid, a + 1, 4u))) st = RF_NORESP;
        if (st == RF_OK && an >= 12u && an <= sizeof a && a[0] == 0x50u) {
            p->tg_poll[0] = afi;
            bcopy8(out + o, a, an);             /* ATQB */
            o = (uint16_t)(o + an);
            o += pn532_iso_attrib(p, be, c, a, an, out + o);
            bcopy8(p->tg_uid, a + 1, 4u);       /* PUPI */
            p->tg_uid_len = 4u;
            found = true;
        } else if (st == RF_OK) {
            st = RF_FRAMEERR;
        }
    }
    if (found && reselect && p->tg_resume_iso_dep && !p->tg_iso_dep) {
        /* UID/PUPI matched, but the previous APDU link is still down.
         * Keep the sleeping identity so another InSelect can retry. */
        st = cycle_field(be, c, (rf_rd_proto_t)proto);
        if (st != RF_OK) pn532_field_failed(p, st);
        else p->last_err = PN532_ST_TIMEOUT;
        return 3u;
    }
    p->last_err = pn532_status_from_rf(st);
    if (found) {
        p->tg_active = 1u;
        p->tg_sleeping = false;
        p->tg_resume_iso_dep = false;
        p->tg_released = 0u;
        p->ciu[PN532_CIU_TXMODE] = p->ciu[PN532_CIU_RXMODE] =
            brty == 0u ? 0x80u : brty == 1u ? 0x92u : brty == 2u ? 0xA2u : 0x83u;
        p->ciu_profile = false;
        p->tg_proto = proto;
        p->last_err = PN532_ST_OK;
        out[2] = 1u;                            /* NbTg */
        out[3] = 1u;                            /* Tg */
        return o;
    }
    return 3u;
}

static uint16_t in_list_passive(pn532_t *p, const pn532_be_t *be, void *c, const uint8_t *in, uint16_t n,
                                uint8_t *out, uint32_t *attempt)
{
    if (!pn532_in_list_valid(in, n)) return 0u;
    out[2] = 0u;
    if (in[3] == 4u) return 3u; /* Jewel */
    if (!*attempt) release_target(p, false);
    else if (be_aborted(be, c)) return 3u;
    uint16_t r = list_one(p, be, c, in[3], in + 4, n - 4u, out, false,
                          (p->params & PN532_PAR_AUTO_RATS) != 0u);
    if (r > 3u || !p->field_on) return r;
    if (p->max_retry_passive == 0xFFu || *attempt < p->max_retry_passive) {
        /* An unlimited search must never wrap to zero (first attempt,
         * which resets the target and skips the retry abort check). */
        if (*attempt != UINT32_MAX) (*attempt)++;
        return PN532_EXEC_AGAIN;               /* one attempt per dispatcher step (§3.3) */
    }
    return 3u;
}

static bool is_mf1_classic(uint8_t sak) { return (sak & 0x08u) != 0u && (sak & 0x20u) == 0u; }

static bool mf1_cmd_ok(uint8_t cmd)
{
    switch (cmd) {
    case 0x60u: case 0x61u: case 0x30u: case 0xA0u: case 0xC0u: case 0xC1u: case 0xC2u: case 0xB0u:
        return true;
    default:
        return false;
    }
}

static void ciu_after_xfer(pn532_t *p, rf_status_t st, const rf_xfer_out_t *o)
{
    uint8_t e = 0u;
    if (st == RF_OVERFLOW) e |= 0x10u;
    if (st == RF_COLLISION) e |= 0x08u;
    if (st == RF_CRCERR) e |= 0x04u;
    if (st == RF_PARITYERR) e |= 0x02u;
    if (st == RF_FRAMEERR) e |= 0x01u;
    p->ciu[PN532_CIU_ERROR] = e;
    p->ciu[PN532_CIU_CONTROL] = (uint8_t)((p->ciu[PN532_CIU_CONTROL] & ~0x07u) | (o->rx_last_bits & 0x07u));
    /* Coll (CIU 0x633E): bit7 ValuesAfterColl kept; CollPos bits 4:0 = the first collided data bit
     * 1..32 (32 reads 0); CollPosNotValid (bit5) without a collision or beyond 32 bits, as the CIU does
     * (o->coll_pos: rf_reader.h, M3-S1b) */
    const uint16_t cp = o->coll_pos;
    const bool cp_ok = st == RF_COLLISION && cp >= 1u && cp <= 32u;
    p->ciu[PN532_CIU_COLL] = (uint8_t)((p->ciu[PN532_CIU_COLL] & 0x80u) |
                                       (cp_ok ? (uint8_t)(cp & 0x1Fu) : 0x20u));
}

static bool retryable(rf_status_t st) { return st == RF_NORESP || st == RF_TIMEOUT; }

/* status + data answer of InDataExchange / InCommunicateThru, with the MaxRtyCOM continuation */
static uint16_t data_answer(pn532_t *p, const pn532_be_t *be, void *c, rf_status_t st, uint16_t dn,
                            uint8_t *out, uint32_t *attempt, bool data_on_coll)
{
    if (retryable(st) && *attempt < p->max_rty_com && !be_aborted(be, c)) {
        (*attempt)++;
        return PN532_EXEC_AGAIN;
    }
    uint8_t s = pn532_status_from_rf(st);
    if (dn > PN532_BODY_MAX - 3u) { s = PN532_ST_BUF_OVERFLOW; dn = 0u; }
    p->last_err = s;
    out[2] = s;
    if (st == RF_OK || (data_on_coll && st == RF_COLLISION)) return (uint16_t)(3u + dn);
    return 3u;
}

static uint16_t xfer_raw(pn532_t *p, const pn532_be_t *be, void *c, uint8_t proto, uint8_t flags, uint8_t tlb,
                         const uint8_t *tx, uint16_t tn, uint8_t *out, rf_xfer_out_t *o, rf_status_t *st)
{
    rf_xfer_job_t j;
    j.proto = proto;
    j.flags = flags;
    j.tx_last_bits = tlb;
    j.egt = 0u;
    j.slot = 0u;
    j.fwi = 9u;
    j.tx_len = tn;
    j.rx_max = (uint16_t)(PN532_BODY_MAX - 3u);
    j.wait_nfc = pn532_timeout_nfc(p->t_retry);
    j.tx = tx;
    j.rx = out + 3;
    o->st = RF_NORESP; o->rx_len = 0u; o->rx_last_bits = 0u; o->sync_ok = 0u;
    *st = be->xfer(c, &j, o);
    ciu_after_xfer(p, *st, o);
    return o->rx_len;
}

/* one part of a two-part Ultralight write: TX CRC only, the answer must be the 4-bit ACK 0xA.
 * A 4-bit NAK -> RF_NAK (0x14); no answer keeps RF_NORESP/RF_TIMEOUT (0x01, MaxRtyCOM); a full-byte
 * answer where only an ACK is legal is treated as a NAK. */
static rf_status_t ul_ack_xfer(pn532_t *p, const pn532_be_t *be, void *c, const uint8_t *tx, uint16_t tn,
                               uint8_t *out)
{
    rf_status_t st;
    rf_xfer_out_t o;
    (void)xfer_raw(p, be, c, RF_RD_14A, RF_XF_TX_CRC, 0u, tx, tn, out, &o, &st);
    if (o.rx_len == 1u && o.rx_last_bits == 4u) return (out[3] & 0x0Fu) == 0x0Au ? RF_OK : RF_NAK;
    return st == RF_OK ? RF_NAK : st;
}

static uint16_t in_data_exchange(pn532_t *p, const pn532_be_t *be, void *c, const uint8_t *in, uint16_t n,
                                 uint8_t *out, uint32_t *attempt)
{
    if (n < 4u) return 0u;
    uint8_t tg = in[2];
    const uint8_t *d = in + 3;
    uint16_t dn = (uint16_t)(n - 3u);
    if ((tg & 0x0Fu) != 1u || !p->tg_active) {
        uint8_t s = p->tg_released ? PN532_ST_RELEASED : PN532_ST_NOT_ACCEPT;
        p->tg_released = 0u;
        p->last_err = s;
        return pn532_build_status(PN532_CMD_IN_DATA_EXCHANGE, s, out);
    }
    if (tg & 0x40u) return pn532_build_status(PN532_CMD_IN_DATA_EXCHANGE, PN532_ST_NOT_ACCEPT, out);  /* MI */
    rf_status_t st;
    rf_xfer_out_t o;
    uint16_t rn = 0u;
    if (p->tg_iso_dep) return pn532_iso_exchange(p, be, c, in, n, out);
    if (p->tg_proto == RF_RD_14A && is_mf1_classic(p->tg_sak)) {
        if (!mf1_cmd_ok(d[0])) return pn532_build_status(PN532_CMD_IN_DATA_EXCHANGE, PN532_ST_NOT_ACCEPT, out);
        rn = (uint16_t)(PN532_BODY_MAX - 3u);
        st = be->mf1(c, d, dn, out + 3, &rn);
        if (st != RF_OK || d[0] == 0x60u || d[0] == 0x61u)
            p->mf_authenticated = st == RF_OK;
        if (st != RF_OK) rn = 0u;
    } else if (p->tg_proto == RF_RD_14A && !(p->tg_sak & 0x20u) && d[0] == 0xA0u) {
        /* Ultralight / NTAG COMPATIBILITY_WRITE: two parts, each answered by a 4-bit ACK (MF0ICU1 / NTAG21x):
         * "A0 addr" + CRC -> ACK, then the 16 data bytes + CRC -> ACK (review fix, §15.4) */
        if (dn != 18u) return pn532_build_status(PN532_CMD_IN_DATA_EXCHANGE, PN532_ST_NOT_ACCEPT, out);
        st = ul_ack_xfer(p, be, c, d, 2u, out);
        if (st == RF_OK) st = ul_ack_xfer(p, be, c, d + 2, 16u, out);
        rn = 0u;
    } else if (p->tg_proto == RF_RD_14A && !(p->tg_sak & 0x20u)) {
        /* MIFARE Ultralight / NTAG: raw with CRC; WRITE (A2) answers a 4-bit ACK */
        bool ack_cmd = d[0] == 0xA2u;
        uint8_t fl = ack_cmd ? RF_XF_TX_CRC : (uint8_t)(RF_XF_TX_CRC | RF_XF_RX_CRC);
        rn = xfer_raw(p, be, c, RF_RD_14A, fl, 0u, d, dn, out, &o, &st);
        if (o.rx_len == 1u && o.rx_last_bits == 4u) {   /* 4-bit answer: ACK 0xA, else NAK */
            st = (out[3] & 0x0Fu) == 0x0Au ? RF_OK : RF_NAK;
            rn = 0u;
        }
    } else if (p->tg_proto == RF_RD_FELICA212 || p->tg_proto == RF_RD_FELICA424) {
        /* FeliCa: the host bytes verbatim (LEN included), CRC added/checked (rf2040 superset, §15.4) */
        rn = xfer_raw(p, be, c, p->tg_proto, (uint8_t)(RF_XF_TX_CRC | RF_XF_RX_CRC), 0u, d, dn, out, &o, &st);
    } else {
        /* RATS or ATTRIB did not establish an ISO-DEP link. */
        return pn532_build_status(PN532_CMD_IN_DATA_EXCHANGE, PN532_ST_NOT_ACCEPT, out);
    }
    return data_answer(p, be, c, st, rn, out, attempt, false);
}

static uint16_t in_communicate_thru(pn532_t *p, const pn532_be_t *be, void *c, const uint8_t *in, uint16_t n,
                                    uint8_t *out, uint32_t *attempt)
{
    if (n < 3u) return 0u;
    const uint8_t proto = raw_proto(p);
    if (!proto || (p->ciu[PN532_CIU_BITFRAMING] & 0x70u))
        return pn532_build_status(PN532_CMD_IN_COMMUNICATE_THRU, 0x10u, out);
    if (!p->field_on || p->field_proto != proto) {
        const rf_status_t rc = be->field(c, (rf_rd_proto_t)proto, true);
        if (rc != RF_OK) {
            if (rc != RF_PARAM) pn532_field_failed(p, rc);
            return pn532_build_status(PN532_CMD_IN_COMMUNICATE_THRU, pn532_status_from_rf(rc), out);
        }
        release_target(p, true);
        p->field_on = true;
        p->ciu[PN532_CIU_TXCONTROL] |= 3u;
        p->field_proto = proto;
    }
    p->mf_authenticated = false;
    uint8_t tlb;
    uint8_t fl = pn532_ciu_flags(p, proto, &tlb);
    rf_status_t st;
    rf_xfer_out_t o;
    uint16_t rn = xfer_raw(p, be, c, proto, fl, tlb, in + 2, (uint16_t)(n - 2u), out, &o, &st);
    return data_answer(p, be, c, st, rn, out, attempt, true);
}

static uint16_t in_release(pn532_t *p, const pn532_be_t *be, void *c, const uint8_t *in, uint16_t n,
                           uint8_t *out)
{
    if (n != 3u) return 0u;
    uint8_t cmd = in[1], tg = in[2];
    if (tg > 1u) return pn532_build_status(cmd, PN532_ST_NOT_ACCEPT, out);
    if (p->tg_active) {
        bool cycle = p->tg_proto != RF_RD_14A;
        if (p->tg_iso_dep) {
            /* review fix (§15.11): a PICC in ISO/IEC 14443-4 PROTOCOL state (it answered RATS) takes only
             * I / R / S blocks and ignores HLTA: S(DESELECT) C2 (CID 0, as RATS E0 50 set it) + CRC_A, the
             * C2 answer moves it to HALT (a field cycle or a WUPA wakes it; InList's REQA does not). No
             * answer within FWT_activation: field cycle (the backend keeps the field off for t_RESET, review
             * fix §15.11, so the PICC resets to IDLE). */
            static const uint8_t desel[1] = { 0xC2u };
            rf_xfer_job_t j;
            rf_xfer_out_t o;
            uint8_t rx[4];
            j.proto = p->tg_proto; j.flags = (uint8_t)(RF_XF_TX_CRC | RF_XF_RX_CRC); j.tx_last_bits = 0u;
            j.egt = 0u; j.slot = 0u; j.fwi = 0u; j.tx_len = 1u; j.rx_max = sizeof rx;
            j.wait_nfc = PN532_DESELECT_WAIT_NFC;
            j.tx = desel; j.rx = rx;
            const rf_status_t ds = be->xfer(c, &j, &o);
            cycle = p->tg_proto == RF_RD_14B || !(ds == RF_OK && o.rx_len == 1u && rx[0] == 0xC2u);
        } else if (p->tg_proto == RF_RD_14A) {  /* HLTA: 50 00 + CRC_A, no answer expected */
            static const uint8_t hlta[2] = { 0x50u, 0x00u };
            rf_xfer_job_t j;
            rf_xfer_out_t o;
            uint8_t rx[4];
            j.proto = RF_RD_14A; j.flags = RF_XF_TX_CRC; j.tx_last_bits = 0u; j.egt = 0u; j.slot = 0u;
            j.fwi = 9u; j.tx_len = 2u; j.rx_max = sizeof rx; j.wait_nfc = 10u * PN532_100US_NFC;
            j.tx = hlta; j.rx = rx;
            (void)be->xfer(c, &j, &o);
        }
        const rf_rd_proto_t proto = (rf_rd_proto_t)p->tg_proto;
        if (cmd == PN532_CMD_IN_DESELECT) {
            p->tg_sleeping = true;
            p->tg_resume_iso_dep = p->tg_iso_dep;
            p->tg_active = p->tg_iso_dep = 0u;
            p->mf_authenticated = false;
        } else {
            release_target(p, false);
        }
        if (cycle) {
            const rf_status_t st = cycle_field(be, c, proto);
            if (st != RF_OK) {
                pn532_field_failed(p, st);
                return pn532_build_status(cmd, p->last_err, out);
            }
        }
    }
    if (cmd == PN532_CMD_IN_RELEASE) {
        if (p->target_mode) pn532_target_stop();
        p->target_mode = false;
        release_target(p, false);
    }
    p->tg_released = 0u;
    return pn532_build_status(cmd, PN532_ST_OK, out);
}

static uint16_t in_select(pn532_t *p, const pn532_be_t *be, void *c, const uint8_t *in, uint16_t n,
                          uint8_t *out)
{
    if (n != 3u) return 0u;
    if (in[2] > 1u) return pn532_build_status(in[1], PN532_ST_NOT_ACCEPT, out);
    if (p->tg_active) return pn532_build_status(in[1], PN532_ST_OK, out);
    if (!p->tg_sleeping || !p->field_on) return pn532_build_status(in[1], PN532_ST_DESELECTED, out);
    const uint8_t brty = p->tg_proto == RF_RD_14A ? 0u : p->tg_proto == RF_RD_FELICA212 ? 1u :
                         p->tg_proto == RF_RD_FELICA424 ? 2u : 3u;
    const uint8_t *id = brty ? p->tg_poll : p->tg_uid;
    const uint16_t idn = brty ? 5u : p->tg_uid_len;
    /* A poll for type 20 forced RATS even with fAutomaticRATS cleared. */
    const bool rats = (p->params & PN532_PAR_AUTO_RATS) || (!brty && p->tg_resume_iso_dep);
    (void)list_one(p, be, c, brty, id, idn, out, true, rats);
    return pn532_build_status(in[1], p->last_err, out);
}

/* UM0701 §7.3.13. The activation backend has one target slot. A recognized
 * technology without an initiator (Jewel or DEP) can occur in a mixed list. */
static bool auto_poll_valid(const uint8_t *in, uint16_t n)
{
    if (n < 5u || n > 19u || !in[2] || !in[3] || in[3] > 15u) return false;
    for (uint16_t i = 4u; i < n; i++) {
        switch (in[i]) {
        case 0: case 1: case 2: case 3: case 4:
        case 0x10: case 0x11: case 0x12: case 0x20: case 0x23:
        case 0x40: case 0x41: case 0x42: case 0x80: case 0x81: case 0x82: break;
        default: return false;
        }
    }
    return true;
}

bool pn532_auto_poll_uses_rf(const uint8_t *in, uint16_t n)
{
    if (!auto_poll_valid(in, n)) return false;
    for (uint16_t i = 4u; i < n; i++) if (in[i] < 0x40u && in[i] != 4u) return true;
    return false;
}

static uint16_t in_auto_poll(pn532_t *p, const pn532_be_t *be, void *c, const uint8_t *in, uint16_t n,
                             uint8_t *out, uint32_t *attempt)
{
    static const uint8_t poll[5] = { 0, 0xFF, 0xFF, 0, 0 };
    out[2] = 0u;
    if (!*attempt) {
        if (!pn532_auto_poll_uses_rf(in, n)) return auto_poll_valid(in, n) ? 3u : 0u;
        release_target(p, false);
        p->poll_index = 4u;
        *attempt = 1u;
    } else {
        if (be_aborted(be, c)) return 3u;
        /* No blocking delay. The dispatcher must handle ACK, port closure
         * and a takeover throughout a long or endless poll. */
        if (p->poll_index == 4u && (int32_t)(pn532_tg_now_us() - p->next_poll_us) < 0)
            return PN532_EXEC_AGAIN;
    }
    while (p->poll_index < n) {
        const uint8_t type = in[p->poll_index++];
        if (type >= 0x40u || type == 4u) continue;
        const uint8_t brty = type & 7u;
        const bool rats = type == 0x20u || (p->params & PN532_PAR_AUTO_RATS);
        const uint16_t r = list_one(p, be, c, brty, poll, brty ? 5u : 0u, out, false, rats);
        if (!p->field_on) return 3u;
        if (r > 3u) {
            const uint8_t actual = brty == 0u ? ((p->tg_sak & 0x20u) ? 0x20u : 0x10u) :
                                   brty == 1u ? 0x11u : brty == 2u ? 0x12u : 0x23u;
            const bool require_iso = type == 0x20u || type == 0x23u;
            if ((type < 4u || type == actual) && (!require_iso || p->tg_iso_dep) &&
                r - 3u <= UINT8_MAX && r + 2u <= PN532_BODY_MAX) {
                /* Ln counts the bytes starting with Tg, as in InList. */
                for (uint16_t i = r; i > 3u; i--) out[i + 1u] = out[i - 1u];
                out[3] = actual;
                out[4] = (uint8_t)(r - 3u);
                return r + 2u;
            }
            /* A different card type or an incomplete activation may leave
             * the PICC selected. Reset it before trying the next type. */
            (void)be->field(c, (rf_rd_proto_t)p->field_proto, false);
            p->field_on = false;
            p->ciu[PN532_CIU_TXCONTROL] &= (uint8_t)~3u;
            release_target(p, false);
            out[2] = 0u;
        }
        if (p->poll_index < n) return PN532_EXEC_AGAIN;
    }
    if (in[2] != 0xFFu && *attempt >= in[2]) return 3u;
    if (*attempt != UINT32_MAX) (*attempt)++;
    p->next_poll_us = pn532_tg_now_us() + (uint32_t)in[3] * 150000u;
    p->poll_index = 4u;
    return PN532_EXEC_AGAIN;
}

uint16_t pn532_exec(pn532_t *p, const pn532_be_t *be, void *c, const uint8_t *in, uint16_t n, uint8_t *out,
                    uint32_t *attempt)
{
    if (n < 2u || in[0] != PN532_TFI_HOST) return 0u;
    uint8_t cmd = in[1];
    out[0] = PN532_TFI_PN;
    out[1] = (uint8_t)(cmd + 1u);
    if (be->beat) be->beat(c);
    if (pn532_is_target_cmd(cmd)) {
        if (cmd == PN532_CMD_TG_INIT && !*attempt && !pn532_target_init_valid(p, in, n)) return 0;
        if (cmd == PN532_CMD_TG_INIT && !*attempt && p->field_on) {
            const rf_status_t st = be->field(c, RF_RD_NONE, false);
            if (st != RF_OK) {
                pn532_field_failed(p, st);
                return 0;
            }
            p->field_on = false;
            p->field_proto = RF_RD_NONE;
            p->ciu[PN532_CIU_TXCONTROL] &= (uint8_t)~3u;
            release_target(p, false);
            p->tg_released = 0u;
        }
        return pn532_target_exec(p, in, n, out, attempt);
    }
    switch (cmd) {
    case PN532_CMD_DIAGNOSE:
        return n == 3u && in[2] == 6u ? pn532_iso_presence(p, be, c, out) : 0u;
    case PN532_CMD_POWER_DOWN:
        if (n < 3u || n > 4u) return 0u;
        if (p->target_mode) pn532_target_stop();
        p->target_mode = false;
        if (p->field_on) (void)be->field(c, (rf_rd_proto_t)p->field_proto, false);
        p->field_on = false;
        p->ciu[PN532_CIU_TXCONTROL] &= (uint8_t)~3u;
        release_target(p, false);
        return pn532_build_status(cmd, PN532_ST_OK, out);
    case PN532_CMD_IN_SELECT:           return in_select(p, be, c, in, n, out);
    case PN532_CMD_IN_AUTO_POLL:        return in_auto_poll(p, be, c, in, n, out, attempt);
    case PN532_CMD_RF_CONFIGURATION:    return rf_configuration(p, be, c, in, n);
    case PN532_CMD_IN_LIST_PASSIVE:     return in_list_passive(p, be, c, in, n, out, attempt);
    case PN532_CMD_IN_DATA_EXCHANGE:    return in_data_exchange(p, be, c, in, n, out, attempt);
    case PN532_CMD_IN_COMMUNICATE_THRU: return in_communicate_thru(p, be, c, in, n, out, attempt);
    case PN532_CMD_IN_DESELECT:
    case PN532_CMD_IN_RELEASE:          return in_release(p, be, c, in, n, out);
    default:                            return 0u;   /* local commands never reach core0 */
    }
}

uint16_t pn532_exec_finish(pn532_t *p, const uint8_t *in, uint16_t n, uint8_t *out)
{
    uint8_t cmd = n >= 2u ? in[1] : 0u;
    if (pn532_is_target_cmd(cmd)) p->target_mode = false;
    p->last_err = PN532_ST_TIMEOUT;
    return pn532_build_status(cmd, PN532_ST_TIMEOUT, out);
}

/* ---------------------------------------------------------------- session (core1) */
static void sess_send(pn532_sess_t *s, const uint8_t *b, uint16_t n)
{
    if (s->io != 0 && s->io->send != 0) (void)s->io->send(s->io->ctx, s->src, b, n);
}

static void sess_reply(pn532_sess_t *s, uint16_t n)   /* s->out[0..n) as a frame; 0 = error frame */
{
    s->last_n = (uint16_t)(n == 0u ? pn_build_error(s->last) : pn_build_frame(s->last, s->out, n));
    sess_send(s, s->last, s->last_n);
}

static void sess_abort(pn532_sess_t *s)
{
    if (!s->orphan) s->aborts++;
    s->orphan = 1u;
    if (s->io != 0 && s->io->abort_upto != 0) s->io->abort_upto(s->io->ctx, s->src, s->inflight);
}

bool pn532_sess_poll(pn532_sess_t *s)
{
    if (s->reinit) return false;
    if (!s->field_pending) return s->field_seq == 0u;
    /* A saturated lane can remain full for many polls. Keep one issue
     * number for this request across retries, as the regmap does. */
    if (!s->field_seq) s->field_seq = s->io->next_seq(s->io->ctx, s->src);
    const rf_req_t rq = { RF_OP_FIELD, s->src, s->field_seq,
                          { 0u, RF_RD_NONE, RF_FIELD_PN532_CLOSE }, NULL };
    if (s->io->post(s->io->ctx, &rq)) {
        s->field_pending = 0u;
    } else {
        s->posts_failed++;
    }
    return false;
}

static void sess_reinit(pn532_sess_t *s)
{
    const bool had_field = s->pn.field_on || s->pn.target_mode;
    pn532_init(&s->pn);
    s->reinit = 0u;
    /* Re-opening an idle port must not erase a previous failed post. */
    if (had_field && s->io && s->io->post && s->io->next_seq) {
        s->field_pending = 1u;
        (void)pn532_sess_poll(s);
    }
}

static void sess_process(pn532_sess_t *s, const uint8_t *body, uint16_t n)
{
    uint8_t ack[PN532_ACK_LEN];
    sess_send(s, ack, (uint16_t)pn_build_ack(ack));   /* before any work (UM0701) */
    s->frames++;
    s->pn.baud_code = 0xFFu;                          /* a new frame instead of the ACK cancels a baud change */
    if (n < 2u || body[0] != PN532_TFI_HOST) { sess_reply(s, 0u); return; }
    uint8_t cmd = body[1];
    /* The USB transport has no physical baud divider. Accept all documented HSU
     * rates on CDC without arming a UART speed change on the following ACK. */
    if (s->src == RF_SRC_CDC && cmd == PN532_CMD_SET_SERIAL_BAUD_RATE) {
        s->out[0] = PN532_TFI_PN;
        s->out[1] = cmd + 1u;
        sess_reply(s, n == 3u && body[2] <= 8u ? 2u : 0u);
        return;
    }
    if (pn532_body_is_local(body, n)) {
        pn532_sync_owner(&s->pn, s->src);
        sess_reply(s, pn532_local_exec(&s->pn, s->rm, &s->cur, body, n, s->out));
        return;
    }
    bcopy8(s->in, body, n);
    pn532_prepare_lend(&s->pn, s->rm, &s->cur);
    s->job.pn = &s->pn;
    s->job.in = s->in; s->job.n = n;
    s->job.out = s->out; s->job.out_max = (uint16_t)PN532_BODY_MAX;
    s->job.attempt = 0u;
    rf_req_t rq;
    rq.op = RF_OP_PN532; rq.src = s->src;
    rq.seq = (s->io != 0 && s->io->next_seq != 0) ? s->io->next_seq(s->io->ctx, s->src) : 1u;
    rq.a[0] = 0u; rq.a[1] = 0u; rq.a[2] = 0u; rq.p = &s->job;
    s->cmd = cmd;
    s->orphan = 0u;
    s->pn.lent = 1u;                                  /* the whole pn532_t goes with the job */
    s->inflight = rq.seq;
    if (s->io == 0 || s->io->post == 0 || !s->io->post(s->io->ctx, &rq)) {
        s->pn.lent = 0u;
        s->inflight = 0u;
        s->posts_failed++;
        sess_reply(s, pn532_build_status(cmd, PN532_ST_NOT_ACCEPT, s->out));   /* lane full (§3.1) */
    }
}

void pn532_sess_init(pn532_sess_t *s, uint8_t src, bool hsu, const pn532_sess_io_t *io, rm_t *rm)
{
    bzero8(s, sizeof *s);
    pn532_init(&s->pn);
    pn_rx_init(&s->rx);
    s->io = io;
    s->rm = rm;
    s->src = src;
    s->hsu = hsu ? 1u : 0u;
}

void pn532_sess_disconnect(pn532_sess_t *s)
{
    s->disconnects++;
    pn_rx_reset(&s->rx);
    s->held = 0u;
    s->last_n = 0u;                                   /* never resend the old session's answer */
    s->baud = 0u;
    if (s->inflight != 0u) {
        sess_abort(s);                                /* orphaned: its response is dropped */
        s->reinit = 1u;                               /* pn532_init + field off when it is back */
    } else {
        sess_reinit(s);
    }
}

uint32_t pn532_sess_rx(pn532_sess_t *s, const uint8_t *b, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        if (s->held || s->field_pending || s->field_seq) return i;
        pn_rx_ev_t e = pn_rx_byte(&s->rx, b[i]);
        if (s->rx.wake != s->wake_seen) {
            s->wake_seen = s->rx.wake;
            if (s->hsu && !s->inflight) pn532_sync_owner(&s->pn, s->src);
            if (s->hsu && (s->inflight != 0u || s->pn.target_mode)) pn532_sess_disconnect(s);   /* HSU wake-up while in flight */
        }
        switch (e) {
        case PN_RX_FRAME:
            if (s->inflight != 0u) {                  /* protocol violation: hold, abort the old one */
                s->held = 1u;
                sess_abort(s);
                return i + 1u;
            }
            sess_process(s, s->rx.body, s->rx.len);
            break;
        case PN_RX_ACK:
            s->acks++;
            if (s->inflight != 0u) {
                sess_abort(s);                        /* ACK-abort: no PN532 reply */
            } else if (s->pn.baud_code != 0xFFu) {
                s->baud = pn532_baud_from_code(s->pn.baud_code);
                s->pn.baud_code = 0xFFu;
            }
            break;
        case PN_RX_NACK:
            s->nacks++;
            if (s->inflight == 0u && s->last_n != 0u) sess_send(s, s->last, s->last_n);
            break;
        default:
            break;
        }
    }
    return n;
}

static void sess_resume_held(pn532_sess_t *s)
{
    if (!s->held || s->field_pending || s->field_seq) return;
    s->held = 0u;
    sess_process(s, s->rx.body, s->rx.len);
}

bool pn532_sess_rsp(pn532_sess_t *s, const rf_rsp_t *rs)
{
    if (rs->src != s->src) return false;
    if (rs->op == RF_OP_FIELD && !s->field_pending && s->field_seq && rs->seq == s->field_seq) {
        s->field_seq = 0u;
        if (rs->rc == RF_RC_ABORTED) s->field_pending = 1u;
        sess_resume_held(s);
        return true;
    }
    if (rs->op != RF_OP_PN532 || s->inflight == 0u || rs->seq != s->inflight) return false;
    s->inflight = 0u;
    s->pn.lent = 0u;
    if (s->orphan) {
        s->orphan = 0u;
        s->orphans++;
        /* Abort can race the final RF frame. If core0 already completed
         * the command, explicitly release that session before replaying
         * the held command, just as on disconnect. */
        if (!s->reinit && s->pn.target_mode && pn532_is_target_cmd(s->cmd)) {
            s->pn.target_mode = false;
            s->field_pending = 1u;
            (void)pn532_sess_poll(s);
        }
    } else if (rs->rc >= 0 && rs->rc <= (int32_t)PN532_BODY_MAX) {
        sess_reply(s, (uint16_t)rs->rc);
    } else if (rs->rc == RF_RC_REJECTED) {
        sess_reply(s, pn532_build_status(s->cmd, PN532_ST_NOT_ACCEPT, s->out));
    } else if (rs->rc > 0) {
        sess_reply(s, 0u);                            /* out of range: error frame */
    }                                                 /* RF_RC_ABORTED: no host reply */
    if (s->reinit) sess_reinit(s);
    sess_resume_held(s);
    return true;
}

uint32_t pn532_sess_take_baud(pn532_sess_t *s)
{
    uint32_t b = s->baud;
    s->baud = 0u;
    return b;
}

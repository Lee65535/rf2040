// SPDX-License-Identifier: MIT
/* NXP UM0701-02 §§7.3.14–21, passive NFC-A and NFC-F. The host can be much slower
 * than a reader. Anticollision, ATS/ATR, chaining and wait extensions run
 * on the tag path. The mailbox never retains a pointer to a host payload. */
#include "pn532_target.h"
#include <string.h>

#define TG_RAW 0u
#define TG_DEP 4u
#define TG_ISO 8u
#define TG_AIR 66u  /* ECMA-340 Fig. 12: F0, LEN and 64 bytes including CMD1/CMD2 */
#define TG_RAW_A 64u
#define TG_F_AIR 255u
#define TG_PARAM 0x10u
#define TG_DATA 262u
#define TG_BAD_STATE 0x25u
#define TG_WTX 2u
#define TG_TIMEOUT_US 155000u   /* FWI/WT = 9, 4096 * 512 / fc */
#define TG_RENEW_US 100000u    /* also precedes WT after a MetaData ACK */
#define TG_ISO_RENEW_US 30000u /* keep a 50 ms reader capture open between WTXs */
#define TG_POLL_US 32000u      /* 16 FeliCa slots end at 21.75 ms, then allow a follow-up */

_Static_assert(TG_AIR + 2u <= ISO14A_PICC_MAX_BYTES && TG_DATA + 3u <= PN532_BODY_MAX,
               "PN532 target buffers");

/* The owner address is only an identity token. Core 0 touches the instance
 * itself exclusively during pn532_target_exec, while it is lent. */
static struct {
    const pn532_t *owner;
    bool running, active, manual_atr;
    uint8_t mode, flags, params, state, error;
    uint8_t id3[10], gt[47], tk[48], ng, nt;
    bool enable_a, enable_f, polled, felica, fast, manual_rx;
    uint8_t fparams[18];   /* NFCID2t, PAD, system code */
    uint8_t first[TG_F_AIR], first_n;
    uint8_t seq, did, fsd, cid;
    bool use_cid;
    uint8_t rx[TG_DATA], tx[TG_DATA], last[TG_AIR];
    uint16_t rx_n, tx_n, sent;
    uint8_t last_n;
    bool ready, due, more, meta, awaiting_ack, extension;
    uint32_t poll_start, since;
} t;

/* The NFC-F callback executes with interrupts masked. Keep even the
 * variable-length copies in SRAM. Forward order also strips the leading
 * F0 in place (dst = src - 1). Volatile stores prevent a libc substitution. */
static void RF_RAMFUNC(tg_copy_forward)(volatile uint8_t *dst, const uint8_t *src, unsigned n)
{
    while (n--) *dst++ = *src++;
}

static bool RF_RAMFUNC(tg_idm_matches)(const uint8_t *p)
{
    for (unsigned i = 0; i < 8u; ++i) {
        if (p[i] != t.fparams[i]) return false;
    }
    return true;
}

static void RF_RAMFUNC(tg_deselect)(void *ctx)
{
    (void)ctx;
    if (t.active && !t.felica && !t.error) {
        t.error = PN532_ST_RELEASED;
        t.state &= 0x80u;
    }
}

static void RF_RAMFUNC(fail)(uint8_t status)
{
    t.error = status;
    t.state &= 0x80u;
}

/* PN532 removes the 106 kbit/s NFC-DEP start byte and length byte.
 * LEN counts itself. A 64-byte DEP payload also needs F0 and LEN. */
static uint8_t RF_RAMFUNC(dep_header)(uint8_t *b, uint8_t cmd, uint8_t pfb)
{
    b[0] = 0xF0u;
    b[2] = 0xD5u;
    b[3] = cmd;
    if (cmd == 7u) {
        b[4] = pfb | (t.did ? 4u : 0u);
        if (t.did) b[5] = t.did;
        return t.did ? 6u : 5u;
    }
    if (t.did) b[4] = t.did;
    return t.did ? 5u : 4u;
}

static uint8_t RF_RAMFUNC(dep_finish)(uint8_t *b, uint8_t n)
{
    b[1] = n - 1u;
    return n;
}

static uint8_t RF_RAMFUNC(atr_res)(uint8_t *b)
{
    dep_header(b, 1u, 0u);
    tg_copy_forward(b + 4, t.id3, 10);
    b[14] = t.did;
    b[15] = b[16] = 0u;  /* keep the activation bit rate */
    b[17] = 9u;          /* WT */
    b[18] = t.ng ? 2u : 0u;   /* LR 64, optional general bytes */
    tg_copy_forward(b + 19, t.gt, t.ng);
    return dep_finish(b, 19u + t.ng);
}

static uint8_t RF_RAMFUNC(activate)(const uint8_t *b, uint8_t n, uint8_t *tx, iso14a_pers_reply_t *r)
{
    uint8_t len = 0;
    if (r && !(t.flags & 2u) && (t.params & PN532_PAR_PICC) &&
        b[0] == 0xE0u) {
        if (n != 2u || (b[1] & 15u) == 15u) {
            r->next = ISO14A_PERS_IDLE;
            return 0;
        }
        const unsigned fsdi = b[1] >> 4;
        t.mode = TG_ISO;
        t.cid = b[1] & 15u;
        t.use_cid = t.cid != 0u;
        t.fsd = fsdi < 5u ? 16u + 8u * fsdi : 64u;
        len = 4u + t.nt;
        if (len + 2u > t.fsd) len = t.fsd - 2u;
        tx[0] = len;
        tx[1] = 0x65u;    /* FSCI 5 = 64 bytes, TB(1) and TC(1) */
        tx[2] = 0x90u;    /* FWI 9 */
        tx[3] = 2u;       /* CID, no NAD */
        tg_copy_forward(tx + 4, t.tk, len - 4u);
    } else if (!(t.flags & 4u) && n >= 18u && b[0] == 0xF0u &&
               b[1] == n - 1u && b[2] == 0xD4u && b[3] == 0u && b[14] <= 14u &&
               ((b[17] & 2u) != 0u) == (n > 18u)) {
        t.mode = TG_DEP;
        t.did = b[14];
        t.manual_atr = !(t.params & PN532_PAR_AUTO_ATR_RES);
        if (!t.manual_atr) len = atr_res(tx);
        b += 2;
        n -= 2;
    } else if ((t.flags & 6u) || b[0] == 0xF0u || n > TG_RAW_A) {
        if (r) r->next = ISO14A_PERS_IDLE;
        return 0;
    } else {
        t.mode = TG_RAW;
        t.due = true;
    }
    t.active = true;
    t.state = t.mode == TG_ISO ? 0x81u : 1u;
    tg_copy_forward(t.first, b, n);
    t.first_n = n;
    return len;
}

static uint8_t RF_RAMFUNC(iso_header)(uint8_t *b, uint8_t pcb)
{
    b[0] = pcb | (t.use_cid ? 8u : 0u);
    if (t.use_cid) b[1] = t.cid;
    return t.use_cid ? 2u : 1u;
}

static uint8_t RF_RAMFUNC(extend_wait)(uint8_t *b)
{
    const bool dep = t.mode == TG_DEP;
    unsigned n = dep ? dep_header(b, 7u, 0x90u) : iso_header(b, 0xF2u);
    b[n++] = TG_WTX;
    t.extension = true;
    t.since = pn532_tg_now_us();
    return dep ? dep_finish(b, n) : n;
}

static void RF_RAMFUNC(advance)(void)
{
    t.seq = (t.seq + 1u) & (t.mode == TG_DEP ? 3u : 1u);
}

static uint8_t RF_RAMFUNC(next_block)(uint8_t *b)
{
    const bool dep = t.mode == TG_DEP;
    const unsigned h = dep ? dep_header(b, 7u, t.seq) : iso_header(b, 2u | t.seq);
    /* FSD includes the CRC. The NFC-DEP LEN includes itself. */
    const unsigned cap = (dep ? TG_AIR : t.fsd - 2u) - h;
    unsigned n = t.tx_n - t.sent;
    if (n > cap) n = cap;
    tg_copy_forward(b + h, t.tx + t.sent, n);
    t.sent += n;
    t.awaiting_ack = t.sent < t.tx_n || t.meta;
    if (t.awaiting_ack) b[dep ? 4 : 0] |= 0x10u;
    else {
        t.due = false;
        advance();
    }
    if (dep) dep_finish(b, n + h);
    t.last_n = n + h;
    tg_copy_forward(t.last, b, t.last_n);
    t.since = pn532_tg_now_us();
    return t.last_n;
}

static uint8_t RF_RAMFUNC(repeat)(uint8_t *tx)
{
    tg_copy_forward(tx, t.last, t.last_n);
    return t.last_n;
}

static uint8_t RF_RAMFUNC(acked)(uint8_t *tx)
{
    advance();
    if (t.sent < t.tx_n) return next_block(tx);
    t.awaiting_ack = false;   /* TgSetMetaData completed; host supplies next part */
    t.since = pn532_tg_now_us();
    return 0;
}

static uint8_t RF_RAMFUNC(receive_data)(const uint8_t *data, unsigned n, bool more, uint8_t *tx)
{
    if (t.ready || t.due || n > sizeof t.rx - t.rx_n) {
        fail(PN532_ST_BUF_OVERFLOW);
        return 0;
    }
    tg_copy_forward(t.rx + t.rx_n, data, n);
    t.rx_n += n;
    if (more && t.mode == TG_ISO) {
        /* ACK the accepted block. seq tracks the next PCD I-block. */
        advance();
        return iso_header(tx, 0xA2u | (t.seq ^ 1u));
    }
    t.ready = true;
    t.more = more;
    return extend_wait(tx);
}

static void RF_RAMFUNC(deselected)(void)
{
    t.state = (t.state & 0x80u) | 2u;
    t.error = PN532_ST_RELEASED;
}

static uint8_t iso_rx(const uint8_t *b, uint8_t n, uint8_t *tx)
{
    if (b[0] == (0xD0u | t.cid) && (n == 2u || n == 3u)) {
        if ((n == 2u && b[1] == 1u) || (n == 3u && b[1] == 0x11u && b[2] == 0u)) {
            tx[0] = b[0]; /* PPS, keep 106 kbit/s */
            return 1;
        }
        return 0;
    }
    const bool cid = (b[0] & 8u) != 0u;
    if (cid ? n < 2u || b[1] != t.cid : t.cid != 0u) return 0;
    const uint8_t pcb = b[0] & ~8u;
    const unsigned h = cid ? 2u : 1u;
    if (pcb == 0xC2u && n == h) {
        deselected();
        tg_copy_forward(tx, b, n);
        return n;
    }
    if (pcb == 0xF2u && t.extension && cid == t.use_cid && n == h + 1u && b[h] == TG_WTX) {
        t.extension = false;
        t.since = pn532_tg_now_us();
        return 0;
    }
    if ((pcb & 0xEEu) == 0xA2u && n == h && cid == t.use_cid) {
        if (t.awaiting_ack && pcb == (0xA2u | (t.seq ^ 1u))) return acked(tx);
        /* A PCD can probe with R(NAK) before the first APDU (PN532
         * Diagnose 06), or after losing our ACK in command chaining. */
        if ((pcb & 0x10u) && !t.awaiting_ack) {
            if (t.ready || t.due) return extend_wait(tx);
            if ((pcb & 1u) == t.seq || !t.last_n || t.rx_n)
                return iso_header(tx, 0xA2u | (t.seq ^ 1u));
        }
        return repeat(tx);
    }
    if ((pcb & 0xEEu) != 2u || n > 62u) return 0;
    if ((pcb & 1u) != t.seq || t.awaiting_ack) {
        if (t.rx_n && !t.ready) return iso_header(tx, 0xA2u | (t.seq ^ 1u));
        return repeat(tx);
    }
    if (t.ready || t.due) return extend_wait(tx);  /* repeated I-block */
    t.use_cid = cid;
    return receive_data(b + h, n - h, (pcb & 0x10u) != 0u, tx);
}

static uint8_t RF_RAMFUNC(dep_rx)(const uint8_t *b, uint8_t n, uint8_t *tx)
{
    if (t.manual_atr || n < 4u || b[0] != 0xF0u || b[1] != n - 1u || b[2] != 0xD4u) return 0;
    if ((b[3] == 8u || b[3] == 10u) && n == (t.did ? 5u : 4u) && (!t.did || b[4] == t.did)) {
        if (b[3] == 8u) deselected();
        else fail(PN532_ST_RELEASED);
        return dep_finish(tx, dep_header(tx, b[3] + 1u, 0u));
    }
    if (b[3] == 4u && n == 7u && b[4] == t.did && b[5] == (t.felica ? (t.fast ? 18u : 9u) : 0u) && !b[6]) {
        dep_header(tx, 5u, 0u);
        tx[4] = t.did;  /* PSL without rate change */
        return dep_finish(tx, 5u);
    }
    if (b[3] != 6u || n < 5u || (b[4] & 0x0Cu) != (t.did ? 4u : 0u)) return 0;
    if (t.did && (n < 6u || b[5] != t.did)) return 0;
    const unsigned h = t.did ? 6u : 5u;
    const uint8_t pfb = b[4] & ~4u;
    if (pfb == 0x90u && n == h + 1u && b[h] == TG_WTX && t.extension) {
        t.extension = false;
        t.since = pn532_tg_now_us();
        return 0;
    }
    if (pfb == 0x80u && n == h) return dep_finish(tx, dep_header(tx, 7u, 0x80u));
    if (t.awaiting_ack && n == h && pfb == (0x40u | t.seq)) return acked(tx);
    if ((pfb & 0xFCu) == 0x50u && n == h)
        return (t.ready || t.due) && !t.awaiting_ack ? extend_wait(tx) : repeat(tx);
    if (pfb & 0xECu) return 0;
    if ((pfb & 3u) != t.seq || t.awaiting_ack) return repeat(tx);
    if (t.ready || t.due) return extend_wait(tx);
    return receive_data(b + h, n - h, (pfb & 0x10u) != 0u, tx);
}

static void tg_frame(void *ctx, const uint8_t *b, size_t n, bool parity_ok,
                     uint8_t *tx, size_t max, iso14a_pers_reply_t *r)
{
    (void)ctx;
    if (!t.enable_a || t.error || t.polled || max < TG_AIR || !n || n > TG_AIR + 2u ||
        !parity_ok) return;
    /* Activation always checks CRC_A. Subsequent raw frames may carry
     * arbitrary host-managed bytes, including the two CRC bytes. */
    if (!t.active || t.mode != TG_RAW || !t.manual_rx) {
        if (n < 3u || !iso14a_check_crc(b, n)) return;
        n -= 2u;
    }
    if (t.active && t.mode == TG_RAW && n > TG_RAW_A + (t.manual_rx ? 2u : 0u)) return;
    r->crc = true;
    if (!t.active) {
        r->len = activate(b, n, tx, r);
        if (t.active && t.mode == TG_RAW && t.manual_rx) {
            tg_copy_forward(t.first + n, b + n, 2u);
            t.first_n += 2u;
        }
    } else if (t.mode == TG_ISO) r->len = iso_rx(b, n, tx);
    else if (t.mode == TG_DEP) r->len = dep_rx(b, n, tx);
    else if (t.ready || t.due) fail(PN532_ST_BUF_OVERFLOW);
    else {
        t.ready = true;
        t.rx_n = n;
        tg_copy_forward(t.rx, b, n);
    }
}

static const iso14a_pers_ops_t tg_ops = {
    .on_frame = tg_frame, .on_deselect = tg_deselect,
    .keep_active_on_error = true, .dep_frames = true
};

bool pn532_target_felica_enabled(void) { return t.owner && t.enable_f; }
bool pn532_target_a_enabled(void) { return t.owner && t.enable_a; }

static bool poll_expired(uint32_t now)
{
    return t.polled && !t.active && t.enable_a && now - t.since >= TG_POLL_US;
}

bool pn532_target_selected(void)
{
    /* The engine decides whether to switch before returning from listen. */
    return t.active || (t.polled && !poll_expired(pn532_tg_now_us()));
}

/* AutoColl (UM0701 §7.3.14): a POL_REQ alone never completes TgInit.
 * The engine supplies slot timing, Manchester coding and CRC. */
static uint8_t RF_RAMFUNC(poll_f)(const uint8_t *b, uint8_t *tx)
{
    if (b[0] != 6u || b[4] > 2u || b[5] > 15u || (b[5] & (b[5]+1u)) ||
        (b[2] != 0xFFu && b[2] != t.fparams[16]) ||
        (b[3] != 0xFFu && b[3] != t.fparams[17])) return 0;
    if (t.enable_a && !t.active) {
        /* Give each answer a full follow-up window. Bound the time we
         * accept repeats so continuous discovery cannot starve NFC-A. */
        const uint32_t now = pn532_tg_now_us();
        if (!t.polled) t.poll_start = now;
        else if (now - t.poll_start >= TG_POLL_US) return 0;
        t.since = now;
    }
    tx[0] = b[4] ? 20u : 18u;
    tx[1] = 1u;
    tg_copy_forward(tx + 2, t.fparams, 16u);
    if (b[4] == 1u) tg_copy_forward(tx + 18, t.fparams + 16, 2u);
    if (b[4] == 2u) { tx[18] = 0u; tx[19] = 3u; }  /* 212 and 424 kbit/s */
    t.polled = true;
    return tx[0];
}

uint8_t RF_RAMFUNC(pn532_target_felica_frame_at)(const uint8_t *b, uint8_t *tx, bool fast)
{
    if (!t.running || !t.enable_f || t.error || (t.active && (!t.felica || t.fast != fast)) || b[0] < 2u) return 0;
    if (!b[1] && (!t.active || t.mode == TG_RAW)) {
        const uint8_t n = poll_f(b, tx);
        if (n) t.fast = fast;
        return n;
    }
    if (!t.polled || fast != t.fast) return 0;
    if (t.mode == TG_DEP || (!t.active && b[1] == 0xD4u)) {
        /* Keep one DEP state machine and one retry buffer for both rates.
         * Add the A-only F0 byte internally, strip it on the radio boundary. */
        if (b[0] >= TG_AIR) return 0;
        uint8_t f[TG_AIR];
        f[0] = 0xF0u;
        tg_copy_forward(f + 1, b, b[0]);
        uint8_t n;
        if (!t.active) {
            if (b[0] < 17u || b[2] || !tg_idm_matches(b + 3)) {
                t.polled = false;
                return 0;
            }
            n = activate(f, b[0]+1u, tx, NULL);
            if (!t.active) { t.polled = false; return 0; }
            t.felica = true;
        } else {
            n = dep_rx(f, b[0]+1u, tx);
        }
        if (!n) return 0;
        tg_copy_forward(tx, tx + 1, n - 1u);
        return n - 1u;
    }
    if (t.flags & 2u) { t.polled = false; return 0; }
    if (b[0] < 10u || !tg_idm_matches(b + 2)) return 0;
    if (!t.active) {
        t.felica = t.active = t.due = true;
        t.state = 1u;
        t.first_n = b[0];
        tg_copy_forward(t.first, b, b[0]);
    } else if (t.ready || t.due) {
        fail(PN532_ST_BUF_OVERFLOW);
    } else {
        t.ready = true;
        t.rx_n = b[0];
        tg_copy_forward(t.rx, b, b[0]);
    }
    return 0;
}

bool pn532_target_running(void) { return t.running; }

static void shutdown_target(void)
{
    if (t.running) pn532_tg_stop();
    t.running = false;
}

void pn532_target_stop(void)
{
    shutdown_target();
    t.owner = NULL;
}

static void transmit(const uint8_t *data, uint8_t n, bool crc, uint8_t last_bits)
{
    if (t.felica && t.mode == TG_DEP) { ++data; --n; }
    const rf_status_t rc = pn532_tg_send(data, n, crc, last_bits);
    if (rc != RF_OK) {
        fail(pn532_status_from_rf(rc));
        shutdown_target();
    }
}

static void send_frame(const uint8_t *data, uint8_t n)
{
    transmit(data, n, true, 0u);
}

void pn532_target_step(void)
{
    if (!t.running) return;
    const rf_status_t rc = pn532_tg_listen();
    if (rc != RF_OK) {
        t.polled = false;
        if (!t.error && (t.active || rc == RF_PARAM))
            fail(rc == RF_FIELD_OFF ? PN532_ST_RELEASED : pn532_status_from_rf(rc));
    }
    const uint32_t now = pn532_tg_now_us();
    if (poll_expired(now)) t.polled = false;
    const uint32_t elapsed = now - t.since;
    if (!t.error && (t.extension || t.awaiting_ack) && elapsed >= TG_TIMEOUT_US) fail(PN532_ST_TIMEOUT);
    if (t.error) shutdown_target();
    else if (t.mode != TG_RAW && (t.ready || t.due) && !t.extension && !t.awaiting_ack &&
             elapsed >= (t.mode == TG_ISO ? TG_ISO_RENEW_US : TG_RENEW_US)) {
        uint8_t b[7];
        send_frame(b, extend_wait(b));
    }
}

bool pn532_target_init_valid(const pn532_t *pn, const uint8_t *in, uint16_t n)
{
    /* D4 8C Mode MifareParams[6] FeliCaParams[18] NFCID3t[10] GtLen Gt TkLen Tk */
    if (n < 39u || in[2] > 7u || (in[2] & 6u) == 6u ||
        ((in[2] & 4u) && !(pn->params & PN532_PAR_PICC))) return false;
    const unsigned framing = pn->ciu[PN532_CIU_TXMODE] & 3u;
    if ((pn->ciu[PN532_CIU_MANUALRCV] & 0x10u) || (pn->ciu[PN532_CIU_BITFRAMING] & 0x70u))
        return false;
    if ((pn->ciu[PN532_CIU_MODE] & 4u) &&
        ((framing != 0u && framing != 2u) || framing != (pn->ciu[PN532_CIU_RXMODE] & 3u) ||
         (framing == 2u && (in[2] & 4u)))) return false;
    const unsigned ng = in[37];
    if (ng > 47u || n < 39u + ng) return false;
    /* F0 LEN D5 01 NFCID3 DID BS BR TO PP + Gt + CRC_A must fit the PICC. */
    if (!(in[2] & 4u) && (pn->params & PN532_PAR_AUTO_ATR_RES) && ng > TG_AIR - 19u) return false;
    const unsigned nt = in[38u + ng];
    return nt <= 48u && n == 39u + ng + nt;
}

static rf_status_t start_target(pn532_t *pn, const uint8_t *in)
{
    pn532_target_stop();
    memset(&t, 0, sizeof t);
    t.owner = pn;
    t.flags = in[2];
    t.params = pn->params;
    t.manual_rx = !(pn->ciu[PN532_CIU_RXMODE] & 0x80u);
    memcpy(t.fparams, in + 9, sizeof t.fparams);
    if (pn->ciu[PN532_CIU_MODE] & 4u) {
        t.enable_f = (pn->ciu[PN532_CIU_TXMODE] & 3u) == 2u;
        t.enable_a = !t.enable_f;
    } else {
        /* An all-zero parameter block disables that technology when
         * only the other one was supplied. PICCOnly always needs A. */
        for (unsigned i = 0; i < sizeof t.fparams; ++i) t.enable_f |= t.fparams[i] != 0u;
        if (t.flags & 4u) t.enable_f = false;
        t.enable_a = !t.enable_f;
        for (unsigned i = 3; i < 9; ++i) t.enable_a |= in[i] != 0u;
    }
    t.ng = in[37];
    t.nt = in[38 + t.ng];
    memcpy(t.id3, in + 27, 10);
    memcpy(t.gt, in + 38, t.ng);
    memcpy(t.tk, in + 39 + t.ng, t.nt);
    const iso14a_picc_cfg_t cfg = {
        .uid = {0x08u, in[5], in[6], in[7]}, .uid_len = 4u,
        .atqa = {in[3], in[4]}, .sak = in[8], .ops = &tg_ops
    };
    const rf_status_t st = pn532_tg_start(&cfg);
    t.running = st == RF_OK;
    pn->target_mode = t.running;
    if (!t.running) t.owner = NULL;
    return st;
}

static uint8_t get_data(uint8_t *out, uint16_t *n)
{
    memcpy(out, t.rx, t.rx_n);
    *n = t.rx_n;
    t.ready = false;
    t.rx_n = 0;
    if (!t.more) {
        t.due = true;
        return 0;
    }

    /* NFC-DEP exposes MI to the host. Only acknowledge a chained packet
     * after it has been consumed, to avoid overwriting the next packet. */
    uint8_t b[6];
    const uint8_t size = dep_finish(b, dep_header(b, 7u, 0x40u | t.seq));
    t.last_n = size;
    memcpy(t.last, b, size);
    advance();
    send_frame(b, size);
    return 0x40u;
}

static uint16_t again(uint32_t *attempt)
{
    *attempt = 1u;   /* boolean continuation, cannot wrap */
    return PN532_EXEC_AGAIN;
}

static uint16_t target_command(pn532_t *pn, const uint8_t *in, uint16_t n, uint8_t *out, uint32_t *attempt)
{
    const uint8_t cmd = in[1];
    const unsigned len = n - 2u;
    const bool init = cmd == PN532_CMD_TG_INIT;
    const bool get = cmd == PN532_CMD_TG_GET_DATA || cmd == PN532_CMD_TG_GET_INITIATOR;
    if ((get || cmd == PN532_CMD_TG_GET_STATUS) && len) return 0;
    if (len > TG_DATA || (cmd == PN532_CMD_TG_SET_GENERAL && len > 47u)) return 0;
    if (init && !*attempt) {
        if (!pn532_target_init_valid(pn, in, n)) return 0;
        const rf_status_t rc = start_target(pn, in);
        if (rc != RF_OK) { pn->last_err = pn532_status_from_rf(rc); return 0; }
    }
    if (cmd == PN532_CMD_TG_GET_STATUS) {
        out[2] = t.owner == pn ? t.state : 0u;
        out[3] = t.owner == pn && t.felica && t.state == 1u ? (t.fast ? 0x22u : 0x11u) : 0u;
        return 4u;
    }
    if (t.owner != pn || (!pn->target_mode && !t.error)) return pn532_build_status(cmd, PN532_ST_RELEASED, out);
    /* A second raw receive means the host chose to skip its previous reply. */
    if (cmd == PN532_CMD_TG_GET_INITIATOR && t.active && t.mode == TG_RAW) t.due = false;
    if (t.running && (init || *attempt || (get && !t.ready))) pn532_target_step();
    if (init && t.error) {
        /* A late reply, overrun or deselection can invalidate activation
         * in the same listen slice. Discard its first frame and listen
         * again with the original parameters. A setup failure is fatal. */
        if (t.error != PN532_ST_NOT_ACCEPT && start_target(pn, in) == RF_OK)
            return again(attempt);
        pn532_target_stop();
        pn->target_mode = false;
        return 0u;
    }
    if (t.error) return pn532_build_status(cmd, t.error, out);
    if (init) {
        if (!t.active) return again(attempt);
        out[2] = t.mode;
        if (t.felica) {
            out[2] |= t.fast ? 0x22u : 0x12u;
            pn->ciu[PN532_CIU_TXMODE] = pn->ciu[PN532_CIU_RXMODE] = t.fast ? 0xA2u : 0x92u;
            pn->ciu[PN532_CIU_MANUALRCV] = pn->ciu[PN532_CIU_BITFRAMING] = 0u;
        } else {
            pn->ciu[PN532_CIU_TXMODE] &= 0x80u;
            pn->ciu[PN532_CIU_RXMODE] &= 0x80u;
        }
        pn->ciu[PN532_CIU_CONTROL] &= ~7u;
        memcpy(out + 3, t.first, t.first_n);
        return 3u + t.first_n;
    }
    if (!t.active) return pn532_build_status(cmd, TG_BAD_STATE, out);
    const bool raw = t.mode == TG_RAW;
    if (cmd == PN532_CMD_TG_SET_GENERAL) {
        if (t.mode == TG_ISO) return 0;
        if (!t.manual_atr) return pn532_build_status(cmd, TG_BAD_STATE, out);
        if (len > TG_AIR - 19u) return pn532_build_status(cmd, PN532_ST_BUF_OVERFLOW, out);
        t.manual_atr = false;
        t.ng = len;
        memcpy(t.gt, in + 2, len);
        uint8_t b[TG_AIR];
        send_frame(b, atr_res(b));
    } else if (t.manual_atr || raw != (cmd == PN532_CMD_TG_GET_INITIATOR || cmd == PN532_CMD_TG_RESPONSE)) {
        return pn532_build_status(cmd, TG_BAD_STATE, out);
    } else if (get) {
        if (t.due) return pn532_build_status(cmd, TG_BAD_STATE, out);
        if (!t.ready || (t.more && t.extension)) return again(attempt);
        uint16_t count;
        out[2] = get_data(out + 3, &count);
        pn->ciu[PN532_CIU_CONTROL] &= ~7u;
        if (!t.error) return 3u + count;
    } else if (raw) {
        if (!t.due || !len) return pn532_build_status(cmd, TG_BAD_STATE, out);
        const uint8_t last = pn->ciu[PN532_CIU_BITFRAMING] & 7u;
        const bool crc = (pn->ciu[PN532_CIU_TXMODE] & 0x80u) != 0u;
        if (len > (t.felica ? TG_F_AIR : TG_RAW_A + (crc ? 0u : 2u)))
            return pn532_build_status(cmd, PN532_ST_BUF_OVERFLOW, out);
        if ((pn->ciu[PN532_CIU_BITFRAMING] & 0x70u) || (pn->ciu[PN532_CIU_MANUALRCV] & 0x10u) ||
            (last && (last != 4u || len != 1u))) return pn532_build_status(cmd, TG_PARAM, out);
        if (t.felica) {
            const uint8_t expected = t.fast ? 0xA2u : 0x92u;
            if (len < 2u || in[2] != len || last || pn->ciu[PN532_CIU_TXMODE] != expected ||
                pn->ciu[PN532_CIU_RXMODE] != expected)
                return pn532_build_status(cmd, TG_PARAM, out);
        } else {
            if ((pn->ciu[PN532_CIU_TXMODE] | pn->ciu[PN532_CIU_RXMODE]) & 0x73u)
                return pn532_build_status(cmd, TG_PARAM, out);
            t.manual_rx = !(pn->ciu[PN532_CIU_RXMODE] & 0x80u);
        }
        t.due = false;
        transmit(in + 2, len, crc && !last, last);
    } else {
        if (cmd == PN532_CMD_TG_SET_META && t.mode != TG_DEP) return 0;
        if (*attempt == 2u)
            return t.awaiting_ack ? PN532_EXEC_AGAIN : pn532_build_status(cmd, 0u, out);
        if (!t.due) return pn532_build_status(cmd, TG_BAD_STATE, out);
        if (t.extension || t.awaiting_ack) return again(attempt);
        t.tx_n = len;
        t.sent = 0;
        t.meta = cmd == PN532_CMD_TG_SET_META;
        memcpy(t.tx, in + 2, len);
        uint8_t b[TG_AIR];
        send_frame(b, next_block(b));
        if (!t.error && t.awaiting_ack) {
            *attempt = 2u;   /* submitted, wait only for RF acknowledgements */
            return PN532_EXEC_AGAIN;
        }
    }
    return pn532_build_status(cmd, t.error, out);
}

uint16_t pn532_target_exec(pn532_t *pn, const uint8_t *in, uint16_t n, uint8_t *out, uint32_t *attempt)
{
    const uint16_t r = target_command(pn, in, n, out, attempt);
    pn->target_mode = t.owner == pn && t.running;
    if (r != PN532_EXEC_AGAIN && r >= 3u && in[1] != PN532_CMD_TG_GET_STATUS)
        pn->last_err = in[1] == PN532_CMD_TG_INIT ? PN532_ST_OK : out[2] & 0x3Fu;
    else if (t.owner == pn && t.error) pn->last_err = t.error;
    return r;
}

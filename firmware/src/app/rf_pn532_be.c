// SPDX-License-Identifier: MIT
/* The core0 PN532 backend (docs/m3-design.md §6.2; M3-S4). See rf_pn532_be.h. */
#include "rf_pn532_be.h"

#include "pico/stdlib.h"      /* time_us_32, busy_wait_us_32 */

#include "rf_app_hooks.h"
#include "rf_dispatch.h"
#include "rf_mf1_exec.h"
#include "rf_reader.h"
#include "nfcstatus.h"
#include "iso14a_pcd.h"
#include "iso14a_reader.h"
#include "iso14b_frame.h"     /* ISO14B_FWT_ATQB_NFC */

rf_status_t rf_pn532_mf1_status(int32_t rc, uint16_t st)
{
    if (rc != (int32_t)RF_RC_OK || (st & RM_ST_NOTEXEC) != 0u) return RF_PARAM;
    if (st & RM_ST_AUTHERR) return RF_AUTHERR;
    if (st & RM_ST_WRITEERR) return RF_NAK;
    if (st & RM_ST_CRCERR) return RF_CRCERR;
    if (st & RM_ST_BITERR) return RF_PARITYERR;
    if (st & RM_ST_TIMEOUT) return RF_TIMEOUT;
    if (st & RM_ST_NORESP) return RF_NORESP;
    if (st & (RM_ST_DONE | RM_ST_AUTHOK | RM_ST_WRITEOK)) return RF_OK;
    return RF_PARAM;
}

static void bcopy8(uint8_t *d, const uint8_t *s, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) d[i] = s[i];
}

/* review fix (§15.11): a field switched off by this backend stays off for RF_PN532_FIELD_RESET_US before the
 * next field on (pn532_cmd's field cycles: the S(DESELECT) fallback, the non-14A release, a host's
 * RFConfiguration off + on), so a powered PICC really resets. rf_reader_field(off) is an immediate carrier
 * stop and rf_reader_field(on) restarts it at once; its guard comes after the carrier is back. */
static uint32_t s_off_us;      /* time_us_32() when this backend last switched the field off */
static uint8_t s_off_pending;  /* switched off by this backend, not yet on again */

static rf_status_t be_field(void *c, rf_rd_proto_t p, bool on)
{
    (void)c;
    if (!on) {
        const rf_status_t st = rf_reader_field(p, false);
        s_off_us = time_us_32();
        s_off_pending = 1u;
        return st;
    }
    if (s_off_pending) {
        const uint32_t off = time_us_32() - s_off_us;
        if (off < RF_PN532_FIELD_RESET_US) busy_wait_us_32(RF_PN532_FIELD_RESET_US - off);
        s_off_pending = 0u;
    }
    const rf_status_t st = rf_reader_field(p, true);
    if (st == RF_TIMEOUT) {
        /* A 1.0.0 hold or idle check can drop the carrier during startup.
         * The next profile still needs a full reset interval. */
        s_off_us = time_us_32();
        s_off_pending = 1u;
    }
    return st;
}

static rf_status_t be_xfer(void *c, const rf_xfer_job_t *j, rf_xfer_out_t *o)
{
    (void)c;
    return rf_reader_xfer_pn532(j, o);
}

static rf_status_t be_mf1(void *c, const uint8_t *in, uint16_t n, uint8_t *out, uint16_t *out_n)
{
    (void)c;
    rf_mf1_job_t j = { .in = in, .n = n, .out = out, .out_max = *out_n };
    uint16_t st = 0u, rl = 0u;
    const int32_t rc = rf_hook_mf1_exec(&j, &st, &rl);
    const rf_status_t r = rf_pn532_mf1_status(rc, st);
    *out_n = r == RF_OK ? (rl <= j.out_max ? rl : j.out_max) : 0u;
    return r;
}

/* one 14A / FeliCa / 14B exchange with TX + RX CRC into b[0, cap); RF_OVERFLOW when the answer (CRC
 * stripped) does not fit in max bytes or did not fit in b with its CRC */
static rf_status_t crc_xfer(uint8_t proto, const uint8_t *tx, uint16_t tn, uint8_t slot, uint32_t wait,
                            uint8_t *b, uint16_t cap, uint16_t max, uint16_t *len)
{
    rf_xfer_job_t x;
    x.proto = proto;
    x.flags = RF_XF_TX_CRC | RF_XF_RX_CRC;
    x.tx_last_bits = 0u;
    x.egt = 0u;
    x.slot = slot;
    x.fwi = 0u;
    x.tx_len = tn;
    x.rx_max = cap;
    x.wait_nfc = wait;
    x.tx = tx;
    x.rx = b;
    rf_xfer_out_t o;
    *len = 0u;
    const rf_status_t st = rf_reader_xfer_pn532(&x, &o);
    if (st != RF_OK) return st;
    if ((uint32_t)o.rx_len + 2u > cap || o.rx_len > max) return RF_OVERFLOW;   /* FeliCa: rx_len may exceed rx_max */
    *len = o.rx_len;
    return RF_OK;
}

/* A Type A card can request a start-up guard time in TB(1) of its ATS.
 * Account for optional TA(1), then allow 4096 * 2^SFGI carrier periods.
 * Split a long SFGT into cancellable waits, with IRQs enabled. */
static bool ats_guard(const uint8_t *ats, uint16_t n)
{
    if (n < 3u || ats[0] != n || !(ats[1] & 0x20u)) return true;
    const unsigned tb = 2u + ((ats[1] >> 4) & 1u);
    if (tb >= n) return true;
    const unsigned sfgi = ats[tb] & 15u;
    if (!sfgi || sfgi == 15u) return true;
    const uint32_t us = (303u << sfgi);  /* 4096 / 13.56 us, rounded up */
    for (uint32_t left = us; left;) {
        if (rf_dispatch_cur_aborted()) return false;
        rf_dispatch_beat();
        const uint32_t slice = left > 1000u ? 1000u : left;
        busy_wait_us_32(slice);
        left -= slice;
    }
    return true;
}

static rf_status_t be_a_activate(void *c, bool wupa, uint8_t *uid, uint8_t *uid_len, uint8_t atqa[2], uint8_t *sak,
                                 uint8_t *ats, uint8_t *ats_len)
{
    (void)c;
    const uint8_t selected_len = *uid_len;
    *uid_len = 0u;
    *ats_len = 0u;
    const uint8_t cmd = wupa ? 0x52u : 0x26u;
    uint8_t r[16];
    rf_mf1_job_t j = { .in = &cmd, .n = 1u, .out = r, .out_max = sizeof r };
    uint16_t st = 0u, rl = 0u;
    /* A UID supplied by the host must reach SELECT before anticollision
     * chooses another PICC. The data-port activation has no UID argument. */
    const int32_t rc = selected_len ? (int32_t)RF_RC_REJECTED : rf_hook_mf1_exec(&j, &st, &rl);
    rf_status_t s;
    if (rc == (int32_t)RF_RC_REJECTED) {
        iso14a_card_t card;
        if (selected_len > sizeof card.uid) return RF_PARAM;
        if (!rf_reader_poll_begin_14a(wupa)) {
            if (selected_len) rf_mf1_exec_set_card(NULL);
            return RF_TIMEOUT;
        }
        if (selected_len) {
            card.uid_len = selected_len;
            bcopy8(card.uid, uid, selected_len);
            s = iso14a_pcd_reselect(iso14a_reader_pcd(), wupa, &card);
            rf_mf1_exec_set_card(s == RF_OK ? &card : NULL);
        } else {
            s = iso14a_pcd_activate(iso14a_reader_pcd(), wupa, &card);
        }
        rf_reader_poll_end(RF_RD_14A, s);
        if (s == RF_OK) {
            atqa[0] = card.atqa[0];
            atqa[1] = card.atqa[1];
            *sak = card.sak;
            *uid_len = card.uid_len;
            bcopy8(uid, card.uid, card.uid_len);
        }
    } else {
        s = rf_pn532_mf1_status(rc, st);          /* §5.9: ATQA[2] (air order) SAK uid_len UID */
        if (s == RF_OK) {
            const uint8_t ul = rl >= 4u ? r[3] : 0u;
            if (!(ul == 4u || ul == 7u || ul == 10u) || rl < 4u + ul) {
                s = RF_FRAMEERR;
            } else {
                atqa[0] = r[0];
                atqa[1] = r[1];
                *sak = r[2];
                *uid_len = ul;
                bcopy8(uid, r + 4, ul);
            }
        }
    }
    if (s == RF_OK && ats != (uint8_t *)0 && (*sak & 0x20u) != 0u) {
        static const uint8_t rats[2] = { 0xE0u, 0x50u };
        uint8_t b[64 + 2];                        /* FSD 64: an ATS of at most 62 B + CRC */
        uint16_t n = 0u;
        if (crc_xfer(RF_RD_14A, rats, 2u, 0u, RF_PN532_RATS_WAIT_NFC, b, sizeof b, PN532_ATS_MAX, &n) == RF_OK) {
            if (!ats_guard(b, n)) return RF_TIMEOUT;
            bcopy8(ats, b, n);
            *ats_len = (uint8_t)n;
        }
    }
    return s;
}

static rf_status_t be_f_poll(void *c, uint16_t sc, uint8_t rc, uint8_t tsn, uint8_t *out, uint16_t *out_n)
{
    (void)c;
    const uint8_t tx[6] = { 6u, 0x00u, (uint8_t)(sc >> 8), (uint8_t)sc, rc, tsn };
    uint8_t b[20 + 2];                            /* LEN 01 IDm PMm RD + CRC */
    uint16_t n = 0u;
    const rf_status_t st = crc_xfer(RF_RD_FELICA212, tx, sizeof tx, tsn, 0u, b, sizeof b, *out_n, &n);
    *out_n = n;
    if (st == RF_OK) bcopy8(out, b, n);
    return st;
}

static rf_status_t be_b_reqb(void *c, uint8_t afi, uint8_t *atqb, uint16_t *an)
{
    (void)c;
    const uint8_t tx[3] = { 0x05u, afi, 0x00u };
    uint8_t b[16 + 2];
    uint16_t n = 0u;
    const rf_status_t st = crc_xfer(RF_RD_14B, tx, sizeof tx, 0u, ISO14B_FWT_ATQB_NFC, b, sizeof b, *an, &n);
    *an = n;
    if (st == RF_OK) bcopy8(atqb, b, n);
    return st;
}

static bool be_abort(void *c)
{
    (void)c;
    return rf_dispatch_cur_aborted();
}

static void be_beat(void *c)
{
    (void)c;
    rf_dispatch_beat();
}

static const pn532_be_t s_be = {
    .field = be_field, .xfer = be_xfer, .a_activate = be_a_activate, .mf1 = be_mf1, .f_poll = be_f_poll,
    .b_reqb = be_b_reqb, .abort = be_abort, .beat = be_beat,
};

const pn532_be_t *rf_pn532_be(void) { return &s_be; }

/* M3-S4: replaces the S1 default (rf_app_hooks.c) */
const void *rf_hook_pn532_be(void **ctx)
{
    *ctx = (void *)0;
    return &s_be;
}

// SPDX-License-Identifier: MIT
/* MF1 reader mode executor (docs/m3-design.md §5.9; M3-S3). See rf_mf1_exec.h. Also the M3-S1 slice
 * hook rf_hook_mf1_exec (rf_app_hooks.h). core0, flash. */
#include "rf_mf1_exec.h"

#include <stdbool.h>
#include <string.h>

#include "rf_app_hooks.h"
#include "rf_reader.h"
#include "nfcstatus.h"
#include "mf1_reader.h"
#include "iso14a_reader.h"   /* iso14a_reader_pcd */

static mf1_reader_t s_r;
static iso14a_card_t s_card;
static bool s_have_card, s_init;
static iso14a_pcd_t *s_pcd;

static iso14a_pcd_t *pcd_(void)
{
    if (s_pcd == (iso14a_pcd_t *)0) s_pcd = iso14a_reader_pcd();
    return s_pcd;
}

/* a fresh session (authed = false, the card's cipher UID); the reader nonce keeps advancing across
 * sessions (mf1_reader_init restarts it at a fixed constant) */
static void session_reset_(void)
{
    const uint32_t nr = s_r.nr;
    const bool had = s_init;
    mf1_reader_init(&s_r, pcd_(), s_have_card ? &s_card : (const iso14a_card_t *)0);
    if (had && nr != 0u) s_r.nr = nr;
    s_init = true;
}

void rf_mf1_exec_set_pcd(iso14a_pcd_t *pcd)
{
    s_pcd = pcd;
    s_init = false;
}

void rf_mf1_exec_set_card(const iso14a_card_t *card)
{
    s_have_card = card != (const iso14a_card_t *)0;
    if (s_have_card) s_card = *card;
    else memset(&s_card, 0, sizeof s_card);
    session_reset_();
}

/* the cipher UID of the selected card (mf1_reader_init's rule: the last four UID bytes, big-endian) */
static uint32_t card_uid_(void)
{
    if (!s_have_card || s_card.uid_len < 4u) return 0u;
    const uint8_t *u = &s_card.uid[s_card.uid_len - 4u];
    return ((uint32_t)u[0] << 24) | ((uint32_t)u[1] << 16) | ((uint32_t)u[2] << 8) | u[3];
}

rf_status_t rf_mf1_exec(const rf_mf1_job_t *j, uint16_t *out_n, uint16_t *nfc_status)
{
    *out_n = 0u;
    if (j == (const rf_mf1_job_t *)0 || j->in == (const uint8_t *)0 || j->n == 0u) {
        *nfc_status = RM_ST_PARAM;
        return RF_PARAM;
    }
    if (!s_init) session_reset_();
    const uint8_t *in = j->in;
    const uint16_t n = j->n;
    const uint8_t cmd = in[0];
    rf_status_t st = RF_PARAM;
    uint16_t got = 0u;
    bool bad = false;
    switch (cmd) {
    case 0x26u:
    case 0x52u: {
        iso14a_card_t c;
        memset(&c, 0, sizeof c);
        if (j->out == (uint8_t *)0 || j->out_max < 4u + sizeof c.uid) { bad = true; break; }
        if (rf_reader_poll_begin_14a(cmd == 0x52u)) {
            st = iso14a_pcd_activate(pcd_(), cmd == 0x52u, &c);
            rf_reader_poll_end(RF_RD_14A, st);
        } else {
            st = RF_TIMEOUT;
        }
        if (st == RF_OK) {
            s_card = c;
            s_have_card = true;
            j->out[0] = c.atqa[0];
            j->out[1] = c.atqa[1];
            j->out[2] = c.sak;
            j->out[3] = c.uid_len;
            for (uint8_t i = 0; i < c.uid_len; i++) j->out[4u + i] = c.uid[i];
            got = (uint16_t)(4u + c.uid_len);
        }
        session_reset_();          /* a new activation starts unauthenticated (with this card's UID) */
        break;
    }
    case MF1_CMD_AUTH_A:
    case MF1_CMD_AUTH_B:
        if (n != 8u && n != 12u) { bad = true; break; }
        s_r.uid = n == 12u ? ((uint32_t)in[8] << 24) | ((uint32_t)in[9] << 16) | ((uint32_t)in[10] << 8) | in[11]
                           : card_uid_();
        st = mf1_reader_auth(&s_r, in[1], (uint8_t)(cmd - MF1_CMD_AUTH_A), &in[2]);
        break;
    case MF1_CMD_READ:
        if (n < 2u || j->out == (uint8_t *)0 || j->out_max < 16u) { bad = true; break; }
        st = mf1_reader_read(&s_r, in[1], j->out);
        if (st == RF_OK) got = 16u;
        break;
    case MF1_CMD_WRITE:
        if (n < 18u) { bad = true; break; }
        st = mf1_reader_write(&s_r, in[1], &in[2]);
        break;
    case MF1_CMD_DECREMENT:
    case MF1_CMD_INCREMENT:
    case MF1_CMD_RESTORE: {
        if (n < 6u) { bad = true; break; }
        const uint32_t v = (uint32_t)in[2] | ((uint32_t)in[3] << 8) | ((uint32_t)in[4] << 16) | ((uint32_t)in[5] << 24);
        st = mf1_reader_value(&s_r, cmd, in[1], (int32_t)v);
        break;
    }
    case MF1_CMD_TRANSFER:
        if (n < 2u) { bad = true; break; }
        st = mf1_reader_transfer(&s_r, in[1]);
        break;
    case MF1_CMD_HALT:
        /* review fix: mf1_reader_halt sends only inside an authenticated session (the encrypted HALT)
         * and answers RF_AUTHERR without sending otherwise; with no AUTH since the activation the card
         * takes a plain HLTA (ISO/IEC 14443-3), so the HALT reaches the air in both cases */
        if (s_r.authed) st = mf1_reader_halt(&s_r);
        else st = iso14a_pcd_hlta(pcd_());
        break;
    default:
        *nfc_status = RM_ST_NOTEXEC;
        return RF_PARAM;
    }
    if (bad) {
        *nfc_status = RM_ST_PARAM;
        return RF_PARAM;
    }
    uint16_t rl = 0u;
    *nfc_status = nfcstatus_from_mf1(cmd, st, got, &rl);
    *out_n = rl;
    return st;
}

/* M3-S1 slice hook: the dispatcher's RF_OP_MF1 (regmap Mode 0x0300 data port) */
int32_t rf_hook_mf1_exec(rf_mf1_job_t *j, uint16_t *nfc_status, uint16_t *rx_len)
{
    uint16_t n = 0u;
    (void)rf_mf1_exec(j, &n, nfc_status);
    *rx_len = n;
    return (int32_t)RF_RC_OK;
}

// SPDX-License-Identifier: MIT
/* PN532 command layer <-> I2C register map glue (see pn532_glue.h; docs/m3-design.md §15.6). Pure. */
#include "pn532_glue.h"
#include "pn532_target.h"

/* Copy an answer built in a PN532_BODY_MAX scratch into a smaller buffer; an answer that does not fit
 * becomes the "internal buffer overflow" status answer (or nothing when even that does not fit). */
static uint16_t fit(const uint8_t *in, uint16_t n, const uint8_t *src, uint16_t r, uint8_t *out,
                    uint16_t out_max)
{
    if (r > out_max) {
        uint8_t st[4];
        uint16_t k = pn532_build_status(n >= 2u ? in[1] : 0u, PN532_ST_BUF_OVERFLOW, st);
        if (k > out_max) return 0u;
        for (uint16_t i = 0u; i < k; i++) out[i] = st[i];
        return k;
    }
    for (uint16_t i = 0u; i < r; i++) out[i] = src[i];
    return r;
}

void pn532_i2c_init(pn532_i2c_t *t, pn532_t *pn, rm_t *rm)
{
    t->pn = pn;
    t->rm = rm;
    t->cur.addr = 0u; t->cur.idx = 0u; t->cur.flags = 0u;
    pn532_init(pn);
    if (rm != 0) rm_set_tunnel_pn(rm, pn);
}

uint16_t pn532_i2c_local(pn532_i2c_t *t, const uint8_t *in, uint16_t n, uint8_t *out, uint16_t out_max)
{
    if (n >= 2u && in[0] == PN532_TFI_HOST && !pn532_body_is_local(in, n)) {
        pn532_prepare_lend(t->pn, t->rm, &t->cur);   /* work mode visible to the core0 R command */
        return RM_TUNNEL_NOT_LOCAL;
    }
    pn532_sync_owner(t->pn, RF_SRC_I2C);
    uint16_t r = pn532_local_exec(t->pn, t->rm, &t->cur, in, n, t->buf);
    return fit(in, n, t->buf, r, out, out_max);
}

uint16_t pn532_job_step(rf_pn532_job_t *j, const pn532_be_t *be, void *c, uint8_t *scratch)
{
    if (j->out_max >= PN532_BODY_MAX)
        return pn532_exec(j->pn, be, c, j->in, j->n, j->out, &j->attempt);
    uint16_t r = pn532_exec(j->pn, be, c, j->in, j->n, scratch, &j->attempt);
    if (r == PN532_EXEC_AGAIN) return r;
    if (r > j->out_max && j->n >= 2u && j->pn->target_mode &&
        (j->in[1] == PN532_CMD_TG_INIT || j->in[1] == PN532_CMD_TG_GET_DATA ||
         j->in[1] == PN532_CMD_TG_GET_INITIATOR)) {
        /* The target consumed a frame which the host cannot receive. It
         * cannot answer that frame, so do not keep renewing WTX/RTOX. */
        pn532_target_stop();
        j->pn->target_mode = false;
        j->pn->last_err = PN532_ST_BUF_OVERFLOW;
    }
    return fit(j->in, j->n, scratch, r, j->out, j->out_max);
}

uint16_t pn532_job_finish(rf_pn532_job_t *j, uint8_t *scratch)
{
    if (j->out_max >= PN532_BODY_MAX) return pn532_exec_finish(j->pn, j->in, j->n, j->out);
    uint16_t r = pn532_exec_finish(j->pn, j->in, j->n, scratch);
    return fit(j->in, j->n, scratch, r, j->out, j->out_max);
}

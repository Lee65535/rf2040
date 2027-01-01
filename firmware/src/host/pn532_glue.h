// SPDX-License-Identifier: MIT
/* Integration glue between the PN532 command layer (M3-S4, pn532_cmd.[ch]) and the I2C register map
 * (M3-S3, regmap.[ch]) for the two users that are not a UART/CDC pn532_sess_t (docs/m3-design.md
 * §5.7 Shortcut 0x0020, §6.2 "I2C tunnel"; §15.6 integration). Pure: no SDK headers, no libc calls.
 *
 * Why it exists (§15.6): the two slices were built in parallel and meet at two seams.
 *   1. rm_backend_t.tunnel_local(ctx, in, n, out, out_max) is the regmap's hook for "answer this
 *      data-port PN532 body on core1 or say RM_TUNNEL_NOT_LOCAL"; pn532_local_exec has a different
 *      signature, needs the instance's own rm_cursor_t, and the R commands need the work-mode
 *      snapshot (pn532_prepare_lend) before the regmap lends the instance to core0.
 *   2. pn532_local_exec / pn532_exec / pn532_exec_finish write up to PN532_BODY_MAX (265) bytes, but
 *      the I2C tunnel's answer buffer is the data port RX buffer (rm_t.rx, RM_DATA_MAX = 256 B,
 *      rf_pn532_job_t.out_max = 256). The functions below build the answer in a PN532_BODY_MAX scratch
 *      whenever out_max is smaller and copy it; an answer longer than out_max becomes the status answer
 *      "internal buffer overflow" 0x0E (pn532_build_status; §6.2 uses 0x0E when a response would not
 *      fit) [inf]. The UART/CDC sessions pass out_max = PN532_BODY_MAX and run without the copy.
 *
 * I2C answer for a syntax error (pn532_local_exec / pn532_exec return 0 = "send the error frame"):
 * the I2C tunnel has no frame layer, so the answer is empty: RxLen 0 with NFCStatus 0x0080, the §5.7
 * "RxLen 0 = no answer" [inf]. */
#ifndef PN532_GLUE_H
#define PN532_GLUE_H

#include <stdint.h>

#include "pn532_cmd.h"
#include "regmap.h"

typedef struct {                 /* the I2C tunnel instance (Shortcut 0x0020), core1 side */
    pn532_t    *pn;              /* the tunnel's pn532_t (rm_set_tunnel_pn) */
    rm_t       *rm;
    rm_cursor_t cur;             /* the instance's own regmap cursor (never the bus cursor) */
    uint8_t     buf[PN532_BODY_MAX];   /* local answers are built here (out_max 256 < 265) */
} pn532_i2c_t;

/* pn532_init(pn) and rm_set_tunnel_pn(rm, pn). */
void     pn532_i2c_init(pn532_i2c_t *t, pn532_t *pn, rm_t *rm);

/* The body of rm_backend_t.tunnel_local (core1, called by the regmap thread half while it decodes a
 * data-port write in the tunnel; the backend's hook passes its own pn532_i2c_t):
 *   - R commands (pn532_is_local false, body D4 cmd ...): pn532_prepare_lend (work-mode snapshot of
 *     RFConfig 0x0009 through t->cur), then RM_TUNNEL_NOT_LOCAL: the regmap posts RF_OP_PN532.
 *   - everything else: pn532_local_exec into t->buf, copied to out; > out_max -> status 0x0E answer;
 *     0 (syntax error) -> 0 (no answer). */
uint16_t pn532_i2c_local(pn532_i2c_t *t, const uint8_t *in, uint16_t n, uint8_t *out, uint16_t out_max);

/* core0 dispatcher, RF_OP_PN532 (M3-S1; any source): one pn532_exec attempt for the job, honouring
 * j->out_max. scratch: PN532_BODY_MAX bytes owned by core0 (used only when out_max < PN532_BODY_MAX;
 * one job runs at a time). Returns the answer length in j->out, 0 = error frame / I2C no answer, or
 * PN532_EXEC_AGAIN (continuation, §3.3; nothing written to j->out yet). */
uint16_t pn532_job_step(rf_pn532_job_t *j, const pn532_be_t *be, void *c, uint8_t *scratch);
/* The same for a continuation ended early by the dispatcher (pn532_exec_finish). */
uint16_t pn532_job_finish(rf_pn532_job_t *j, uint8_t *scratch);

#endif /* PN532_GLUE_H */

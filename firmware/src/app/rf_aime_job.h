// SPDX-License-Identifier: MIT
/* RF_OP_AIME: core1 lends the validated request and reply space together until the response.
 * The radio context, including any supplied keys, belongs exclusively to the core0 dispatcher. */
#ifndef RF_AIME_JOB_H
#define RF_AIME_JOB_H

#include "aime_cmd.h"

typedef struct {
    aime_rx_t rx;
    uint8_t out[AIME_TX_MAX];
} rf_aime_job_t;

#endif

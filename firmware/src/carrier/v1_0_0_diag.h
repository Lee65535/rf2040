// SPDX-License-Identifier: MIT
#ifndef RF_V1_0_0_DIAG_H
#define RF_V1_0_0_DIAG_H
#include "rf_types.h"

/* Exclusive core0 reader session. GP1 is normalized by INOVER. */
typedef struct {
    uint32_t frames, us, edges, first_cyc, min_cyc, near_fc16, active, samples;
    bool lost, start_active, end_active;
} rf_v1_0_0_noise_t;
bool rf_v1_0_0_noise(bool field, bool high, rf_v1_0_0_noise_t *out);

/* Snapshot of the last transfer for one protocol, independent of polls. */
typedef struct {
    rf_status_t xfer, decode;
    uint32_t words, start_nfc, size, sof_nfc;
    bool overflow;
} rf_v1_0_0_rx_t;
rf_v1_0_0_rx_t rf_v1_0_0_last_rx(char proto);
#endif

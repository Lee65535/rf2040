// SPDX-License-Identifier: MIT
/* Test view of the §3.2 status slot (M3-S1b): the M3 host tests now link the REAL accessors
 * (src/app/rf_status.c, host branch: atomic_flag lock, BUSY pin variable) instead of the P0/S3 stand-in;
 * these names keep the existing tests (test_regmap, test_pn532_cmd, test_m3_integration) unchanged. */
#ifndef M3_FAKE_STATUS_H
#define M3_FAKE_STATUS_H

#include <stdbool.h>
#include <stdint.h>

#include "rf_mailbox.h"
#include "rf_status.h"

#define m3_fake_slot        rf_status_slot              /* the real instance */
#define m3_fake_busy_pin    rf_status_host_pin          /* the BUSY pin model */
#define m3_fake_early_calls rf_status_host_early_calls

void m3_fake_status_reset(void);       /* rf_status_init(-1) */
uint16_t m3_fake_nfc_read(void);       /* NFCStatus with BUSY folded (rf_status_get) */

#endif /* M3_FAKE_STATUS_H */

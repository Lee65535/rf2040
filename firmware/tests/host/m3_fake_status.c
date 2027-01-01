// SPDX-License-Identifier: MIT
/* Test view of the §3.2 status slot over the real src/app/rf_status.c (see m3_fake_status.h). Until
 * M3-S1b this file was a single-threaded stand-in for the accessors; S1b implements them (rf_status.c)
 * and the M3 tests link the real ones (run.sh M3_PURE). */
#include "m3_fake_status.h"

void m3_fake_status_reset(void) { rf_status_init(-1); }

uint16_t m3_fake_nfc_read(void)
{
    rf_status_slot_t s;
    rf_status_get(&s);
    return s.nfc_status;
}

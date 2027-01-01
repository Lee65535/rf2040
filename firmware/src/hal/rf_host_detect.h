// SPDX-License-Identifier: MIT
/* FR-HOST-1 / BEH-HOST-1: host transport auto-detection (replaces the GP21
 * strap, BEH-STRAP-1). Logic in proto/host_select.c; this is the pin side. */
#ifndef RF_HOST_DETECT_H
#define RF_HOST_DETECT_H

#include "proto/host_select.h"

/* Boot: static sample (pull-downs, >= 10 ms settle). Returns the locked
 * transport or RF_TRANSPORT_NONE; in the latter case pins are left with
 * pull-ups and edge latches armed for rf_host_detect_poll(). The M3 app
 * (RF2040_APP) does not lock here: host_link records the lock with
 * rf_host_lock() after mapping an SPI strap to UART (m3-design §15.11). */
rf_transport_t rf_host_detect_boot(void);

/* Non-blocking: classify the edges latched since the last call. Locks and
 * returns the transport once decided; RF_TRANSPORT_NONE until then. */
rf_transport_t rf_host_detect_poll(void);

/* Transports call this on their first valid frame (M2+), or a forced
 * choice from settings (FR-SET-1). Idempotent; first lock wins. */
void rf_host_lock(rf_transport_t t);

rf_transport_t rf_host_transport(void);

#endif /* RF_HOST_DETECT_H */

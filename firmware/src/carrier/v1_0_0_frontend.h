// SPDX-License-Identifier: MIT
/* 1.0.0 only. Internal interface between the capture and LED drivers and
 * the 1.0.0 front end. The application uses rf_capture.h / rf_leds.h. */
#ifndef RF_V1_0_0_FRONTEND_H
#define RF_V1_0_0_FRONTEND_H

#include <stdbool.h>

bool rf_v1_0_0_module_valid(void);
bool rf_v1_0_0_frontend_init(void);

/* Core1 calls begin before it writes the PIO FIFO. A rejected frame is
 * coalesced into the next frame. Only a successful begin needs an end. */
bool rf_v1_0_0_frame_begin(bool feedback);
void rf_v1_0_0_frame_end(void);
bool rf_v1_0_0_frame_pending(void);

#endif /* RF_V1_0_0_FRONTEND_H */

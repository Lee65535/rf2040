// SPDX-License-Identifier: MIT
#pragma once
#include <stdbool.h>

/* Core0 once, after board selection. A fatal boot stops before core1 starts. */
void rf_status_led_init(bool fatal);
/* Core1 USB loop, including iterations without a bus event (latch retry). */
void rf_status_led_usb(bool mounted, bool suspended);

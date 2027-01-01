// SPDX-License-Identifier: MIT
#include <assert.h>
#include "hardware/pio.h"
#include "pico/stdlib.h"
#include "hal/rf_status_led.h"

static uint32_t now, word;
static unsigned writes;

uint32_t time_us_32(void) { return now++; }
void tight_loop_contents(void) { assert(now <= RF_RGB_LATCH_US + 1u); }

void pio_sm_put_blocking(PIO p, uint sm, uint32_t value)
{
    assert(p == pio0 && sm == 3);
    assert(now >= RF_RGB_LATCH_US || writes > 0);
    writes++;
    word = value;
}

int main(void)
{
    rf_board_select(RF_BOARD_PICO, RF_BOARD_SRC_DETECTED);
    rf_status_led_init(false);
    rf_status_led_usb(true, false);
    assert(!writes && !now);

    rf_board_select(RF_BOARD_ZERO, RF_BOARD_SRC_DETECTED);
    rf_status_led_init(true);
    assert(writes == 1 && word == 0x00080000u);
    now += 1000;
    rf_status_led_usb(true, false);
    assert(writes == 1);

    now = 0;
    rf_status_led_init(false);
    assert(writes == 2 && word == 0x00000800u);
    rf_status_led_usb(true, false);
    assert(writes == 2);  /* still latching */
    now = UINT32_MAX - 100u;
    rf_status_led_usb(true, false);
    assert(writes == 3 && word == 0x08000000u);
    now += 200;
    rf_status_led_usb(false, false);
    assert(writes == 3);
    now += 200;
    rf_status_led_usb(true, true);  /* supersede pending blue after wrap */
    assert(writes == 4 && !word);
    now += 1000;
    rf_status_led_usb(true, true);
    assert(writes == 4);
    rf_status_led_usb(true, false);
    assert(writes == 5 && word == 0x08000000u);
    now += 1000;
    rf_status_led_usb(false, false);
    assert(writes == 6 && word == 0x00000800u);
}

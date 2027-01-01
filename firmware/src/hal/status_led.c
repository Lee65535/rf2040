// SPDX-License-Identifier: MIT
/* RP2040-Zero's single direct-drive WS2812, independent of the carrier panel. */
#include "rf_status_led.h"
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/pio.h"
#include "rf2040_pins.h"
#include "rf_board.h"
#include "rf_status_pixel.pio.h"

#define STATUS_SM 3u
#define STATUS_HZ 12500000u
#define PIXEL_US 31u   /* ceil(24 bits * 16 cycles / 12.5 MHz) */

/* Dim, left-aligned GRB for 24-bit autopull. */
#define READY_BLUE  0x00000800u
#define USB_GREEN   0x08000000u
#define FAULT_RED   0x00080000u

static bool active;
static uint32_t last_word, last_us;

static void show(uint32_t word)
{
    pio_sm_put_blocking(pio0, STATUS_SM, word);
    last_us = time_us_32();
    last_word = word;
}

void rf_status_led_init(bool fatal)
{
    if (rf_board.id != RF_BOARD_ZERO || pio_sm_is_claimed(pio0, STATUS_SM) ||
        !pio_can_add_program(pio0, &rf_status_pixel_program)) return;

    const uint pin = rf_board.status_rgb;
    const uint off = (uint)pio_add_program(pio0, &rf_status_pixel_program);
    pio_sm_claim(pio0, STATUS_SM);
    pio_gpio_init(pio0, pin);
    pio_sm_set_consecutive_pindirs(pio0, STATUS_SM, pin, 1, true);
    pio_sm_config c = rf_status_pixel_program_get_default_config(off);
    sm_config_set_sideset_pins(&c, pin);
    sm_config_set_out_shift(&c, false, true, 24);
    sm_config_set_clkdiv(&c, (float)clock_get_hz(clk_sys) / STATUS_HZ);
    pio_sm_init(pio0, STATUS_SM, off, &c);
    pio_sm_set_enabled(pio0, STATUS_SM, true);
    const uint32_t start = time_us_32();
    while (time_us_32() - start < RF_RGB_LATCH_US) tight_loop_contents();
    show(fatal ? FAULT_RED : READY_BLUE);
    active = !fatal;
}

void rf_status_led_usb(bool mounted, bool suspended)
{
    const uint32_t word = suspended ? 0u : mounted ? USB_GREEN : READY_BLUE;
    if (!active || word == last_word) return;
    /* Leave the FIFO idle low between frames. Retry with the latest state. */
    if (time_us_32() - last_us >= PIXEL_US + RF_RGB_LATCH_US) show(word);
}

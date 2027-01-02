// SPDX-License-Identifier: MIT
/* Run the 1.0.0 driver against literal U6 GPIO numbers from hardware/1.0.0/connections.csv. */
#include <assert.h>
#include <stdio.h>
#include "hardware/gpio.h"
#include "hal/rf_carrier.h"

static io_bank0_hw_t g_io;
static pads_bank0_hw_t g_pads;
io_bank0_hw_t *const mock_io_bank0_hw = &g_io;
pads_bank0_hw_t *const mock_pads_bank0_hw = &g_pads;

#define GPIO_OUT true
static bool g_pol, g_drive, g_raw, g_invert;
static uint32_t g_writes, g_us, g_off;

static void gpio_init(uint pin)
{
    assert(pin == 3u);
    g_writes++;
    gpio_set_function(pin, GPIO_FUNC_SIO);
}

static void gpio_put(uint pin, bool high)
{
    assert(pin == 3u);
    g_writes++;
    g_pol = high;
}

static void gpio_set_inover(uint pin, enum gpio_override mode)
{
    assert(pin == 1u);
    assert(mode == GPIO_OVERRIDE_NORMAL || mode == GPIO_OVERRIDE_INVERT);
    g_writes++;
    g_invert = mode == GPIO_OVERRIDE_INVERT;
}

static void gpio_set_dir(uint pin, bool out)
{
    assert(pin == 3u && out && !g_pol && g_invert);
    assert((g_pads.io[pin] & (PADS_BANK0_GPIO0_PDE_BITS | PADS_BANK0_GPIO0_PUE_BITS)) == 0u);
    g_writes++;
    g_drive = out;
}

static bool gpio_get(uint pin)
{
    assert(pin == 1u);
    return g_raw != g_invert;
}

uint32_t time_us_32(void)
{
    g_us += 100u;
    return g_us;
}

void rf_field_off(void) { g_off++; }

#include "../../src/carrier/v1_0_0_frontend.c"

static void test_pins(void)
{
    g_pads.io[3] = PADS_BANK0_GPIO0_PDE_BITS;
    g_pol = true;
    for (unsigned b = 0; b < RF_BOARD_COUNT; b++) {
        rf_board_select((rf_board_id_t)b, RF_BOARD_SRC_FORCED);
        for (unsigned a = 0; a <= RF_BOARD_ID_SAMPLES; a++) {
            for (unsigned z = 0; z <= RF_BOARD_ID_SAMPLES; z++) {
                if (b == RF_BOARD_ZERO && a == RF_BOARD_ID_SAMPLES && z == RF_BOARD_ID_SAMPLES) continue;
                rf_board_id_low_samples = (uint8_t)a;
                rf_board_id2_low_samples = (uint8_t)z;
                assert(!rf_v1_0_0_frontend_init());
                assert(!g_drive && !g_writes && g_pads.io[3] == PADS_BANK0_GPIO0_PDE_BITS);
            }
        }
    }
    rf_board_select(RF_BOARD_ZERO, RF_BOARD_SRC_FORCED);
    rf_board_id_low_samples = rf_board_id2_low_samples = RF_BOARD_ID_SAMPLES;
    assert(rf_v1_0_0_frontend_init() && g_drive && !g_pol);
    for (unsigned i = 0; i < 3u; i++) {
        if (i) rf_capture_polarity(i == 1u);
        assert(g_pol == (i == 1u));
        g_raw = !g_pol;   /* comparator idle */
        assert(rf_capture_idle());
        g_raw = g_pol;    /* pulse */
        assert(!rf_capture_idle());
    }
}

static void test_led_hold(void)
{
    assert(rf_leds_reader_hold(true));
    assert(!rf_v1_0_0_frame_begin(true));
    assert(rf_leds_reader_gap(true));
    assert(rf_v1_0_0_frame_pending() && rf_v1_0_0_frame_begin(true));
    assert(!rf_leds_reader_gap(false));   /* no RF takeover mid-frame */
    rf_v1_0_0_frame_end();
    assert(rf_leds_reader_gap(false) && !rf_v1_0_0_frame_begin(true));
    /* Core1 stalls just after announcing intent in frame_begin(). Core0
     * requests a new reader profile while the previous field is still on. */
    s_sending = true;
    const uint32_t held_at = g_us;
    assert(rf_leds_reader_hold(true));
    assert(g_us == held_at);
    assert(!rf_v1_0_0_frame_begin(false) && !rf_v1_0_0_frame_pending());
    assert(!rf_v1_0_0_frame_begin(false));   /* another update while the field is on */
    rf_field_off();                 /* OOK pause */
    assert(!rf_v1_0_0_frame_pending());
    rf_field_release();             /* reset or tag/sniffer takeover */
    assert(g_off == 2u && rf_v1_0_0_frame_pending());
    assert(rf_v1_0_0_frame_begin(false) && !rf_v1_0_0_frame_pending());
    /* An interrupted writer can't stall the reader forever, even across timer wrap. */
    const uint32_t start = g_us = UINT32_MAX - 500u;
    assert(!rf_leds_reader_hold(true));
    assert(g_us - start == 1100u);
    rf_v1_0_0_frame_end();
    assert(rf_v1_0_0_frame_begin(false));    /* the timed-out request released the hold */
    rf_v1_0_0_frame_end();
    assert(rf_leds_reader_hold(true) && rf_leds_reader_hold(false));

    /* A field can start during an unprotected frame without waiting.
     * Re-enabling protection must remember that field. */
    rf_leds_set_hold_enabled(false);
    assert(rf_v1_0_0_frame_begin(false));
    assert(rf_leds_reader_hold(true));
    rf_v1_0_0_frame_end();
    rf_leds_set_hold_enabled(true);
    assert(!rf_v1_0_0_frame_begin(false) && !rf_v1_0_0_frame_pending());
    rf_field_release();
    assert(rf_v1_0_0_frame_pending() && rf_v1_0_0_frame_begin(false));
    rf_v1_0_0_frame_end();
}

int main(void)
{
    test_pins();
    test_led_hold();
    puts("1.0.0 front end: straps, normalized GPIO, LED hold and recovery OK");
    return 0;
}

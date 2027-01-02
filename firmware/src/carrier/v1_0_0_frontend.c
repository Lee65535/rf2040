// SPDX-License-Identifier: MIT
/* 1.0.0, hardware/1.0.0/README.md "Firmware interface". GP3 selects the
 * comparator bias. On older carriers this pin shares UART_RX with GP9.
 * The module straps alone cannot distinguish those boards from 1.0.0. */
#include "v1_0_0_frontend.h"

#include <stdatomic.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "rf2040_pins.h"
#include "rf_board.h"
#include "hal/rf_capture.h"
#include "hal/rf_leds.h"

_Static_assert(RF2040_CARRIER_V1_0_0 && !RF_CARRIER_GP3_HIZ, "RD_POL requires a 1.0.0 build");
_Static_assert(RF_V1_0_0_RD_POL == 3u && RF_ZERO_SHARED_INPUT_MASK == (1u << RF_V1_0_0_RD_POL) &&
                   RF_ZERO_UART_RX == 9u && RF_ZERO_READER_RX == 1u,
               "1.0.0 boot: leave GP3 undriven until the Zero straps are verified");

bool rf_v1_0_0_module_valid(void)
{
    /* A forced ZERO build sets id even when a strap has an open joint. */
    return rf_board.id == RF_BOARD_ZERO && rf_board_id_low_samples == RF_BOARD_ID_SAMPLES &&
           rf_board_id2_low_samples == RF_BOARD_ID_SAMPLES;
}

void rf_capture_polarity(bool high)
{
    gpio_put(RF_V1_0_0_RD_POL, high);
    gpio_set_inover(rf_board.reader_rx, high ? GPIO_OVERRIDE_NORMAL : GPIO_OVERRIDE_INVERT);
}

bool rf_capture_idle(void)
{
    return !gpio_get(rf_board.reader_rx);   /* SIO and both PIO meters see the normalized input */
}

bool rf_v1_0_0_frontend_init(void)
{
    if (!rf_v1_0_0_module_valid()) return false;
    /* Both reader pio_gpio_init calls clear INOVER. Set it after both,
     * with the low bias already latched before enabling the output. */
    gpio_init(RF_V1_0_0_RD_POL);
    gpio_disable_pulls(RF_V1_0_0_RD_POL);
    rf_capture_polarity(false);
    gpio_set_dir(RF_V1_0_0_RD_POL, GPIO_OUT);
    return true;
}

/* Keep LED switching noise out of the moving-baseline receiver. Core0
 * publishes the field hold before checking for a writer, and core1
 * publishes its intent to send before checking the hold. Sequential
 * consistency prevents both from observing the other as idle. A frame
 * already in the FIFO drains in 123 us during the 5 ms field guard. */
static atomic_bool s_reader, s_sending;
static atomic_bool s_gap, s_feedback;
static bool s_pending_feedback;
static bool s_pending;   /* core1 alone owns the frame and coalesces updates */
/* Core1 changes this only between frames. Keep tracking the field on
 * core0 so restoring the hold also covers an already active reader. */
static bool s_hold_enabled = true;
static atomic_uint s_frames;
uint32_t rf_leds_frames(void) { return atomic_load_explicit(&s_frames, memory_order_relaxed); }

bool rf_leds_hold_enabled(void) { return s_hold_enabled; }
void rf_leds_set_hold_enabled(bool enabled) { s_hold_enabled = enabled; }

bool rf_leds_reader_hold(bool on)
{
    /* Only core0 changes the hold. Once acquired, any new s_sending
     * is just an attempt that must observe the hold before writing.
     * A profile change must not time out and drop the live field's hold
     * if core1 pauses between publishing that intent and checking it. */
    if (on && s_reader) return true;
    s_reader = on;
    if (!on) return true;
    const uint32_t start = time_us_32();
    while (s_sending) {
        if (time_us_32() - start >= 1000u) {
            s_reader = false;
            return false;
        }
    }
    return true;
}

/* Same publish-before-check handshake as the field hold. Only console
 * status frames may use a gap, never a stress pattern or a manual frame. */
bool rf_leds_reader_gap(bool idle)
{
    s_gap = idle;
    return idle || !s_feedback;
}

bool rf_v1_0_0_frame_begin(bool feedback)
{
    s_feedback = feedback && s_hold_enabled;
    s_sending = s_hold_enabled;
    s_pending = s_hold_enabled && s_reader && !(feedback && s_gap);
    s_pending_feedback = s_pending && feedback;
    if (s_pending) {
        s_sending = false;
        s_feedback = false;
    }
    return !s_pending;
}

void rf_v1_0_0_frame_end(void)
{
    /* Only core1 writes. Count complete FIFO submissions, including black. */
    atomic_store_explicit(&s_frames, rf_leds_frames() + 1u, memory_order_relaxed);
    s_sending = false;
    s_feedback = false;
}

bool rf_v1_0_0_frame_pending(void)
{
    return s_pending && (!s_hold_enabled || !s_reader || (s_pending_feedback && s_gap));
}

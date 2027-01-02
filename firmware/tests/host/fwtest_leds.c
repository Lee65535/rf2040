// SPDX-License-Identifier: MIT
/* Exercise the real LED driver, budget scaler and 1.0.0 hold at the PIO FIFO. */
#include <assert.h>
#include <stdio.h>
#include "hardware/pio.h"
#include "pico/stdlib.h"
#include "rf2040_pins.h"
#include "hal/rf_leds.h"

static uint32_t now_us, last_put_us, min_gap_us;
static uint32_t fifo[RF_RGB_COUNT];
static unsigned words, spins;

uint32_t time_us_32(void) { return now_us++; }

void tight_loop_contents(void)
{
    /* Catch a signed wait after an idle period longer than half a timer cycle. */
    spins++;
    assert(spins <= RF_RGB_FRAME_US + RF_RGB_LATCH_US);
}

void pio_sm_put_blocking(PIO p, uint sm, uint32_t word)
{
    assert(p == pio1 && sm == 3);
    assert(words < RF_RGB_COUNT);  /* never send two frames for one step */
    if (words == 0) assert(now_us - last_put_us >= min_gap_us);
    fifo[words++] = word;
    last_put_us = now_us;
    min_gap_us = RF_RGB_FRAME_US + RF_RGB_LATCH_US;
    spins = 0;
}

/* Compare the actual GRB words, including the unused low byte. */
static void expect_frame(unsigned r, unsigned g, unsigned b, unsigned pixel)
{
    assert(words == RF_RGB_COUNT);
    const uint32_t colour = (g << 24) | (r << 16) | (b << 8);
    for (unsigned i = 0; i < RF_RGB_COUNT; i++) {
        assert(fifo[i] == (pixel == RF_RGB_COUNT || pixel == i ? colour : 0u));
    }
    words = 0;
}

static void panel(unsigned r, unsigned g, unsigned b) { expect_frame(r, g, b, RF_RGB_COUNT); }
static void white(unsigned pixel, unsigned level) { expect_frame(level, level, level, pixel); }
static void step(unsigned ms, bool running)
{
    now_us += ms * 1000u;
    assert(rf_leds_step(now_us) == running);
}

static void test_level(void)
{
    assert(rf_leds_level() == 255);
    rf_leds_init();
    panel(0, 0, 0);
    rf_leds_panel(100, 51, 19);
    panel(100, 51, 19);
    rf_leds_brightness(128);
    panel(50, 25, 9);
    assert(rf_leds_level() == 128);
    rf_leds_brightness(128);
    assert(words == 0);
    rf_leds_brightness(0);
    panel(0, 0, 0);
    rf_led_set(RF_LED_NFC, true);
    panel(0, 0, 0);
    rf_leds_brightness(77);
    panel(0, 0, 77);
    rf_led_set(RF_LED_NFC, false);
    panel(30, 15, 5);

    rf_leds_brightness(255);
    panel(100, 51, 19);
    rf_leds_panel(255, 255, 255);
    const unsigned full = RF2040_CARRIER_V1_0_0 ? 177 : 255;
    panel(full, full, full);
#if RF2040_CARRIER_V1_0_0
    assert(rf_leds_budget_ma() == 100);
    assert(!rf_leds_set_budget_ma(145) && rf_leds_budget_ma() == 100 && !words);
    assert(rf_leds_set_budget_ma(144));
    panel(255, 255, 255);
    assert(rf_leds_reader_hold(true));
    assert(rf_leds_set_budget_ma(0) && !words);
    assert(rf_leds_reader_hold(false));
    step(1, false);
    panel(0, 0, 0);
    assert(rf_leds_set_budget_ma(60));
    panel(106, 106, 106);
    rf_leds_selftest_start();
    panel(159, 159, 0);
    step(100, true);
    panel(0, 0, 255);
    step(100, true);
    panel(0, 255, 0);
    step(100, true);
    white(0, 178);
    assert(rf_leds_set_budget_ma(144));
    white(0, 255);
    assert(rf_leds_set_budget_ma(RF_RGB_BUDGET_MA));
    white(0, 178);
    rf_leds_panel(255, 51, 10);
    panel(178, 35, 6);
    rf_leds_panel(255, 255, 255);
    panel(177, 177, 177);
#endif
    rf_leds_brightness(100);   /* dim the original colour before budgeting */
    panel(100, 100, 100);
    rf_leds_panel(255, 0, 0);
    panel(100, 0, 0);
}

static void test_walk(void)
{
    rf_leds_selftest_start();
    panel(100, 100, 0);
    step(20, true);
    assert(words == 0);
    rf_leds_brightness(17);   /* redraw the current role without restarting its deadline */
    panel(17, 17, 0);
    step(80, true);
    panel(0, 0, 17);
    step(100, true);
    panel(0, 17, 0);
    step(100, true);
    white(0, 17);
    rf_leds_brightness(0);
    panel(0, 0, 0);
    rf_leds_brightness(41);
    white(0, 41);
    for (unsigned i = 1; i < RF_RGB_COUNT; i++) {
        step(50, true);
        white(i, 41);
    }
    step(50, false);
    panel(41, 0, 0);   /* restore the panel at the new level */

    /* A stored zero must keep every role and every walk pixel dark. */
    rf_leds_brightness(0);
    panel(0, 0, 0);
    rf_leds_selftest_start();
    panel(0, 0, 0);
    for (unsigned i = 0; i < RF_LED_ROLES + RF_RGB_COUNT; i++) {
        step(i < RF_LED_ROLES ? 100 : 50, i + 1 < RF_LED_ROLES + RF_RGB_COUNT);
        panel(0, 0, 0);
    }
    assert(rf_leds_level() == 0);
}

#if RF2040_CARRIER_V1_0_0
static void test_stress(void)
{
    rf_leds_brightness(255);
    panel(177, 177, 177);
    rf_leds_stress(RF_STRESS_DATA);
    panel(177, 177, 177);
    const uint32_t frames = rf_leds_frames();
    assert(rf_leds_reader_hold(true));
    step(1, false);
    assert(!words && rf_leds_frames() == frames);
    rf_leds_set_hold_enabled(false);
    step(1, false);
    panel(177, 177, 177);
    assert(rf_leds_frames() == frames + 1);
    rf_leds_stress(RF_STRESS_LOAD);
    panel(177, 177, 177);
    step(1, false);
    panel(0, 0, 0);
    step(1, false);
    panel(177, 177, 177);
    step(15000, false);
    panel(177, 177, 177);
    assert(!rf_leds_stress_mode());
    rf_leds_set_hold_enabled(true);
    assert(rf_leds_reader_hold(false));
}

static void test_hold(void)
{
    assert(rf_leds_hold_enabled());
    assert(rf_leds_reader_hold(true));
    rf_leds_brightness(80);
    rf_leds_panel(0, 255, 0);
    rf_leds_brightness(43);
    step(1, false);
    assert(words == 0);
    rf_leds_set_hold_enabled(false);
    step(1, false);       /* flush the newest queued frame while RF stays on */
    panel(0, 43, 0);
    step(1, false);
    assert(words == 0);
    rf_leds_panel(255, 0, 0);
    panel(43, 0, 0);
    rf_leds_set_hold_enabled(true);
    rf_leds_panel(0, 255, 0);
    step(1, false);
    assert(words == 0);   /* the same field session is protected again */
    now_us += 0x80000000u;
    assert(rf_leds_reader_hold(false));
    step(0, false);
    panel(0, 43, 0);
    step(1, false);
    assert(words == 0);

    assert(rf_leds_reader_hold(true));
    rf_leds_selftest_start();
    step(100, true);
    assert(words == 0);
    assert(rf_leds_reader_hold(false));
    step(100, true);  /* a new role is due, discard the stale blue frame */
    panel(0, 43, 0);
    assert(rf_leds_reader_hold(true));
    step(100, true);
    rf_leds_brightness(31);
    assert(words == 0);
    assert(rf_leds_reader_hold(false));
    step(1, true);    /* nothing due yet, flush the latest walk pixel */
    white(0, 31);
    assert(rf_leds_reader_hold(true));
    rf_leds_brightness(0);
    rf_leds_panel(255, 255, 255);   /* cancel the walk during a hold */
    assert(words == 0);
    assert(rf_leds_reader_hold(false));
    step(100, false);
    panel(0, 0, 0);
    step(100, false);
    assert(words == 0);
}
#endif

static void test_speed(void)
{
    assert(rf_leds_speed() == 100);
    rf_leds_panel(0, 0, 0);
    panel(0, 0, 0);
    rf_leds_brightness(80);
    panel(0, 0, 0);
    rf_leds_set_speed(50);
    rf_leds_effect(RF_LED_CYCLE, 0, 0, 0);
    panel(80, 0, 0);
    step(20, false);
    assert(!words);
    step(1980, false);
    panel(80, 80, 0);
    rf_leds_set_speed(0);
    step(5000, false);
    assert(!words);
    rf_leds_reader(RF_LED_CARD);
    panel(0, 0, 80);
    uint8_t rgb[3];
    assert(rf_leds_get_effect(rgb) == RF_LED_CYCLE && !rgb[0] && !rgb[1] && !rgb[2]);
    rf_leds_reader(RF_LED_RESTORE);
    panel(80, 80, 0);
    rf_leds_set_speed(200);
    step(500, false);
    panel(0, 80, 0);
    rf_leds_effect(RF_LED_WAVE, 255, 0, 0);
    expect_frame(80, 0, 0, 0);
    step(40, false);
    assert(!words);
    step(20, false);
    assert(words == RF_RGB_COUNT && fifo[0] == (80u << 16) && fifo[1] == fifo[0] && !fifo[2]);
    words = 0;
    rf_leds_set_speed(100);
    rf_leds_brightness(0);
    panel(0, 0, 0);
}

static void test_effects(void)
{
    rf_leds_panel(0, 0, 0);
    panel(0, 0, 0);
    rf_leds_brightness(80);
    panel(0, 0, 0);
    now_us = UINT32_MAX - 400000u;
    rf_leds_effect(RF_LED_BREATHE, 0, 0, 255);
    panel(0, 0, 80);
    step(800, false);
    panel(0, 0, 39);
    step(800, false);
    panel(0, 0, 0);
    step(1600, false);
    panel(0, 0, 80);
    rf_leds_effect(RF_LED_CYCLE, 0, 0, 0);
    panel(80, 0, 0);
    step(2000, false);
    panel(0, 80, 0);
    rf_leds_reader(RF_LED_SCANNING);
    panel(80, 80, 80);
    rf_leds_reader(RF_LED_CARD);
    panel(0, 0, 80);
    rf_leds_reader(RF_LED_CARD);
    step(2000, false);
    assert(!words);
    rf_leds_reader(RF_LED_ERROR);
    panel(80, 0, 0);
    rf_leds_reader(RF_LED_RESTORE);
    panel(0, 0, 80);
    rf_leds_effect(RF_LED_RAINBOW, 0, 0, 0);
    assert(words == RF_RGB_COUNT && fifo[0] == (80u << 16));
    for (unsigned i = 1; i < RF_RGB_COUNT; i++) assert(fifo[i] != fifo[i - 1]);
    const uint32_t next = fifo[1];
    words = 0;
    step(6000 / RF_RGB_COUNT, false);
    assert(words == RF_RGB_COUNT && fifo[0] == next);
    words = 0;
    rf_leds_effect(RF_LED_CHASE, 0, 255, 0);
    for (unsigned i = 0; i <= RF_RGB_COUNT; i++) {
        if (i) step(160, false);
        assert(words == RF_RGB_COUNT && fifo[i % RF_RGB_COUNT] == (80u << 24));
        assert(fifo[(i + 1) % RF_RGB_COUNT] == 0);
        assert(fifo[(i + RF_RGB_COUNT - 1) % RF_RGB_COUNT] == (20u << 24));
        words = 0;
    }
    rf_leds_effect(RF_LED_WAVE, 255, 0, 0);
    for (unsigned i = 0; i <= 2 * RF_RGB_COUNT; i++) {
        if (i) step(120, false);
        assert(words == RF_RGB_COUNT);
        for (unsigned k = 0; k < RF_RGB_COUNT; k++) {
            unsigned age = (i + 2 * RF_RGB_COUNT - k) % (2 * RF_RGB_COUNT);
            assert(fifo[k] == (age < RF_RGB_COUNT ? 80u << 16 : 0u));
        }
        words = 0;
    }
    rf_leds_brightness(0);
    panel(0, 0, 0);
    step(120, false);
    panel(0, 0, 0);
    rf_leds_panel(0, 0, 0);
    panel(0, 0, 0);
    step(1000, false);
    assert(!words);
}

#if RF2040_CARRIER_V1_0_0
static void test_feedback_gap(void)
{
    rf_leds_brightness(255);
    panel(0, 0, 0);
    assert(rf_leds_reader_hold(true));
    rf_leds_reader(RF_LED_SCANNING);
    step(1, false);
    assert(!words);
    assert(rf_leds_reader_gap(true));
    step(1, false);
    panel(177, 177, 177);
    rf_leds_reader(RF_LED_CARD);
    panel(0, 0, 255);
    assert(now_us - last_put_us >= RF_RGB_FRAME_US);
    assert(rf_leds_reader_gap(false));
    rf_leds_reader(RF_LED_ERROR);
    rf_leds_reader(RF_LED_RESTORE);
    assert(!words);
    assert(rf_leds_reader_gap(true));
    step(1, false);
    panel(0, 0, 0);
    rf_leds_effect(RF_LED_CYCLE, 0, 0, 0);
    step(2000, false);
    assert(!words);  /* regular effects cannot use the feedback gap */
    assert(rf_leds_reader_gap(false) && rf_leds_reader_hold(false));
    step(1, false);
    panel(0, 255, 0);
}
#endif

int main(void)
{
    rf_board_select(RF_BOARD_ZERO, RF_BOARD_SRC_FORCED);
    now_us = last_put_us = UINT32_MAX - 200u;  /* initial or inter-frame wait wraps */
    min_gap_us = RF_RGB_INIT_LATCH ? RF_RGB_LATCH_US : 0u;
    test_level();
    test_walk();
#if RF2040_CARRIER_V1_0_0
    test_hold();
    test_stress();
#endif
    test_speed();
    test_effects();
#if RF2040_CARRIER_V1_0_0
    test_feedback_gap();
#endif
    puts(RF_CARRIER_NAME " LED brightness, self-test walk and frame scheduling OK");
    return 0;
}

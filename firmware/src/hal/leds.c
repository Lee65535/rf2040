// SPDX-License-Identifier: MIT
/* Clean-room: fresh implementation against behaviors.md BEH-DIAG-2.
 * hardware.md §3.6: a chain of RF_RGB_COUNT WS2812-protocol RGB LEDs
 * on one data line (rf_board.rgb), driven by PIO1 SM3
 * with 16 cycles per bit. Capture owns PIO0 SM0 / PIO1 SM0.
 * Every frame goes through rf_led_budget_scale() (pure, host-tested), which
 * caps the sum of its channel values at the live budget.
 * Rev B6: the 3.3->5 V data shifter is Q2 2N7002 + R21 1 kOhm to Z5V, which
 * INVERTS (GPIO high -> DIN low), so the RGB pad's output is inverted
 * (IO_BANK0 OUTOVER = INVERT, RF_RGB_PAD_INVERT) and the PIO waveform reaches
 * the chain non-inverted, idling low between frames (hardware.md §3.6). */
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pio.h"

#include "rf2040_pins.h"
#include "rf_board.h"
#include "rf_led_budget.h"
#include "rf_leds.h"
#if RF2040_CARRIER_V1_0_0
#include "carrier/v1_0_0_frontend.h"
#endif
#if RF_RGB_PIO_C3   /* C3 / 1.0.0 side emitters, B6 / C2 use legacy timing */
#include "rf_ws2812_sk6812d.pio.h"
#else
#include "rf_ws2812.pio.h"
#endif

#define RF_RGB_PIO     pio1
#define RF_RGB_SM      3u
#define RF_RGB_SM_HZ   12500000u   /* 80 ns/cycle, 16 cycles/bit */

/* Wire time of one frame and the latch gap: config/rf2040_carrier.h
 * (369 us for 12, 123 us for 4; 300 us latch, host-checked). */
#define RGB_FRAME_US   RF_RGB_FRAME_US
#define RGB_LATCH_US   RF_RGB_LATCH_US

#define RGB_CH         (RF_RGB_COUNT * RF_LED_CH_PER_LED)

/* Whole-panel role colours, rf_led_t order = priority IND > NFC > RSSI.
 * Full-scale inputs: rf_led_frame_compose() scales every frame to the
 * configured budget (RF_RGB_SUM_MAX), so each role gets the brightest frame
 * that budget allows for the fitted chain. */
static const rf_rgb_t s_role_rgb[RF_LED_ROLES] = {
    [RF_LED_IND] = {.r = 255, .g = 255, .b = 0},  /* yellow */
    [RF_LED_NFC] = {.r = 0, .g = 0, .b = 255},    /* blue   */
    [RF_LED_RSSI] = {.r = 0, .g = 255, .b = 0},   /* green  */
};

_Static_assert(RF_LED_RSSI + 1 == RF_LED_ROLES, "one role per rf_led_t");
_Static_assert(RF_LED_CH_PER_LED == 3u, "one GRB word per pixel");

static bool s_ready;
static uint32_t s_last_us, s_gap_us;   /* time of last FIFO write and required wire + latch time */
/* non-blocking self-test (M3-S1b): step 0..RF_LED_ROLES-1 roles, then the chain walk, then restore */
static bool s_st_on;
static unsigned s_st_step;
static uint32_t s_st_due;
static bool s_on[RF_LED_ROLES];
static rf_rgb_t s_panel;
static rf_led_effect_t s_effect;
static uint32_t s_effect_at, s_tick;
static uint8_t s_speed = 100u, s_tick_fraction;
#define EFFECT_US 20000u
#define CHASE_TICKS 8u
#define WAVE_TICKS 6u
static rf_reader_led_t s_reader_led;
static const rf_rgb_t s_reader_rgb[] = {
    [RF_LED_SCANNING] = {255, 255, 255},
    [RF_LED_CARD] = {0, 0, 255},
    [RF_LED_ERROR] = {255, 0, 0},
};
static uint8_t s_level = 255u;
static uint8_t s_frame[RGB_CH];

#if RF2040_CARRIER_V1_0_0
static rf_led_stress_t s_stress;
static uint32_t s_stress_until, s_refresh_due;
static bool s_black, s_frame_feedback;
static uint8_t s_budget_ma = RF_RGB_BUDGET_MA;
#define RGB_SUM_LIMIT ((s_budget_ma * 255u) / RF_RGB_MA_PER_CH_FULL)

/* OPSCO A/1 p.3 recommends 70% grayscale when all three channels
 * light. The aggregate budget alone cannot enforce this for a single
 * walk pixel or an unequal mix. Scale together to preserve the hue.
 * Only an explicit budget above 100 mA unlocks higher tricolour drive. */
static void limit_tricolour(void)
{
    if (s_budget_ma > 100u) return;
    for (unsigned i = 0; i < RGB_CH; i += 3u) {
        uint8_t *p = s_frame + i;
        if (!p[0] || !p[1] || !p[2]) continue;
        unsigned peak = p[0] > p[1] ? p[0] : p[1];
        if (p[2] > peak) peak = p[2];
        if (peak > 178u)
            for (unsigned k = 0; k < 3u; k++) p[k] = (uint8_t)(p[k] * 178u / peak);
    }
}
#else
#define RGB_SUM_LIMIT RF_RGB_SUM_MAX
#endif

static void send_frame(bool feedback)
{
    if (!s_ready) {
        return;
    }
    /* Last guard before the wire: whatever built the frame, it never
     * exceeds the budget (no-op when it already fits). */
    (void)rf_led_budget_scale(s_frame, RGB_CH, RGB_SUM_LIMIT);
#if RF2040_CARRIER_V1_0_0
    limit_tricolour();
#endif
    /* Back-to-back frames would run together: wait out the previous frame
     * plus the latch gap (conservatively counted from its last FIFO put).
     * M3-S1b: polled (no sleep / default alarm pool: core1 calls this, §1.2). */
    /* An idle panel or a reader hold can last longer than half a 32-bit
     * timer cycle. Compare unsigned elapsed time to the short gap. */
    while (time_us_32() - s_last_us < s_gap_us) {
        tight_loop_contents();
    }
#if RF2040_CARRIER_V1_0_0
    s_frame_feedback = feedback;
    if (!rf_v1_0_0_frame_begin(feedback)) return;
#else
    (void)feedback;
#endif
    for (unsigned i = 0; i < RF_RGB_COUNT; i++) {
        const uint8_t *p = &s_frame[i * RF_LED_CH_PER_LED];
        const uint32_t grb = ((uint32_t)p[0] << 16) | ((uint32_t)p[1] << 8) | p[2];
        pio_sm_put_blocking(RF_RGB_PIO, RF_RGB_SM, grb << 8);   /* MSB first, 24 bits */
    }
    s_last_us = time_us_32();
    s_gap_us = RGB_FRAME_US + RGB_LATCH_US;
#if RF2040_CARRIER_V1_0_0
    /* A live field has no field-start guard to drain the FIFO. */
    if (feedback && rf_leds_hold_enabled())
        while (time_us_32() - s_last_us < RGB_FRAME_US) tight_loop_contents();
    rf_v1_0_0_frame_end();
#endif
}

/* Six linear hue segments, one turn in six seconds at 50 Hz. */
static rf_rgb_t wheel(unsigned tick)
{
    tick %= 300u;
    const uint8_t up = (uint8_t)((tick % 50u) * 255u / 50u);
    const uint8_t down = 255u - up;
    switch (tick / 50u) {
    case 0: return (rf_rgb_t){255, up, 0};
    case 1: return (rf_rgb_t){down, 255, 0};
    case 2: return (rf_rgb_t){0, 255, up};
    case 3: return (rf_rgb_t){0, down, 255};
    case 4: return (rf_rgb_t){up, 0, 255};
    default: return (rf_rgb_t){255, 0, down};
    }
}

static void effect_frame(void)
{
    if (s_effect == RF_LED_CYCLE) {
        rf_led_frame_compose(s_frame, RF_RGB_COUNT, wheel(s_tick), NULL, NULL, 0, s_level, RGB_SUM_LIMIT);
        return;
    }
    if (s_effect == RF_LED_BREATHE) {
        /* Dim the limited peak so the current cap doesn't flatten the pulse. */
        rf_led_frame_compose(s_frame, RF_RGB_COUNT, s_panel, NULL, NULL, 0, s_level, RGB_SUM_LIMIT);
        /* Smoothstep over each 80-tick half of the breathing cycle. */
        unsigned x = s_tick % 160u;
        x = x < 80u ? 80u - x : x - 80u;
        rf_led_dim(s_frame, RGB_CH, (uint8_t)(255u * x * x * (240u - 2u * x) / (80u * 80u * 80u)));
        return;
    }
    for (unsigned i = 0; i < RF_RGB_COUNT; ++i) {
        uint8_t *p = &s_frame[3u * i];
        rf_rgb_t c = s_panel;
        if (s_effect == RF_LED_RAINBOW) c = wheel(s_tick + 300u * i / RF_RGB_COUNT);
        if (s_effect == RF_LED_WAVE) {
            const unsigned edge = s_tick / WAVE_TICKS % (2u * RF_RGB_COUNT);
            const bool lit = edge < RF_RGB_COUNT ? i <= edge : i > edge - RF_RGB_COUNT;
            if (!lit) c = (rf_rgb_t){0, 0, 0};
        }
        p[0] = c.g;
        p[1] = c.r;
        p[2] = c.b;
        if (s_effect == RF_LED_CHASE) {
            /* One bright pixel every 160 ms, with two fading tail pixels. */
            const unsigned age = (s_tick / CHASE_TICKS + RF_RGB_COUNT - i) % RF_RGB_COUNT;
            rf_led_dim(p, 3u, age == 0 ? 255 : age == 1 ? 64 : age == 2 ? 16 : 0);
        }
    }
    rf_led_dim(s_frame, RGB_CH, s_level);
}

static bool effect_visible(void)
{
    if (!s_effect || s_reader_led) return false;
    for (unsigned i = 0; i < RF_LED_ROLES; i++) if (s_on[i]) return false;
    return true;
}

static void draw_panel(bool feedback)
{
    if (effect_visible()) {
        effect_frame();
    } else {
        const rf_rgb_t colour = s_reader_led ? s_reader_rgb[s_reader_led] : s_panel;
        rf_led_frame_compose(s_frame, RF_RGB_COUNT, colour, s_role_rgb, s_on,
                             RF_LED_ROLES, s_level, RGB_SUM_LIMIT);
    }
    send_frame(feedback);
}

static void push_frame(void) { draw_panel(false); }

void rf_leds_reader(rf_reader_led_t state)
{
    if (state == s_reader_led || (unsigned)state > RF_LED_ERROR) return;
#if RF2040_CARRIER_V1_0_0
    if (s_stress) return;
#endif
    s_st_on = false;
    s_reader_led = state;
    draw_panel(true);
}

void rf_leds_init(void)
{
    if (!s_ready) {   /* idempotent: fatal_halt() may call it again */
        PIO p = RF_RGB_PIO;
        if (pio_sm_is_claimed(p, RF_RGB_SM) ||
            !pio_can_add_program(p, &rf_ws2812_program)) {
            return;   /* LEDs are diagnostics only: degrade silently */
        }
        const uint pin = rf_board.rgb;
        uint off = (uint)pio_add_program(p, &rf_ws2812_program);
        pio_sm_claim(p, RF_RGB_SM);

        pio_gpio_init(p, pin);   /* FUNCSEL PIO1 (clears every override) */
        /* After pio_gpio_init (which rewrites CTRL) and before the output is
         * enabled: the first level the pad drives is the inverted idle low
         * (pad high, Q2 on, DIN low), never a high glitch on DIN. */
        gpio_set_outover(pin, RF_RGB_PAD_INVERT ? GPIO_OVERRIDE_INVERT : GPIO_OVERRIDE_NORMAL);
        pio_sm_set_consecutive_pindirs(p, RF_RGB_SM, pin, 1, true);

        pio_sm_config c = rf_ws2812_program_get_default_config(off);
        sm_config_set_sideset_pins(&c, pin);
        sm_config_set_out_shift(&c, false, true, 24);   /* MSB first, autopull 24 */
        sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
        float div = (float)clock_get_hz(clk_sys) /
                    (float)RF_RGB_SM_HZ;
        sm_config_set_clkdiv(&c, div);   /* 27.12 at ratio 25, 10.848 at 10 */

        pio_sm_init(p, RF_RGB_SM, off, &c);
        pio_sm_set_enabled(p, RF_RGB_SM, true);
        /* Hold DIN low for a reset after enabling Q2, even on a warm boot. */
        s_last_us = time_us_32();
        s_gap_us = RF_RGB_INIT_LATCH ? RGB_LATCH_US : 0u;
        s_ready = true;
    }
    for (unsigned i = 0; i < RF_LED_ROLES; i++) {
        s_on[i] = false;
    }
    s_effect = RF_LED_STATIC;
    s_reader_led = RF_LED_RESTORE;
    s_panel = (rf_rgb_t){0, 0, 0};
    push_frame();
}

void rf_led_set(rf_led_t led, bool on)
{
    if ((unsigned)led >= RF_LED_ROLES || s_on[led] == on) {
        return;
    }
    s_on[led] = on;
    push_frame();
}

void rf_led_toggle(rf_led_t led)
{
    if ((unsigned)led >= RF_LED_ROLES) {
        return;
    }
    rf_led_set(led, !s_on[led]);
}

rf_led_effect_t rf_leds_get_effect(uint8_t rgb[3])
{
    rgb[0] = s_panel.r;
    rgb[1] = s_panel.g;
    rgb[2] = s_panel.b;
    return s_effect;
}

void rf_leds_panel(uint8_t r, uint8_t g, uint8_t b)
{
    rf_leds_effect(RF_LED_STATIC, r, g, b);
}

void rf_leds_effect(rf_led_effect_t effect, uint8_t r, uint8_t g, uint8_t b)
{
#if RF2040_CARRIER_V1_0_0
    s_stress = RF_STRESS_OFF;
#endif
    s_st_on = false;   /* a direct panel colour ends a running self-test */
    s_effect = effect;
    s_effect_at = time_us_32();
    s_tick = 0;
    s_tick_fraction = 0;
    s_reader_led = RF_LED_RESTORE;
    s_panel = (rf_rgb_t){.r = r, .g = g, .b = b};
    push_frame();
}

static void selftest_show(unsigned step);

static void redraw(void)
{
    if (s_st_on) selftest_show(s_st_step);
    else push_frame();
}

#if RF2040_CARRIER_V1_0_0
rf_led_stress_t rf_leds_stress_mode(void) { return s_stress; }

void rf_leds_stress(rf_led_stress_t mode)
{
    if (mode == RF_STRESS_OFF && !s_stress) return;
    s_st_on = false;
    s_effect = RF_LED_STATIC;
    s_reader_led = RF_LED_RESTORE;
    s_stress = mode;
    s_black = false;
    const uint32_t now = time_us_32();
    s_stress_until = now + 15000000u;
    s_refresh_due = now + 751u;
    push_frame();
}

uint8_t rf_leds_budget_ma(void) { return s_budget_ma; }

bool rf_leds_set_budget_ma(uint8_t ma)
{
    if (ma > RF_RGB_FULL_MA) return false;
    if (ma != s_budget_ma) {
        s_budget_ma = ma;
        redraw();
    }
    return true;
}
#endif

void rf_leds_set_speed(uint8_t percent) { s_speed = percent; }
uint8_t rf_leds_speed(void) { return s_speed; }

uint8_t rf_leds_level(void) { return s_level; }

void rf_leds_brightness(uint8_t level)
{
    if (s_level == level) {
        return;
    }
    s_level = level;
    redraw();
}

/* Self-test (BEH-DIAG-2) as a non-blocking walk (M3-S1b, §3.4): rf_leds_selftest_start shows the first
 * frame, rf_leds_step(now) advances it (each role RGB_ROLE_MS, then each chain index RGB_WALK_MS, then the
 * composed role / panel frame again). Never sleeps; a frame waits at most for the previous one's latch. */
#define RGB_ROLE_MS 100u
#define RGB_WALK_MS 50u

static void selftest_show(unsigned step)
{
    if (step < RF_LED_ROLES) {
        /* Each role as whole-panel colour, shown alone (independent of which
         * roles are currently on, so priority cannot hide one). */
        bool only[RF_LED_ROLES] = { false };
        only[step] = true;
        (void)rf_led_frame_compose(s_frame, RF_RGB_COUNT, s_panel, s_role_rgb, only,
                                   RF_LED_ROLES, s_level, RGB_SUM_LIMIT);
        send_frame(false);
        return;
    }
    /* White before dimming is 255 per channel, so the channel after
     * dimming equals the level. A muted panel stays dark during boot. */
    const unsigned i = step - RF_LED_ROLES;
    for (unsigned k = 0; k < RGB_CH; k++) {
        s_frame[k] = 0u;
    }
    for (unsigned k = 0; k < RF_LED_CH_PER_LED; k++) {
        s_frame[i * RF_LED_CH_PER_LED + k] = s_level;
    }
    send_frame(false);
}

void rf_leds_selftest_start(void)
{
#if RF2040_CARRIER_V1_0_0
    s_stress = RF_STRESS_OFF;
#endif
    s_effect = RF_LED_STATIC;
    s_reader_led = RF_LED_RESTORE;
    s_st_on = true;
    s_st_step = 0u;
    selftest_show(0u);
    s_st_due = time_us_32() + RGB_ROLE_MS * 1000u;
}

bool rf_leds_step(uint32_t now_us)
{
#if RF2040_CARRIER_V1_0_0
    /* Refresh the same colour to exercise DIN alone, or alternate with
     * black to include load steps. No catch-up bursts after USB stalls. */
    if (s_stress && (int32_t)(now_us - s_stress_until) >= 0) {
        rf_leds_stress(RF_STRESS_OFF);
        return false;
    }
    if (s_stress && (int32_t)(now_us - s_refresh_due) >= 0) {
        s_refresh_due = now_us + 751u;
        s_black = s_stress == RF_STRESS_LOAD && !s_black;
        if (s_black) {
            for (unsigned i = 0; i < RGB_CH; ++i) s_frame[i] = 0u;
            send_frame(false);
        } else push_frame();
        return false;
    }
#endif
    /* now_us can predate a command handled during this same core1 poll. */
    if (s_effect && (int32_t)(now_us - s_effect_at) >= (int32_t)EFFECT_US) {
        const uint32_t ticks = (now_us - s_effect_at) / EFFECT_US;
        s_effect_at += ticks * EFFECT_US;
        const uint32_t prev = s_tick;
        /* Scale animation time, keeping the 50 Hz frame limit. Carry
         * hundredths across polls and speed changes, including pause. */
        const uint32_t scaled = ticks * s_speed + s_tick_fraction;
        s_tick += scaled / 100u;
        s_tick_fraction = (uint8_t)(scaled % 100u);
        const unsigned interval = s_effect == RF_LED_CHASE ? CHASE_TICKS :
                                  s_effect == RF_LED_WAVE ? WAVE_TICKS : 1u;
        if (effect_visible() && prev / interval != s_tick / interval) {
            push_frame();
            return false;
        }
    }
    if (!s_st_on || (int32_t)(now_us - s_st_due) < 0) {
#if RF2040_CARRIER_V1_0_0
        /* A due step below supersedes any frame deferred by a reader hold.
         * Flush the pending frame only when there is no newer one to send. */
        if (rf_v1_0_0_frame_pending()) send_frame(s_frame_feedback);
#endif
        return s_st_on;
    }
    s_st_step++;
    if (s_st_step >= RF_LED_ROLES + RF_RGB_COUNT) {
        s_st_on = false;
        push_frame();   /* the composed role / panel frame is restored */
        return false;
    }
    selftest_show(s_st_step);
    s_st_due = now_us + (s_st_step < RF_LED_ROLES ? RGB_ROLE_MS : RGB_WALK_MS) * 1000u;
    return true;
}

void rf_leds_selftest(void)
{
    rf_leds_selftest_start();
    while (rf_leds_step(time_us_32())) {
        tight_loop_contents();
    }
}

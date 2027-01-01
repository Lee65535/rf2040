/* SPDX-License-Identifier: MIT
 * Host test: the REAL src/hal/host_detect.c (FR-HOST-1 static strap) on a pad model, built twice:
 *   fwtest_host_detect       -DRF2040_APP=1 (the M3 app): rf_host_detect_boot RETURNS the strap and does
 *                            not lock; host_link records the lock (an SPI strap as UART, §9: no SPI
 *                            transport in M3), so rf_host_transport() names the transport served
 *                            (m3-design §15.11 review fix; before it, the first-wins lock kept SPI)
 *   fwtest_host_detect_demo  RF2040_APP unset (the demo images): the strap locks at once, as before.
 * Both boards (rf_board_select), each strap (UART, I2C, SPI) and none (pull-ups armed, no lock). */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pico.h"
#include "hardware/carrier_regs.h"

/* ---- the pad model host_detect.c sees (SDK names; values per the SDK: GPIO_IRQ_EDGE_FALL 4, RISE 8) */
#define GPIO_IN false
#define GPIO_IRQ_EDGE_FALL 0x4u
#define GPIO_IRQ_EDGE_RISE 0x8u
static bool g_host_high[30];     /* a host's idle-high driver / pull-up on the pin */
static int g_pull[30];           /* -1 down, +1 up, 0 none */
static unsigned g_sio_inits;
static uint32_t g_t;
static void gpio_init(uint g) { g_sio_inits++; (void)g; }
static void gpio_set_dir(uint g, bool out) { (void)g; (void)out; }
static void gpio_pull_down(uint g) { g_pull[g] = -1; }
static void gpio_pull_up(uint g) { g_pull[g] = 1; }
static bool gpio_get(uint g) { return g_host_high[g] || g_pull[g] > 0; }
static void gpio_acknowledge_irq(uint g, uint32_t ev) { io_bank0_hw->intr[g / 8u] &= ~(ev << (4u * (g % 8u))); }
static void tight_loop_contents(void) { g_t += 50u; }
uint32_t time_us_32(void) { return g_t; }

static union { io_bank0_hw_t hw; uint8_t raw[0x2000]; } s_io;
static union { pwm_hw_t hw; uint8_t raw[0x2000]; } s_pwm;
static union { pads_bank0_hw_t hw; uint8_t raw[0x2000]; } s_pads;
io_bank0_hw_t *const mock_io_bank0_hw = &s_io.hw;
pwm_hw_t *const mock_pwm_hw = &s_pwm.hw;
pads_bank0_hw_t *const mock_pads_bank0_hw = &s_pads.hw;

#include "../../src/hal/host_detect.c"

#ifndef RF2040_APP
#define APP 0
#else
#define APP RF2040_APP
#endif

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 60) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

int main(void)
{
    static const rf_transport_t straps[4] = { RF_TRANSPORT_NONE, RF_TRANSPORT_UART, RF_TRANSPORT_I2C,
                                              RF_TRANSPORT_SPI };
    for (int b = 0; b < 2; b++) {
        for (int k = 0; k < 4; k++) {
            rf_board_select(b ? RF_BOARD_ZERO : RF_BOARD_PICO, RF_BOARD_SRC_FORCED);
            unsigned pins[RF_HOST_PIN_COUNT];
            rf_host_pins(&rf_board, pins);
            memset(g_host_high, 0, sizeof g_host_high);
            memset(g_pull, 0, sizeof g_pull);
            s_locked = RF_TRANSPORT_NONE;          /* a fresh boot (the file's own static, #included) */
            const rf_transport_t want = straps[k];
            if (want == RF_TRANSPORT_UART) g_host_high[pins[RF_HOST_PIN_UART_RX]] = true;
            if (want == RF_TRANSPORT_I2C) {
                g_host_high[pins[RF_HOST_PIN_I2C_SDA]] = true;
                g_host_high[pins[RF_HOST_PIN_I2C_SCL]] = true;
            }
            if (want == RF_TRANSPORT_SPI) g_host_high[pins[RF_HOST_PIN_SPI_CS]] = true;
            const uint32_t t0 = g_t;
            const rf_transport_t t = rf_host_detect_boot();
            CHECK(t == want && (uint32_t)(g_t - t0) >= 10000u, "board %d strap %s: sampled %s after >= 10 ms", b,
                  rf_transport_str(want), rf_transport_str(t));
            if (want == RF_TRANSPORT_NONE) {
                CHECK(rf_host_transport() == RF_TRANSPORT_NONE && g_pull[pins[RF_HOST_PIN_SPI_CS]] == 1,
                      "board %d no strap: no lock, pull-ups armed", b);
                continue;
            }
#if APP
            CHECK(rf_host_transport() == RF_TRANSPORT_NONE,
                  "app, board %d: the strap %s is returned, not locked (got %s)", b, rf_transport_str(want),
                  rf_transport_str(rf_host_transport()));
            /* host_link's lock (host_lock.c maps SPI to UART) is the one recorded */
            const rf_transport_t served = want == RF_TRANSPORT_SPI ? RF_TRANSPORT_UART : want;
            rf_host_lock(served);
            CHECK(rf_host_transport() == served, "app, board %d strap %s: rf_host_transport() == %s (got %s)", b,
                  rf_transport_str(want), rf_transport_str(served), rf_transport_str(rf_host_transport()));
#else
            CHECK(rf_host_transport() == want, "demo, board %d: the strap %s locks at boot (got %s)", b,
                  rf_transport_str(want), rf_transport_str(rf_host_transport()));
            rf_host_lock(RF_TRANSPORT_UART);
            CHECK(rf_host_transport() == want, "demo: first lock wins");
#endif
        }
    }
    printf("fwtest_host_detect (RF2040_APP %d): %d checks, %d failures\n", APP, g_checks, g_fail);
    return g_fail ? EXIT_FAILURE : EXIT_SUCCESS;
}

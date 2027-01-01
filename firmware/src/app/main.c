// SPDX-License-Identifier: MIT
/* Boot the selected demo or the dual-core NFC app. */
#include <inttypes.h>
#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>

#include "pico/stdlib.h"
#if !RF2040_APP
#include "pico/stdio_uart.h"   /* the app has no SDK stdio UART driver (§11.1) */
#endif
#include "hardware/uart.h"
#include "hardware/flash.h"

#include "rf2040_pins.h"
#include "rf_board.h"   /* board identification (docs/board-design.md §1) */

#include "hal/rf_clock.h"
#include "hal/rf_carrier.h"
#include "hal/rf_metronome.h"
#include "hal/rf_dac.h"
#include "hal/rf_thresh.h"   /* rf_thresh_default(): initial duty for the 14A demos */
#include "hal/rf_modulate.h"
#include "hal/rf_leds.h"
#include "hal/rf_status_led.h"
#include "hal/rf_host_detect.h"
#include "hal/rf_capture.h"
#include "engine/rf_engine.h"
#include "proto/iso14a_reader.h"
#include "demo14a.h"   /* M2a demos (docs/m2a-design.md §10) */
#if RF2040_DEMO_TAG
#include "engine/rf_tag_engine.h"
#endif
#if RF2040_DEMO_FELICA || RF2040_DEMO_TAG_FELICA
#include "demo_felica.h"   /* M2c FeliCa demos (docs/m2c-felica-design.md §12) */
#endif
#if RF2040_DEMO_TAG_FELICA
#include "engine/felica_tag_engine.h"
#endif
#if RF2040_DEMO_14B || RF2040_DEMO_TAG_14B
#include "demo_14b.h"   /* M2c ISO 14443B demos (docs/m2c-iso14b-design.md §12) */
#endif
#if RF2040_DEMO_TAG_14B
#include "engine/iso14b_tag_engine.h"
#endif
#if RF2040_DEMO_15693 || RF2040_DEMO_TAG_15693
#include "demo_15693.h"   /* M2c ISO 15693 demos (docs/m2c-iso15693-design.md §12) */
#include "iso15693_reader_rf.h"
#endif
#if RF2040_DEMO_TAG_15693
#include "engine/iso15693_tag_engine.h"
#endif
#if (RF2040_DEMO_FELICA + RF2040_DEMO_TAG_FELICA + RF2040_DEMO_TAG + RF2040_DEMO_14B + RF2040_DEMO_TAG_14B + \
     RF2040_DEMO_15693 + RF2040_DEMO_TAG_15693) > 1
#error "RF2040_DEMO_FELICA, RF2040_DEMO_TAG_FELICA, RF2040_DEMO_TAG, RF2040_DEMO_14B, RF2040_DEMO_TAG_14B, RF2040_DEMO_15693 and RF2040_DEMO_TAG_15693 are mutually exclusive"
#endif
#if RF2040_APP
#if (RF2040_DEMO_FELICA + RF2040_DEMO_TAG_FELICA + RF2040_DEMO_TAG + RF2040_DEMO_14B + RF2040_DEMO_TAG_14B + \
     RF2040_DEMO_15693 + RF2040_DEMO_TAG_15693) > 0
#error "RF2040_APP excludes every RF2040_DEMO_* (docs/m3-design.md §11.1)"
#endif
/* M3 app image (docs/m3-design.md §2.5, §11.1; M3-S1b): one runtime, core0 = RF + dispatcher, core1 =
 * hosts. stdio is the rf_log driver only (pico_enable_stdio_uart 0): the boot lines before core1 runs go
 * straight to the diagnostics UART (uart_write_blocking, app_printf); after rf_log_init every printf lands
 * in core0's log ring and core1 drains it. */
#include <stdarg.h>
#include "pico/multicore.h"
#include "hardware/watchdog.h"
#include "hardware/gpio.h"
#include "hardware/structs/bus_ctrl.h"
#include "hal/rf_tag.h"
#include "rf_app_cfg.h"
#include "rf_status.h"
#include "rf_mailbox.h"
#include "rf_dispatch.h"
#include "rf_core1.h"
#include "rf_log.h"
#include "rf_settings.h"
#include "rf_stats.h"     // rf_stats_boot_latch (/stats reset cause, D-S7c.7)
#include "host_lock.h"   // hl_boot_diag_uart (§6.6 boot lines, D-S4.5)
#include <string.h>
#include "rf_stack.h"    // M3-S7b: stack painting (§12.3 "Stacks", O-10)
#include "hal/rf_rssi.h"   // c2-fix §2 T1: RSSI on the free-running ADC (RF2040_TAG_RSSI)

static void app_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
#define DIAGF app_printf
#else
#define DIAGF printf
#endif

/* ISO/IEC 14443-3: field on for >= 5 ms before the first command. */
#define T1_CARRIER_MS       500u   /* >= FIELD_GUARD (5 ms) */
#define REQA_PERIOD_MS      500u
/* FeliCa reader demo (docs/m2c-felica-design.md §12): field on this long before the first command
 * (>= the 5 ms guard), one round every 500 ms, field off in between. */
#define FELICA_FIELD_GUARD_MS 20u
#define FELICA_PERIOD_MS      500u
/* ISO 14443B reader demo (docs/m2c-iso14b-design.md §12): the same field guard and period. */
#define ISO14B_FIELD_GUARD_MS 20u
#define ISO14B_PERIOD_MS      500u
/* ISO 15693 reader demo (docs/m2c-iso15693-design.md §12): field on (+ the binding's 2 ms guard), 20 ms,
 * one round every 500 ms, field off in between. */
#define ISO15693_FIELD_GUARD_MS 20u
#define ISO15693_PERIOD_MS      500u

#if RF2040_APP
/* §6.6 at boot (M3-S4): no boot lines when the settings say diagnostics never (diag 1), or auto with a
 * fixed UART transport (a PN532 host owns the UART from the first byte). The lines before the settings
 * snapshot (only a clock failure) always print. core1's host_link takes the UART over at its launch.
 * A pin strap to UART is sampled only by core1, so its boot lines still print ("# " lines carry no
 * PN532 preamble) [§15.11 D-S4.5]. */
static bool s_diag_quiet;

static void app_uart_init(uint32_t baud)
{
    // The app has no stdio UART driver (§11.1): the UART itself, same pins as the demos; the rate is the
    // PN532 host rate of the settings (uart_baud, O-2), so a host sees one rate from reset on.
    uart_inst_t *u = rf_board.uart_index ? uart1 : uart0;
    uart_init(u, baud);
    gpio_set_function(rf_board.uart_tx, GPIO_FUNC_UART);
    gpio_set_function(rf_board.uart_rx, GPIO_FUNC_UART);
}

static void app_printf(const char *fmt, ...)
{
    if (s_diag_quiet) {
        return;
    }
    char b[192];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(b, sizeof b, fmt, ap);
    va_end(ap);
    if (n <= 0) {
        return;
    }
    if (n >= (int)sizeof b) {
        n = (int)sizeof b - 1;
    }
    uart_inst_t *u = rf_board.uart_index ? uart1 : uart0;
    static bool bol = true;   // §6.6: every diagnostics line on the PN532 host UART starts with "# "
    for (int i = 0; i < n; i++) {
        if (bol && b[i] != '\n') {
            uart_putc_raw(u, '#');
            uart_putc_raw(u, ' ');
            bol = false;
        }
        if (b[i] == '\n') {
            uart_putc_raw(u, '\r');
            bol = true;
        }
        uart_putc_raw(u, b[i]);
    }
}
#else
static void uart_diag_init(void)
{
    // BEH-CLK-4 pattern: (re)target stdio to the board's diagnostics UART
    // @ 921600 (Pico: UART0 GP12/GP13, RP2040-Zero: UART1 GP4/GP9; rf_board).
    stdio_uart_init_full(rf_board.uart_index ? uart1 : uart0, RF_UART_BAUD,
                         rf_board.uart_tx, rf_board.uart_rx);
}
#endif

static const char *board_src_str(rf_board_src_t src)
{
    switch (src) {
    case RF_BOARD_SRC_DETECTED: return "detected";
    case RF_BOARD_SRC_MAJORITY: return "majority";
    case RF_BOARD_SRC_FORCED:   return "forced (RF2040_BOARD)";
    }
    return "?";
}

/* docs/board-design.md §1: board name, how it was decided, GP2 / GP7 low counts. */
static void print_board(void)
{
    DIAGF("board: %s (%s, GP%u low %u/%u, GP%u low %u/%u)\n", rf_board.name,
           board_src_str(rf_board_src), (unsigned)RF_BOARD_ID_PIN,
           (unsigned)rf_board_id_low_samples, (unsigned)RF_BOARD_ID_SAMPLES,
           (unsigned)RF_BOARD_ID2_PIN, (unsigned)rf_board_id2_low_samples,
           (unsigned)RF_BOARD_ID_SAMPLES);
    if (rf_board_src == RF_BOARD_SRC_MAJORITY) {
        DIAGF("WARNING: board ID inconsistent (GP%u %u/%u low, GP%u %u/%u low) -> %s; "
               "check the GP%u/GP%u pads (Zero: both on shield GND, Pico: both unconnected)\n",
               (unsigned)RF_BOARD_ID_PIN, (unsigned)rf_board_id_low_samples,
               (unsigned)RF_BOARD_ID_SAMPLES, (unsigned)RF_BOARD_ID2_PIN,
               (unsigned)rf_board_id2_low_samples, (unsigned)RF_BOARD_ID_SAMPLES, rf_board.name,
               (unsigned)RF_BOARD_ID_PIN, (unsigned)RF_BOARD_ID2_PIN);
    }
    if (rf_board_src == RF_BOARD_SRC_FORCED) {
        rf_board_src_t auto_src;
        const rf_board_id_t auto_id = rf_board_decide(rf_board_id_low_samples,
                                                      rf_board_id2_low_samples,
                                                      RF_BOARD_ID_SAMPLES, -1, &auto_src);
        if (auto_id != rf_board.id) {
            DIAGF("WARNING: RF2040_BOARD forces %s but the ID pins read %s (%s)\n",
                   rf_board.name, rf_board_table[auto_id].name, board_src_str(auto_src));
        }
    }
}

static void fatal_halt(const char *why)
{
    // FR-CLK-2: refuse, never silently degrade (requirements EXCL-1).
    DIAGF("FATAL: %s\nrf2040 halted.\n", why);
    rf_status_led_init(true);
    rf_leds_init();
    for (;;) {
        rf_led_set(RF_LED_NFC, true);
        sleep_ms(80);
        rf_led_set(RF_LED_NFC, false);
        sleep_ms(80);
    }
}

static void init_status(const char *name, bool ok)
{
    DIAGF("init %s: %s\n", name, ok ? "OK" : "FAIL");
    if (!ok) {
        fatal_halt(name);
    }
}

// BEH-MET-1: 10000 ticks of 32/fc, RF_SYS_PER_FC*32 sysclk per tick (800 at
// 339 MHz, 320 at 135.6 MHz), i.e. 2.36 us per tick => ~23599 us total at
// both ratios. Refuse on mismatch.
static bool metronome_selfcheck(void)
{
    if (!rf_metronome_arm(RF_MET_CHECK_NFC)) {
        fatal_halt("metronome arm(32) refused (BEH-MET-1)");
    }
    if (!rf_metronome_wait_timeout(1000)) {   // synchronise to a wrap edge
        fatal_halt("metronome: no tick within 1000 us (BEH-MET-1)");
    }
    uint32_t t0 = time_us_32();
    for (uint32_t i = 0; i < RF_MET_CHECK_TICKS; i++) {
        if (!rf_metronome_wait_timeout(100)) {
            fatal_halt("metronome: tick timeout during self-check (BEH-MET-1)");
        }
    }
    uint32_t dt = time_us_32() - t0;
    rf_metronome_stop();

#if RF2040_APP
    /* Publish the existing boot measurement before launching core1. */
    rf_core1_boot_args.met_elapsed_us = dt;
#endif
    const uint32_t expected = RF_MET_CHECK_US;
    uint32_t err = (dt > expected) ? dt - expected : expected - dt;
    bool pass = (err <= RF_MET_CHECK_TOL_US);
    DIAGF("metronome: %" PRIu32 " x 32/fc ticks = %" PRIu32
           " us, expected %" PRIu32 " us (+-%u us): %s\n",
           (uint32_t)RF_MET_CHECK_TICKS, dt, expected, (unsigned)RF_MET_CHECK_TOL_US,
           pass ? "PASS" : "FAIL");
    return pass;
}

#if !RF2040_APP
/* test-plan T2.0: print the REQA action list (scope reference for CARR_A):
 * runs of ticks of 32/fc = 2.36 us, level 1 = carrier on, 0 = pause, and
 * the same as a per-tick pattern, one 4-tick Miller symbol per group
 * (SOF, b0..b6 LSB first, EOF logic-0, EOF Y). */
static void print_reqa_actions(void)
{
    rf_action_t a[32];
    uint32_t tail = 0;
    size_t n = iso14a_build_short_frame(ISO14A_REQA, a, sizeof a / sizeof a[0], &tail);
    if (n == 0u) {
        printf("REQA actions: encode FAILED\n");
        return;
    }
    printf("REQA 0x26 actions (unit 32/fc = 2.36 us, 1 = carrier, 0 = pause):\n");
    uint32_t t = 0;
    for (size_t i = 0; i < n; i++) {
        printf("  [%2u] t=%3" PRIu32 " %s x%u\n", (unsigned)i, t,
               a[i].level ? "on   " : "PAUSE", (unsigned)a[i].ticks);
        t += a[i].ticks;
    }
    printf("  total %" PRIu32 " ticks = %" PRIu32 "/fc; last pause end -> TX end = %" PRIu32
           "/fc\n  pattern:", t, t * ISO14A_TICK_FC, tail);
    uint32_t k = 0;
    for (size_t i = 0; i < n; i++) {
        for (unsigned j = 0; j < a[i].ticks; j++, k++) {
            printf("%s%c", (k % 4u) ? "" : " ", a[i].level ? '1' : '0');
        }
    }
    printf("\n");
}

#endif

#if RF2040_APP
/* M3 app boot (docs/m3-design.md §2.5 timeline, §11.1). core0 only until multicore_launch_core1; then core0
 * enters the dispatcher and never returns. */
static char s_usb_serial[2u * FLASH_UNIQUE_ID_SIZE_BYTES + 1u];   /* M3-S5 USB serial string (cached pre-clock) */
static uint32_t s_core1_stack[RF_APP_CORE1_STACK_BYTES / sizeof(uint32_t)] __attribute__((aligned(32)));
/* App arena, USB buffers and UART DMA ring precede the vectors, outside
 * the range zeroed by crt0 (ld/section_ram_vector_table.incl). */
extern uint8_t __rf_arena_start__[], __rf_app_bss_end__[];

int main(void)
{
    rf_stack_paint_core0();                  // M3-S7b: paint SCRATCH_Y below this frame (high-water readout)
    memset(__rf_arena_start__, 0, (size_t)(__rf_app_bss_end__ - __rf_arena_start__));
    rf_board_init();                         // board ID before any other pin (board-design §1)
    rf_status_init((int)rf_board.busy);      // BUSY low, the status slot's spin lock (§3.2)
    app_uart_init(RF_UART_BAUD);

    uint8_t uid[FLASH_UNIQUE_ID_SIZE_BYTES];
    flash_get_unique_id(uid);                // before the clock switch (§2.5); informational + USB serial
    static const char hx[] = "0123456789ABCDEF";
    for (unsigned i = 0; i < sizeof uid; i++) {
        s_usb_serial[2u * i] = hx[uid[i] >> 4];
        s_usb_serial[2u * i + 1u] = hx[uid[i] & 0x0Fu];
    }
    s_usb_serial[2u * sizeof uid] = '\0';

    if (!rf_clock_init()) {
        fatal_halt("cannot achieve clk_sys = " RF_SYSCLK_DESC " exactly (FR-CLK-2)");
    }
    // §2.5: settings snapshot (pure XIP read; M3-S4: before the boot lines, for the §6.6 policy and the
    // UART rate), then the RF resource claim.
    const rf_settings_t *settings = rf_settings_load();
    // §6.6 / D-S4.5: the same rule core1's host_link starts with (review fix: transport 3 falls back to a
    // fixed UART lock, so it is quiet with diag 0 too)
    s_diag_quiet = !hl_boot_diag_uart(settings->transport, settings->diag);
    app_uart_init(settings->uart_baud == 1u ? 115200u : RF_UART_BAUD);   // re-init after the sysclk switch
    DIAGF("\nrf2040 M3 app (docs/m3-design.md)\n");
    rf_core1_boot_args.sys_hz = rf_sysclk_hz();
    rf_core1_boot_args.peri_hz = rf_periclk_hz();
    DIAGF("clk_sys = %" PRIu32 " Hz (" RF_SYSCLK_DESC ", ratio %u), clk_peri = %" PRIu32 " Hz\n",
          rf_core1_boot_args.sys_hz, (unsigned)RF_SYS_PER_FC, rf_core1_boot_args.peri_hz);
    print_board();
    DIAGF("flash uid: %s\n", s_usb_serial);
    if (rp2040_chip_version() < 2u) {        // §7.1 (M3-S5): B0/B1 USB errata; the E5 workaround stays off
        DIAGF("warning: RP2040 chip version %u (B0/B1): USB enumeration errata (E5 fix off, GPIO15 in use)\n",
              (unsigned)rp2040_chip_version());
    }

    init_status("carrier", rf_carrier_init());
    rf_dac_init();
#if RF2040_TAG_RSSI
    rf_rssi_init();                          // c2-fix §2 T1: ADC free-running on rf_board.rssi (pulls off)
#endif
    rf_modulate_init();
    rf_load_off();
    rf_metronome_init();
    init_status("capture", rf_engine_init());
    init_status("tag", rf_tag_init());
    init_status("sm2 programs", rf_tag_sm2_preload());
    // BEH-MET-1 before the LEDs, the watchdog and core1 (S1 review fix): fatal_halt drives the LED from
    // core0 and blocks forever, which is only right while core1 is not running and nothing feeds or arms
    // the watchdog (after the launch it would race core1's LED walk and end in a watchdog reboot loop).
    if (!metronome_selfcheck()) {
        fatal_halt("metronome self-check out of tolerance (BEH-MET-1)");
    }
    rf_status_led_init(false);
    rf_leds_init();                          // LEDs on PIO1 SM3; the self-test runs on core1
    bus_ctrl_hw->priority = BUSCTRL_BUS_PRIORITY_PROC0_BITS;   // core0 (RF) wins bus contention (§1.2)
    rf_mb_init();
    rf_dispatch_init();
    rf_log_init();                           // stdio -> rf_log from here on (§3.9)
    rf_stats_boot_latch();                   // /stats reset cause: before watchdog_enable (D-S7c.7)
    watchdog_enable(RF_APP_WDT_MS, true);    // NFR-4; core1 feeds (§3.4)

    rf_core1_boot_args.settings = settings;
    rf_core1_boot_args.usb_serial = s_usb_serial;
    rf_stack_paint_core1(s_core1_stack, sizeof s_core1_stack);   // M3-S7b: before core1 runs on it
    multicore_launch_core1_with_stack(rf_core1_main, s_core1_stack, sizeof s_core1_stack);
    // no fatal_halt past this point (core1 owns the LEDs, the watchdog is armed)
    rf_dispatch_main();
}
#else
int main(void)
{
    // docs/board-design.md §1: identify the board (GP2 + GP7) before ANY other pin
    // is configured -- every pin below comes from rf_board.
    rf_board_init();
    uart_diag_init();

    // FR-DIAG-1: informational only; must precede the clock switch.
    uint8_t uid[FLASH_UNIQUE_ID_SIZE_BYTES];
    flash_get_unique_id(uid);
#if RF2040_DEMO_TAG
    demo14a_tag_set_id(uid, sizeof uid);   // tag UID source (no flash op later)
#endif
#if RF2040_DEMO_TAG_FELICA
    demo_felica_set_id(uid, sizeof uid);   // FeliCa IDm source (no flash op later)
#endif
#if RF2040_DEMO_TAG_14B
    demo_14b_set_id(uid, sizeof uid);      // CHINA_II UID source (no flash op later)
#endif
#if RF2040_DEMO_TAG_15693
    demo_15693_set_id(uid, sizeof uid);    // 15693 UID source (no flash op later)
#endif

    if (!rf_clock_init()) {
        fatal_halt("cannot achieve clk_sys = " RF_SYSCLK_DESC " exactly (FR-CLK-2)");
    }
    uart_diag_init();   // re-init after the sysclk switch (BEH-CLK-4)

    printf("\nrf2040 M1\n");
    printf("clk_sys = %" PRIu32 " Hz (" RF_SYSCLK_DESC ", ratio %u, nominal %" PRIu32
           " kHz)\n", rf_sysclk_hz(), (unsigned)RF_SYS_PER_FC, (uint32_t)RF_SYSCLK_KHZ_NOMINAL);
    printf("clk_sys measured = %" PRIu32 " kHz\n", rf_sysclk_measured_khz());
    printf("clk_peri = %" PRIu32 " Hz\n", rf_periclk_hz());
    print_board();
    printf("flash uid: ");
    for (unsigned i = 0; i < sizeof uid; i++) {
        printf("%02x", uid[i]);
    }
    printf(" (informational only (EXCL-1: no license gate))\n");

    // architecture.md §4.1 step 5: LED self-test, then host detection.
    rf_leds_init();
    rf_leds_selftest();   // BEH-DIAG-2
    init_status("leds", true);

    rf_transport_t tr = rf_host_detect_boot();   // FR-HOST-1 / BEH-HOST-1
    if (tr != RF_TRANSPORT_NONE) {
        printf("host: %s (idle levels at boot)\n", rf_transport_str(tr));
    } else {
        printf("host: not detected at boot, waiting for traffic (UART/I2C/SPI)\n");
    }

    init_status("carrier", rf_carrier_init());   // BEH-RF-1
    rf_dac_init();        // BEH-RF-5 (default threshold)
    init_status("dac", true);
    rf_modulate_init();   // BEH-RF-4 (idle: load off)
    rf_load_off();
    init_status("modulate", true);
    rf_metronome_init();  // BEH-MET-1 (armed on demand)
    init_status("metronome", true);
    init_status("capture", rf_engine_init());   // BEH-CAP-1/2: PIO0/PIO1 + DMA
    printf("capture: reader prog @%d (count = %" PRIu32 "*w + %" PRIu32
           " cycles), tag prog @%d (not started)\n",
           rf_capture_reader_offset(), rf_capture_reader_count_cycles(),
           rf_capture_reader_count_offset(), rf_capture_tag_offset());
#if RF2040_DEMO_TAG
    init_status("tag", rf_tag_engine_init());   // M2a: PIO1 SM1 TX + time base
#endif
#if RF2040_DEMO_TAG_FELICA
    init_status("tag felica", felica_tag_engine_init());   // M2c: + PIO1 SM2 FeliCa TX
#endif
#if RF2040_DEMO_TAG_14B
    init_status("tag 14b", iso14b_tag_engine_init());   // M2c: + PIO1 SM2 chip TX, PIO0 SM2 env RX
#endif
#if RF2040_DEMO_TAG_15693
    init_status("tag 15693", iso15693_tag_engine_init());   // M2c: + PIO1 SM2 16/fc chip TX, PIO0 SM2 env RX
#endif

    // Per board NET (rf_carrier_derive, config/rf2040_pins.h): net CARR_A
    // non-inverted, high LEVEL/(TOP+1) of the period (12/25 at ratio 25, 5/10
    // at 10), in tenths of a percent; net CARR_B (inverted channel when
    // differential) its complement. Which channel / GPIO carries which net is
    // per board (Zero: CARR_A on channel B, GP29).
    const bool net_a_on_b = rf_board.carrier_net_a_chan != 0u;
    uint32_t duty_x10 = (RF_CARRIER_LEVEL * 1000u) / (RF_CARRIER_TOP + 1u);
    uint32_t duty_b_x10 = RF_CARRIER_DIFFERENTIAL ? 1000u - duty_x10 : duty_x10;
    printf("carrier: %" PRIu32 " Hz (TOP=%u), %s: CARR_A GP%u (ch %c) duty %" PRIu32 ".%" PRIu32
           " %% / CARR_B GP%u (ch %c%s) duty %" PRIu32 ".%" PRIu32 " %%, drive %s\n",
           rf_sysclk_hz() / (RF_CARRIER_TOP + 1u), (unsigned)RF_CARRIER_TOP, rf_board.name,
           (unsigned)(net_a_on_b ? rf_board.carrier_b : rf_board.carrier_a), net_a_on_b ? 'B' : 'A',
           duty_x10 / 10u, duty_x10 % 10u,
           (unsigned)(net_a_on_b ? rf_board.carrier_a : rf_board.carrier_b), net_a_on_b ? 'A' : 'B',
           RF_CARRIER_DIFFERENTIAL ? ", inverted" : "", duty_b_x10 / 10u, duty_b_x10 % 10u,
           RF_CARRIER_DIFFERENTIAL ? "differential (CARR_B = complement)" : "single-ended");
    // ASK level (FeliCa / 14B reader TX; 15693 only if built ASK): board CC word and the
    // per-net high counts it gives (equal on both boards by construction).
    {
        const uint32_t w = rf_carrier_hw.cc_ask;
        const uint32_t cc_net_a = net_a_on_b ? (w >> 16) : (w & 0xFFFFu);
        const uint32_t cc_net_b = net_a_on_b ? (w & 0xFFFFu) : (w >> 16);
        const uint32_t hi_b = RF_CARRIER_DIFFERENTIAL ? RF_CARRIER_TOP + 1u - cc_net_b : cc_net_b;
        printf("carrier ASK: CC 0x%08" PRIx32 ", CARR_A high %" PRIu32 "/%u, CARR_B high %" PRIu32
               "/%u counts per period\n",
               w, cc_net_a, (unsigned)(RF_CARRIER_TOP + 1u), hi_b, (unsigned)(RF_CARRIER_TOP + 1u));
    }
    printf("dac duty=%u\n", (unsigned)RF_DAC_DEFAULT);

    if (!metronome_selfcheck()) {
        fatal_halt("metronome self-check out of tolerance (BEH-MET-1)");
    }

    rf_status_led_init(false);
    print_reqa_actions();   // test-plan T2.0

#if RF2040_DEMO_TAG_15693
    // M2c ISO 15693 tag demo: the generic SLIX-like card on the 15693 tag engine, carrier OFF; threshold
    // calibrated between engine runs (2 s chunks); stats every 10 s when changed.
    for (;;) {
        if (tr == RF_TRANSPORT_NONE) {
            tr = rf_host_detect_poll();   // edges latch between polls
            if (tr != RF_TRANSPORT_NONE) {
                printf("host: %s (first traffic)\n", rf_transport_str(tr));
            }
        }
        demo_15693_tag_run(10000u);
    }
#elif RF2040_DEMO_15693
    // M2c ISO 15693 reader demo: field on, (re)calibrate the reader-tap threshold when due, 16-slot
    // inventory, sysinfo + full read of the first card (no writes by default), field off.
    for (;;) {
        if (tr == RF_TRANSPORT_NONE) {
            tr = rf_host_detect_poll();   // edges latch between polls
            if (tr != RF_TRANSPORT_NONE) {
                printf("host: %s (first traffic)\n", rf_transport_str(tr));
            }
        }
        (void)iso15693_rf_field_on();
        rf_led_set(RF_LED_NFC, true);
        sleep_ms(ISO15693_FIELD_GUARD_MS);
        demo_15693_reader_once();
        rf_field_off();
        rf_led_set(RF_LED_NFC, false);
        sleep_ms(ISO15693_PERIOD_MS);
    }
#elif RF2040_DEMO_TAG_14B
    // M2c ISO 14443B tag demo (T3.x 14B): CHINA_II (unverified) on the 14B tag engine, carrier OFF;
    // threshold calibrated between engine runs (2 s chunks); stats every 10 s when changed.
    for (;;) {
        if (tr == RF_TRANSPORT_NONE) {
            tr = rf_host_detect_poll();   // edges latch between polls
            if (tr != RF_TRANSPORT_NONE) {
                printf("host: %s (first traffic)\n", rf_transport_str(tr));
            }
        }
        demo_14b_tag_run(10000u);
    }
#elif RF2040_DEMO_14B
    // M2c ISO 14443B reader demo (T2.x 14B): field on, (re)calibrate the reader-tap threshold when
    // due, WUPB N = 4, ATTRIB + CHINA_II UID command + HLTB on the first card, field off.
    for (;;) {
        if (tr == RF_TRANSPORT_NONE) {
            tr = rf_host_detect_poll();   // edges latch between polls
            if (tr != RF_TRANSPORT_NONE) {
                printf("host: %s (first traffic)\n", rf_transport_str(tr));
            }
        }
        rf_field_on();
        rf_led_set(RF_LED_NFC, true);
        sleep_ms(ISO14B_FIELD_GUARD_MS);
        demo_14b_reader_once();
        rf_field_off();
        rf_led_set(RF_LED_NFC, false);
        sleep_ms(ISO14B_PERIOD_MS);
    }
#elif RF2040_DEMO_TAG_FELICA
    // M2c FeliCa tag demo (T3.6): a Lite-S card on the FeliCa tag engine, carrier OFF;
    // threshold calibrated between engine runs; stats every 10 s when changed.
    for (;;) {
        if (tr == RF_TRANSPORT_NONE) {
            tr = rf_host_detect_poll();   // edges latch between polls
            if (tr != RF_TRANSPORT_NONE) {
                printf("host: %s (first traffic)\n", rf_transport_str(tr));
            }
        }
        demo_felica_tag_run(10000u);
    }
#elif RF2040_DEMO_FELICA
    // M2c FeliCa reader demo (T2.x FeliCa): field on, (re)calibrate the reader-tap threshold
    // when due, Polling FFFF TSN 3, read block 0x82 of the first card, field off.
    for (;;) {
        if (tr == RF_TRANSPORT_NONE) {
            tr = rf_host_detect_poll();   // edges latch between polls
            if (tr != RF_TRANSPORT_NONE) {
                printf("host: %s (first traffic)\n", rf_transport_str(tr));
            }
        }
        rf_field_on();
        rf_led_set(RF_LED_NFC, true);
        sleep_ms(FELICA_FIELD_GUARD_MS);
        demo_felica_reader_once();
        rf_field_off();
        rf_led_set(RF_LED_NFC, false);
        sleep_ms(FELICA_PERIOD_MS);
    }
#elif RF2040_DEMO_TAG
    // M2a tag demo (T3.1): emulate an NTAG215 -- or, with RF2040_DEMO_TAG_MF1
    // (M2b), a MIFARE Classic 1K whose auth log is printed between sessions;
    // the carrier stays OFF (a tag never drives the field). One long session
    // per call; stats only between sessions, when changed. The 14A modes run
    // at RF_DAC_DEFAULT: re-applied (and settled) when the mode starts.
    rf_thresh_default();
    for (;;) {
        if (tr == RF_TRANSPORT_NONE) {
            tr = rf_host_detect_poll();   // edges latch between polls
            if (tr != RF_TRANSPORT_NONE) {
                printf("host: %s (first traffic)\n", rf_transport_str(tr));
            }
        }
        demo14a_tag_run(10000u);
    }
#else
    // Reader loop (1 Hz): 500 ms of unbroken carrier first — the M0 T1.1
    // scope / frequency-counter pattern, and far more than the >= 5 ms
    // ISO/IEC 14443-3 guard — then one M2a activation (WUPA, anticollision,
    // SELECT, NTAG GET_VERSION/READ 0 or MF1 auth/READ 0..3 (M2b), HLTA;
    // T2.1/T2.2), field off for 500 ms. Start at the default and let
    // demo14a_reader_once tune the tap before each activation.
    rf_thresh_default();
    for (;;) {
        if (tr == RF_TRANSPORT_NONE) {
            tr = rf_host_detect_poll();   // edges latch between polls
            if (tr != RF_TRANSPORT_NONE) {
                printf("host: %s (first traffic)\n", rf_transport_str(tr));
            }
        }
        rf_field_on();
        rf_led_set(RF_LED_NFC, true);
        sleep_ms(T1_CARRIER_MS);
        demo14a_reader_once();
        rf_field_off();
        rf_led_set(RF_LED_NFC, false);
        sleep_ms(REQA_PERIOD_MS);
    }
#endif
}
#endif /* RF2040_APP */

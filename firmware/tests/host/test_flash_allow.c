// SPDX-License-Identifier: MIT
/* Host test of the flash-lane start gate predicate (docs/m3-design.md §4.1 rule 6, §7.1
 * usb_msc_flash_allowed; src/app/rf_flash_allow.[ch]; M3-S2):
 *  - false before the USB stack init (no NULL state is ever "allowed");
 *  - no host: false until init + 2000 ms, then true;
 *  - mount: false until mount + 1000 ms (also when the gate was already open: a host that configures
 *    late gets its first reads first), then true; unmount: false until unmount + 2000 ms;
 *  - suspended or VBUS low: true at once; resume / VBUS high: back to the time rules;
 *  - every path is true within <= 2 s of the last event (never blocks forever, swept);
 *  - wrap-safe across the 32-bit ms counter;
 *  - review fix: fed through rf_fa_ms(time_us_64()) (the callers' expression) the gate never re-closes
 *    when the 32-bit us timer wraps (every 71.6 min); positive control: the pre-fix expression
 *    time_us_32() / 1000 does re-close it for 2 s after each wrap.
 * Pure: links src/app/rf_flash_allow.c (run.sh M3_PURE). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "rf_flash_allow.h"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 60) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

static void run_base(uint32_t t0)
{
    rf_fa_t f;
    memset(&f, 0, sizeof f);
    CHECK(!rf_fa_allowed(&f, t0), "not inited: false");
    rf_fa_init(&f, t0);
    CHECK(!rf_fa_allowed(&f, t0) && !rf_fa_allowed(&f, t0 + 1999u), "no host: false before 2 s");
    CHECK(rf_fa_allowed(&f, t0 + 2000u) && rf_fa_allowed(&f, t0 + 100000u), "no host: true from 2 s");

    /* a host that configures within 2 s */
    rf_fa_init(&f, t0);
    rf_fa_mount(&f, t0 + 500u);
    CHECK(!rf_fa_allowed(&f, t0 + 1499u), "mounted 999 ms: false");
    CHECK(rf_fa_allowed(&f, t0 + 1500u), "mounted 1000 ms: true");
    /* a host that configures late (after the no-host gate had opened) */
    rf_fa_init(&f, t0);
    CHECK(rf_fa_allowed(&f, t0 + 3000u), "open");
    rf_fa_mount(&f, t0 + 3000u);
    CHECK(!rf_fa_allowed(&f, t0 + 3999u) && rf_fa_allowed(&f, t0 + 4000u), "late mount: closed for 1 s");
    /* unmount */
    rf_fa_umount(&f, t0 + 5000u);
    CHECK(!rf_fa_allowed(&f, t0 + 6999u) && rf_fa_allowed(&f, t0 + 7000u), "unmounted: 2 s");
    /* re-mount after an unmount */
    rf_fa_mount(&f, t0 + 7500u);
    CHECK(!rf_fa_allowed(&f, t0 + 8499u) && rf_fa_allowed(&f, t0 + 8500u), "re-mount: 1 s");
    /* suspend / resume */
    rf_fa_mount(&f, t0 + 9000u);
    CHECK(!rf_fa_allowed(&f, t0 + 9001u), "just mounted");
    rf_fa_suspend(&f, true);
    CHECK(rf_fa_allowed(&f, t0 + 9001u), "suspended: true at once");
    rf_fa_suspend(&f, false);
    CHECK(!rf_fa_allowed(&f, t0 + 9002u) && rf_fa_allowed(&f, t0 + 10000u), "resumed: mount rule again");
    /* M3-S5 review fix: suspend, then a bus reset (no resume callback in TinyUSB 0.18), then a mount:
     * the mount clears the suspended flag, so the mount rule applies */
    rf_fa_suspend(&f, true);
    rf_fa_mount(&f, t0 + 12000u);
    CHECK(!f.suspended && !rf_fa_allowed(&f, t0 + 12050u) && rf_fa_allowed(&f, t0 + 13000u),
          "a mount after a suspend: closed for 1 s");
    /* VBUS */
    rf_fa_init(&f, t0);
    rf_fa_vbus(&f, true);
    CHECK(rf_fa_allowed(&f, t0), "VBUS low: true at once");
    rf_fa_vbus(&f, false);
    CHECK(!rf_fa_allowed(&f, t0 + 1u), "VBUS back: no-host rule");

    /* sweep: any event sequence is true within 2 s of the last event */
    uint32_t rng = 0x1234567u ^ t0;
    for (int n = 0; n < 20000; n++) {
        rf_fa_init(&f, t0);
        uint32_t t = t0;
        const int k = (int)(rng % 6u);
        for (int e = 0; e < k; e++) {
            rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
            t += rng % 3000u;
            switch (rng % 3u) {
            case 0: rf_fa_mount(&f, t); break;
            case 1: rf_fa_umount(&f, t); break;
            default: rf_fa_suspend(&f, (rng & 8u) != 0u); break;
            }
        }
        rf_fa_suspend(&f, false);
        rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
        CHECK(rf_fa_allowed(&f, t + RF_FA_NOHOST_MS), "true within 2 s of the last event (n %d)", n);
    }
}

/* every ms over three 32-bit us-timer wraps, the clock fed as `ms(us)`; returns the ms the gate was
 * closed after its first opening */
static uint64_t closed_ms_after_open(uint32_t (*ms)(uint64_t us))
{
    rf_fa_t f;
    memset(&f, 0, sizeof f);
    const uint64_t t_init = 1500000u;                 /* core1 init at 1.5 s */
    rf_fa_init(&f, ms(t_init));
    uint64_t closed = 0;
    bool opened = false;
    for (uint64_t us = t_init; us < t_init + 3u * (1ull << 32) + 10000000u; us += 1000u) {
        const bool a = rf_fa_allowed(&f, ms(us));
        if (a) opened = true;
        else if (opened) closed++;
    }
    return closed;
}
static uint32_t ms_fixed(uint64_t us) { return rf_fa_ms(us); }
static uint32_t ms_prefix(uint64_t us) { return (uint32_t)us / 1000u; }   /* time_us_32() / 1000 */

int main(void)
{
    const uint64_t c_fix = closed_ms_after_open(ms_fixed), c_old = closed_ms_after_open(ms_prefix);
    CHECK(c_fix == 0u, "rf_fa_ms(time_us_64()): never re-closes across 3 us wraps (%llu ms closed)",
          (unsigned long long)c_fix);
    CHECK(c_old >= 3u * 1999u, "positive control: time_us_32() / 1000 re-closes ~2 s per wrap (%llu ms)",
          (unsigned long long)c_old);
    CHECK(rf_fa_ms(0xFFFFFFFFull * 1000u + 999u) == 0xFFFFFFFFu && rf_fa_ms(0x100000000ull * 1000u) == 0u,
          "rf_fa_ms wraps at 2^32 ms");
    run_base(1000u);
    run_base(0xFFFFF800u);          /* wraps during the test */
    printf("test_flash_allow: %d checks, %d failures\n", g_checks, g_fail);
    return g_fail ? EXIT_FAILURE : EXIT_SUCCESS;
}

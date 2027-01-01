// SPDX-License-Identifier: MIT
/* /stats core1 side (rf_stats.h; docs/m3-design.md §15.17, M3-S7c): core1's groups, read at print time.
 * core1 thread, flash; calls only core1-owned getters (check_core1_calls: no RF API, no default-pool time
 * API). Keys are the struct field names in declaration order; the all-uint32 structs are size-checked
 * against their key lists. Groups:
 *   sys     up_ms (time_us_64 / 1000, mod 2^32), ratio (RF_SYS_PER_FC), board (rf_board_id_t), lock
 *           (rf_transport_t host_link locked, 0 none), wd_reboot (1: the last reset was the armed NFR-4
 *           watchdog biting, i.e. starvation), wd_any (1: the last reset came from the watchdog block at all:
 *           also /reboot, a UF2 drag-and-drop, picotool); both latched at boot by rf_stats_boot_latch
 *   core1   rf_core1_stats (the watchdog feeds / starve counts are here)
 *   i2c     rf_i2c_slave_stats
 *   regmap  rm_t.dropped (refused / truncated writes, lost transactions) and rm_t.lost (txq full)
 *   uart    rf_uart_host_stats
 *   hlink   host_link_stats (the three flags as 0 / 1)
 *   cdc     usb_cdc_stats
 *   msc     usb_msc_stats
 *   park    rf_flash_park_stats
 *   log     rf_log_dropped */
#include <stddef.h>
#include <string.h>

#include "rf_stats.h"
#include "rf_core1.h"
#include "rf_log.h"
#include "rf_ratio.h"
#include "rf_board.h"
#include "regmap.h"
#include "i2c_slave.h"
#include "uart_host.h"
#include "host_link.h"
#include "usb_app.h"
#include "rf_flash_park.h"
#include "pico/stdlib.h"

#if defined(RF_FIRMWARE)
#include "hardware/watchdog.h"
#define WD_ENABLE_CAUSED() watchdog_enable_caused_reboot()
#define WD_CAUSED() watchdog_caused_reboot()
#else
bool rf_stats_host_wd_enable_caused_reboot(void);   /* fwtest: the SDK calls on a watchdog register model */
bool rf_stats_host_wd_caused_reboot(void);
#define WD_ENABLE_CAUSED() rf_stats_host_wd_enable_caused_reboot()
#define WD_CAUSED() rf_stats_host_wd_caused_reboot()
#endif

/* The reset cause (review fix, D-S7c.7). watchdog_enable_caused_reboot() is reason != 0 && scratch[4] ==
 * the SDK's non-reboot magic; this boot's own watchdog_enable() writes that magic, so read at /stats time
 * it is 1 after ANY watchdog-block reset (/reboot, UF2, picotool). Latched here once, by core0 in main.c
 * before watchdog_enable() and before core1's launch (the launch orders the stores for core1's reads). */
static uint8_t s_wd_reboot, s_wd_any;
void rf_stats_boot_latch(void)
{
    s_wd_reboot = WD_ENABLE_CAUSED() ? 1u : 0u;
    s_wd_any = WD_CAUSED() ? 1u : 0u;
}

#define NKEYS(k) ((uint32_t)(sizeof(k) / sizeof((k)[0])))

static const char *const k_sys[] = { "up_ms", "ratio", "board", "lock", "wd_reboot", "wd_any" };
static const char *const k_core1[] = { "steps", "ticks", "feeds", "starve", "rsp", "log_bytes", "fat_holds", "waits",
                                       "deferred" };
static const char *const k_i2c[] = { "calls", "passes", "rx", "tx", "stops", "stop_commits", "stale_stops",
                                     "late_commits", "aborts", "overruns", "host_notes" };
static const char *const k_regmap[] = { "dropped", "lost" };
static const char *const k_uart[] = { "rx_bytes", "tx_bytes", "overruns", "err_oe", "err_be", "err_pe", "err_fe",
                                      "tx_refused", "tx_frames", "reloads", "baud", "tx_log_cut" };
static const char *const k_hlink[] = { "rx_bytes", "rx_dropped", "rx_errors", "overruns", "baud_switches",
                                       "log_bytes", "log_dropped", "log_cut", "i2c_notes", "uart_up", "usb_only",
                                       "i2c_off" };
static const char *const k_cdc[] = { "rx_bytes", "tx_bytes", "tx_dropped", "lines", "cmds", "errs", "disconnects",
                                     "log_bytes", "log_dropped" };
static const char *const k_msc[] = { "reads", "writes", "write_waits", "flush_posts", "flush_ok", "flush_err",
                                     "flush_drop", "idle_flushes", "syncs", "sync_fail", "ejects", "ua", "not_ready",
                                     "formats", "post_full", "fenced" };
static const char *const k_park[] = { "parks", "releases", "svc_calls", "discarded", "timeouts" };
static const char *const k_log[] = { "dropped" };

_Static_assert(sizeof(rf_core1_stats_t) == NKEYS(k_core1) * 4u, "core1 keys = rf_core1_stats_t");
_Static_assert(sizeof(rf_i2c_stats_t) == NKEYS(k_i2c) * 4u, "i2c keys = rf_i2c_stats_t");
_Static_assert(sizeof(rf_uart_host_stats_t) == NKEYS(k_uart) * 4u, "uart keys = rf_uart_host_stats_t");
_Static_assert(offsetof(host_link_stats_t, uart_up) == (NKEYS(k_hlink) - 3u) * 4u, "hlink: 9 counters, 3 flags");
_Static_assert(sizeof(usb_cdc_stats_t) == NKEYS(k_cdc) * 4u, "cdc keys = usb_cdc_stats_t");
_Static_assert(sizeof(usb_msc_stats_t) == NKEYS(k_msc) * 4u, "msc keys = usb_msc_stats_t");
_Static_assert(sizeof(rf_flash_park_stats_t) == NKEYS(k_park) * 4u, "park keys = rf_flash_park_stats_t");

enum { G_SYS, G_CORE1, G_I2C, G_REGMAP, G_UART, G_HLINK, G_CDC, G_MSC, G_PARK, G_LOG, G_N };
static const rf_stats_grp_t g_c1[G_N] = {
    [G_SYS] = { "sys", k_sys, NKEYS(k_sys) },
    [G_CORE1] = { "core1", k_core1, NKEYS(k_core1) },
    [G_I2C] = { "i2c", k_i2c, NKEYS(k_i2c) },
    [G_REGMAP] = { "regmap", k_regmap, NKEYS(k_regmap) },
    [G_UART] = { "uart", k_uart, NKEYS(k_uart) },
    [G_HLINK] = { "hlink", k_hlink, NKEYS(k_hlink) },
    [G_CDC] = { "cdc", k_cdc, NKEYS(k_cdc) },
    [G_MSC] = { "msc", k_msc, NKEYS(k_msc) },
    [G_PARK] = { "park", k_park, NKEYS(k_park) },
    [G_LOG] = { "log", k_log, NKEYS(k_log) },
};

bool rf_stats_c1_group(uint32_t i, rf_stats_vals_t *out)
{
    if (i >= (uint32_t)G_N) return false;
    out->g = &g_c1[i];
    uint32_t *v = out->v;
    switch (i) {
    case G_SYS:
        v[0] = (uint32_t)(time_us_64() / 1000u);
        v[1] = RF_SYS_PER_FC;
        v[2] = (uint32_t)rf_board.id;
        v[3] = (uint32_t)hl_transport(host_link_lock());
        v[4] = s_wd_reboot;
        v[5] = s_wd_any;
        break;
    case G_CORE1: memcpy(v, rf_core1_stats(), sizeof(rf_core1_stats_t)); break;
    case G_I2C: memcpy(v, rf_i2c_slave_stats(), sizeof(rf_i2c_stats_t)); break;
    case G_REGMAP: {
        const rm_t *m = rf_core1_rm();
        v[0] = m->dropped;
        v[1] = m->lost;
        break;
    }
    case G_UART: memcpy(v, rf_uart_host_stats(), sizeof(rf_uart_host_stats_t)); break;
    case G_HLINK: {
        const host_link_stats_t *h = host_link_stats();
        memcpy(v, h, offsetof(host_link_stats_t, uart_up));
        v[9] = h->uart_up;
        v[10] = h->usb_only;
        v[11] = h->i2c_off;
        break;
    }
    case G_CDC: memcpy(v, usb_cdc_stats(), sizeof(usb_cdc_stats_t)); break;
    case G_MSC: memcpy(v, usb_msc_stats(), sizeof(usb_msc_stats_t)); break;
    case G_PARK: memcpy(v, rf_flash_park_stats(), sizeof(rf_flash_park_stats_t)); break;
    default: v[0] = rf_log_dropped(); break;   /* G_LOG */
    }
    return true;
}

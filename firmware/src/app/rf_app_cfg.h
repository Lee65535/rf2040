// SPDX-License-Identifier: MIT
/* App image configuration (docs/m3-design.md §1.1 rf_app_cfg.h, §2, §3; M3-S1b): chunk lengths, stack
 * sizes, timeouts. Every value is #ifndef-overridable (-D on the command line or before the include).
 * Pure: no SDK header. */
#ifndef RF_APP_CFG_H
#define RF_APP_CFG_H

/* ---- core0 dispatcher (§2.2, §2.3, §3.3) ---- */
#ifndef RF_APP_TAG_CHUNK_US
#define RF_APP_TAG_CHUNK_US     200000u   /* one tag-session chunk (rf_pers_run) */
#endif
#ifndef RF_APP_SNIFF_CHUNK_US
#define RF_APP_SNIFF_CHUNK_US   100000u   /* one sniff-session chunk (M3-S6) */
#endif
#ifndef RF_APP_DEFER_MAX
#define RF_APP_DEFER_MAX        32u       /* requests held behind a same-source continuation (>= RSP depth) */
#endif

/* ---- reader (§3.8) ---- */
#ifndef RF_APP_FIELD_GUARD_US
#define RF_APP_FIELD_GUARD_US   5000u     /* field on -> first command (rf_reader_field) */
#endif

/* ---- core1 (§1.2, §3.4) ---- */
#ifndef RF_APP_CORE1_STACK_BYTES
#define RF_APP_CORE1_STACK_BYTES 8192u    /* multicore_launch_core1_with_stack */
#endif
#ifndef RF_APP_TICK_US
#define RF_APP_TICK_US          1000u     /* core1 repeating tick (raw hardware alarm, TIMER_IRQ_2) */
#endif
#ifndef RF_APP_CORE1_ALARM_NUM
#define RF_APP_CORE1_ALARM_NUM  2u        /* core1 tick hardware alarm (TIMER_IRQ_2, §1.2) */
#endif
#ifndef RF_APP_CORE1_TICK_PRIO
#define RF_APP_CORE1_TICK_PRIO  0xC0u     /* core1 tick IRQ priority (§1.2 IRQ table; S1 review fix) */
#endif
#ifndef RF_APP_USB_IRQ_PRIO
#define RF_APP_USB_IRQ_PRIO     0x80u     /* USBCTRL_IRQ on core1 (§1.2 IRQ table; M3-S5 usb_app_init) */
#endif
#ifndef RF_APP_LOG_DRAIN_MAX
#define RF_APP_LOG_DRAIN_MAX    64u       /* log bytes moved to the sink per core1 iteration (§6.6) */
#endif

/* ---- watchdog (NFR-4, §3.4) ---- */
#ifndef RF_APP_WDT_MS
#define RF_APP_WDT_MS           3000u     /* hardware watchdog period, enabled by core0 at boot */
#endif
#ifndef RF_APP_WDT_LIVE_MS
#define RF_APP_WDT_LIVE_MS      1500u     /* core0 liveness window (idle or beating) */
#endif
/* final-review finding 6 (§15.20): core0 paces the flash ops of one dispatcher op. core1 is parked (IRQs
 * masked) during every op and its thread may not reach its tick service in the short gaps between back to
 * back ops, so before each op whose start finds core1's last watchdog feed RF_APP_WDT_PACE_MS old or older,
 * core0 waits (polling every RF_APP_WDT_PACE_POLL_US, at most RF_APP_WDT_PACE_WAIT_MS) for the next feed.
 * Feed gap bound inside flash work: PACE_MS + one op (448 ms datasheet max) + WAIT_MS < RF_APP_WDT_MS */
#ifndef RF_APP_WDT_PACE_MS
#define RF_APP_WDT_PACE_MS      1000u
#endif
#ifndef RF_APP_WDT_PACE_WAIT_MS
#define RF_APP_WDT_PACE_WAIT_MS 20u
#endif
#ifndef RF_APP_WDT_PACE_POLL_US
#define RF_APP_WDT_PACE_POLL_US 50u
#endif

/* ---- flash (§2.2, §4.1; used by M3-S2) ---- */
#ifndef RF_APP_FLASH_PARK
#define RF_APP_FLASH_PARK       1         /* 1 cooperative park (O-16), 0 SDK multicore_lockout (the
                                             app build sets it from CMake RF2040_APP_FLASH_PARK) */
#endif
#ifndef RF_APP_FLASH_LOCK_TIMEOUT_MS
#define RF_APP_FLASH_LOCK_TIMEOUT_MS 50u
#endif

/* ---- logging (§3.9) ---- */
#ifndef RF_LOG_RING_BYTES
#define RF_LOG_RING_BYTES       1024u     /* per core; power of 2 */
#endif

#endif /* RF_APP_CFG_H */

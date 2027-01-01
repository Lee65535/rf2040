// SPDX-License-Identifier: MIT
/* Logging (docs/m3-design.md §3.9; M3-S1b): one text ring per core (RF_LOG_RING_BYTES, 1 KB each) plus
 * a small ring of 4-byte ISR notes, drained by core1.
 *
 *  - rf_log_write (thread context, either core: the printf path through the stdio driver that
 *    rf_log_init installs): the calling core's ring. A write is all or nothing: a message that does not
 *    fit is dropped whole and counted (rf_log_dropped), so lines never tear. core0's ring is SPSC (core0
 *    writes, core1 drains); core1's ring has several producers on core1 (thread, and whatever an ISR
 *    turns into text later), so its write runs with core1's IRQs saved / disabled (≤ 2 µs for 64 B).
 *  - rf_log_isr_note (ISR-safe, RF_RAMFUNC, no formatting): a 4-byte binary note {code, arg} in the note
 *    ring; rf_log_service (core1 thread, flash) turns pending notes into text lines "!n CC AAAA\n" in
 *    core1's text ring. No printf from an ISR, ever (§3.9; check_core1_calls.py).
 *  - rf_log_drain (core1, RF_RAMFUNC, no libc): copies up to max bytes, core0's ring first, then core1's;
 *    every consumer is on core1 and drains with IRQs saved, so the thread's drain (to the UART sink) and
 *    the I2C ISR's LogPort reads (rf_log_port_byte, RM_LOGPORT_BYTE of regmap.c, 0x2080) never consume
 *    the same bytes twice.
 *
 * Pure except the stdio driver (rf_log_init, firmware only). Host builds: the core number is
 * rf_log_host_core (tests set it). */
#ifndef RF_LOG_H
#define RF_LOG_H

#include <stdbool.h>
#include <stdint.h>

#include "rf_types.h"     /* RF_RAMFUNC */

void     rf_log_init(void);                    /* before core1 launch; installs the stdio driver */
int      rf_log_write(const char *s, int n);   /* returns n (written) or 0 (dropped whole) */
void     RF_RAMFUNC(rf_log_isr_note)(uint8_t code, uint16_t arg);
uint32_t RF_RAMFUNC(rf_log_drain)(uint8_t *dst, uint32_t max);
uint8_t  RF_RAMFUNC(rf_log_port_byte)(void);  /* one drained byte, 0 when empty (I2C LogPort 0x2080) */
uint32_t rf_log_dropped(void);                 /* messages dropped (both rings + notes) */
uint32_t rf_log_pending(void);                 /* text bytes waiting (both rings) */
void     rf_log_service(void);                 /* core1 thread: notes -> text */

#if !defined(RF_FIRMWARE)
extern unsigned rf_log_host_core;              /* host: the "core" rf_log_write runs on (0 / 1) */
void rf_log_reset(void);                       /* host tests */
#endif

#endif /* RF_LOG_H */

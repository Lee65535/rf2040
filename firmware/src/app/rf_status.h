// SPDX-License-Identifier: MIT
/* Status slot instance and accessors (docs/m3-design.md §3.2; M3-S1b). The slot layout and the pure
 * rules (rf_status_busy_derive, rf_status_nfc_read, rf_status_i2c_quiet) are in rf_mailbox.h.
 *
 * One instance (rf_status_slot, .bss), guarded by one claimed hardware spin lock on the firmware
 * (spin_lock_claim_unused at rf_status_init; spin_lock_blocking saves and disables the IRQs of the
 * calling core, then spins on the SIO lock). Every accessor is one critical section of a few loads and
 * stores plus the BUSY pin write (SIO gpio_set / gpio_clr), so the pin and bit 0x8000 change together
 * (§3.2 invariant). rf_status_get and rf_status_busy_early are RF_RAMFUNC (I2C ISR, check_ramfunc
 * roots); the others are flash (core0 outside timed regions, core1 thread).
 *
 * Host builds (no RF_FIRMWARE: tests/host M3 tests and fwtests): the lock is a C11 atomic_flag spin
 * (pthread-safe, so the fwtest_dispatch two-thread run is meaningful), the BUSY pin is the variable
 * rf_status_host_pin and rf_status_busy_early calls are counted in rf_status_host_early_calls.
 *
 * Writers per field (§3.2): core1 i2c_posted / busy_early / msc_dirty (and ep_write with the post; core0
 * clears an ep_write of 1 at the SLOT/FILE_PROGRAM's rf_status_done_ep);
 * core0 seq_done / nfc_status / rx_len / rx_last_bits / c0_state / pers / busy_hold / c0_idle /
 * heartbeat0 / sniff_bytes; activity both (adds). */
#ifndef RF_STATUS_H
#define RF_STATUS_H

#include <stdbool.h>
#include <stdint.h>

#include "rf_types.h"     /* RF_RAMFUNC */
#include "rf_mailbox.h"   /* rf_status_slot_t, rf_src_t */

extern rf_status_slot_t rf_status_slot;   /* read it through rf_status_get (tests may peek) */

/* core0, before core1 launch: claim the spin lock, zero the slot, BUSY pin = output low (pin < 0:
 * no pin, e.g. host). Re-callable on the host (tests): keeps the lock, zeroes the slot. */
void rf_status_init(int busy_pin);

/* ---- §3.2 ---- */
void RF_RAMFUNC(rf_status_get)(rf_status_slot_t *out);        /* either core; BUSY folded into nfc_status */
bool rf_status_busy_post(uint16_t seq, uint8_t ep_write);     /* core1, BEFORE the push (always true) */
void rf_status_busy_undo(uint16_t seq);                       /* core1: i2c_posted = seq - 1 */
void RF_RAMFUNC(rf_status_busy_early)(bool on);               /* core1 ISR (§5.10) */
void rf_status_done(rf_src_t src, uint16_t seq, bool publish, uint16_t nfc_status, uint16_t rx_len,
                    uint8_t rx_last_bits);                    /* core0: seq_done[src] = seq; publish (I2C) */
/* the same, and ep_done (core0: the request was an I2C SLOT_PROGRAM / FILE_PROGRAM): ep_write 1 -> 0 in the
 * same critical section, so EpWrite reads 0 as soon as BUSY drops (§5.8 step 4/5; S1 review fix) */
void rf_status_done_ep(rf_src_t src, uint16_t seq, bool publish, uint16_t nfc_status, uint16_t rx_len,
                       uint8_t rx_last_bits, bool ep_done);
void rf_status_clear(void);                                   /* host NFCStatus write: 0; BUSY unaffected */
void rf_status_hold(bool on);                                 /* core0: sniff session BUSY hold */
void rf_status_beat(void);                                    /* core0: heartbeat0++ */
void rf_status_idle(bool idle);                               /* core0: c0_idle around its __wfe */

/* ---- S1 additions ---- */
/* The regmap backend's status_local (§3.2 local completion, only called when nothing I2C is
 * outstanding): publish NFCStatus / RxLen without touching the sequence numbers. */
void rf_status_publish(uint16_t nfc_status, uint16_t rx_len);
void rf_status_c0(uint8_t c0_state, uint8_t pers);            /* core0: rf_c0_state_t + rf_pers_kind_t */
void rf_status_sniff_bytes(uint16_t n);                       /* core0 */
void rf_status_msc_dirty(bool dirty);                         /* core1 (S5) */
void rf_status_activity(uint32_t add);                        /* either core: LED event counter */

#if !defined(RF_FIRMWARE)
extern int rf_status_host_pin;                 /* the BUSY pin model (host) */
extern unsigned rf_status_host_early_calls;    /* rf_status_busy_early calls (host) */
#endif

#endif /* RF_STATUS_H */

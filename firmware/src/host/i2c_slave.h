// SPDX-License-Identifier: MIT
/* I2C slave driver of the S10 register map (docs/m3-design.md §5.1, §5.10; §1.2, §1.7, §4.1 rule 3;
 * M3-S3). core1. The DW_apb_i2c block of rf_board.i2c_index (I2C1 on both boards) on the board's pins
 * (rf_board.i2c_sda / i2c_scl: Pico GP10 / GP27, Zero GP6 / GP15 since Rev B6 -- never hard-coded), 7-bit
 * address 0x48 (X_I2C.h:7), fast-mode timing from clk_sys (the block runs on clk_sys, so it is set up after
 * the clock switch: core1 runs after it). It feeds the byte events of the bus into the regmap's ISR half
 * (rm_isr_*, src/host/regmap.h); it decodes nothing itself.
 *
 * Setup (rf_i2c_slave_init, core1 thread, once; after host_link's pin detection, §2.5):
 *   i2c_init(400 kHz: SDA hold 300 ns, IC_FS_SPKLEN = lcnt / 16 = 31 clk = 91 ns at 339 MHz, 12 clk =
 *   88 ns at 135.6 MHz, §2.2 / bench B5; rf_i2c_timing below is the same arithmetic, host-tested), slave
 *   mode at 0x48, IC_CON.RX_FIFO_FULL_HLD_CTRL = 1 (a full RX FIFO stretches SCL instead of dropping a
 *   byte: nothing is lost however late the ISR runs), IC_CON.STOP_DET_IFADDRESSED = 0 (STOP_DET for
 *   every STOP on the bus, ours or another device's: a write of ours ended by a repeated START to another
 *   address is committed at the transfer's STOP; review fix, §15.10), general call not acknowledged (a
 *   general-call write would otherwise land in the register file), IC_RX_TL = 0 (RX_FULL at every byte), interrupt mask RX_FULL | RD_REQ |
 *   START_DET | RESTART_DET | STOP_DET | TX_ABRT | RX_OVER; pins: funcsel I2C + internal pull-ups (as S11
 *   X_I2C.c:170-171); the park service (rf_flash_park_set_service(rf_i2c_slave_service), before the
 *   IRQ is enabled, §4.1 rule 3); handler rf_i2c_slave_isr (SRAM) on I2Cn_IRQ in core1's NVIC at priority
 *   RF_I2C_IRQ_PRIO 0x40 (§1.2: above USB 0x80 and the tick 0xC0; equal to the park's SIO IRQ, so the park
 *   never re-enters an I2C ISR in progress).
 *
 * ISR body (rf_i2c_slave_service, also called by the flash park loop while core0 writes flash), one pass
 * per pending event set, at most RF_I2C_SVC_PASSES passes per call, in the §5.10 order:
 *   1. drain the RX FIFO first (IC_RXFLR): every word -> rm_isr_write_byte(b, FIRST_DATA_BYTE). The
 *      FIRST_DATA_BYTE of a new write commits a write still open (implicit STOP), so writes queued while
 *      the ISR could not run (a 448 ms park with RF_APP_FLASH_PARK = 0, a long critical section) are all
 *      committed, in bus order, although STOP_DET is one sticky bit;
 *   2. START_DET / RESTART_DET -> rm_isr_start / rm_isr_restart (read index 0, G-7), cleared;
 *   3. TX_ABRT / RX_OVER -> cleared, counted and noted (rf_log_isr_note, RF_I2C_NOTE_*). TX_ABRT is cleared BEFORE the RD_REQ answer (§5.10
 *      lists it after): while TX_ABRT is set the block keeps its TX FIFO flushed and ignores IC_DATA_CMD
 *      writes (datasheet, IC_RAW_INTR_STAT.TX_ABRT / IC_CLR_TX_ABRT), so an answer written first would be
 *      lost and the master stretched with RD_REQ already cleared (a hung bus). The driver never preloads
 *      TX, so a slave flush abort is not expected; RX_OVER cannot happen with the hold;
 *   4. RD_REQ -> rm_isr_read_byte (which commits a pending write first) -> IC_DATA_CMD, then cleared
 *      (SCL is stretched until the byte is written);
 *   5. STOP_DET -> cleared; the open write is committed (rm_isr_stop) only if the transaction really
 *      ended: the slave FSM is idle (IC_STATUS.SLV_ACTIVITY = 0, polled up to RF_I2C_IDLE_SPIN times for
 *      the FSM to settle after the STOP) and the FIFO is drained again. A STOP_DET that belongs to a
 *      write already committed implicitly in step 1 while the next write is still on the bus finds the
 *      FSM active and commits nothing (§15.3 / §15.6 driver note: "a sticky STOP_DET after an implicit
 *      commit must not commit the next transaction early"); that write is committed by its own STOP, by
 *      the next FIRST_DATA_BYTE or by an RD_REQ. The I2C bus free time (t_BUF >= 1.3 us at 400 kHz,
 *      0.5 us at 1 MHz) bounds the spin: an FSM still active after it belongs to a new transaction.
 *      The FSM may also be active for ANOTHER device's transaction that started right after our STOP
 *      (a shared bus, bench B5), or settle later than the spin; then no event of ours follows. Such a
 *      STOP is therefore remembered (s_stop_pend) and the write is committed as soon as the FSM is idle
 *      with the RX FIFO empty -- an open write of ours keeps the FSM active until its own STOP, so an
 *      idle FSM proves the write ended. Checked at the end of every service call (ISR, park pass) and by
 *      the core1 thread every iteration (rf_i2c_slave_poll, rf_hook_i2c_poll: >= once per 1 ms tick),
 *      so a trigger whose STOP coincided with foreign bus traffic is late by <= 1 ms after that traffic,
 *      never lost (§15.10). With IC_CON.STOP_DET_IFADDRESSED = 0 another device's STOP raises STOP_DET
 *      too and takes the same rule: it ends a write of ours that the master left with a repeated START
 *      to another address (W@0x48 .. Sr @other .. P: no START, FIRST_DATA_BYTE or RD_REQ of ours follows,
 *      so before this review fix the write stayed open with early BUSY up until the host next addressed
 *      0x48); outside a write it only sets the phase idle (the read pointer is kept).
 *   6. (S3 + S4 merge, §15.12) end of every service call: if it committed a trigger transaction (a txq
 *      entry other than a plain NFCStatus write), host_link_i2c_note() once (SRAM, a volatile flag):
 *      the FR-HOST-1 proof that locks an auto-transport board to I2C (§6.5, §15.11 D-S4.3). The PN532
 *      tunnel's commits (core1 thread, IRQs masked) never fall inside a service call, so they are never
 *      taken for I2C traffic.
 *   No libc, no switch (Thumb-1 case tables call a flash helper), no const table, no flash pointer: the
 *   function and everything it reaches are strict check_ramfunc roots (build.sh, --no-flash-data) and
 *   core1 ISR roots (check_core1_calls: in SRAM, no printf). BUSY rises in rm_isr_write_byte at the first
 *   data byte of a trigger write (rf_status_busy_early, §5.10), before the master's STOP.
 *
 * Host builds (no RF_FIRMWARE): the registers are reached through the register model of
 * tests/host/mock/hardware/i2c.h (mock_i2c_rd / mock_i2c_wr, read side effects modelled), the pin, IRQ and
 * SDK setup calls through its mock_i2c_* setup hooks. */
#ifndef I2C_SLAVE_H
#define I2C_SLAVE_H

#include <stdbool.h>
#include <stdint.h>

#include "rf_types.h"   /* RF_RAMFUNC */
#include "regmap.h"     /* rm_t */

#define RF_I2C_ADDR        0x48u      /* X_I2C.h:7 */
#define RF_I2C_BAUD        400000u    /* fast mode slave timing; serves 100 kHz masters too (G-30) */
#ifndef RF_I2C_IRQ_PRIO
#define RF_I2C_IRQ_PRIO    0x40u      /* §1.2 */
#endif
#define RF_I2C_SVC_PASSES  4u         /* event passes per ISR / park-service call */
#define RF_I2C_IDLE_SPIN   64u        /* IC_STATUS polls for the FSM to go idle after a STOP_DET */
/* rf_log_isr_note codes (rf_log.h; printed by core1's thread as "!n CC AAAA") */
#define RF_I2C_NOTE_TX_ABRT 0x21u     /* arg = IC_TX_ABRT_SOURCE[15:0] */
#define RF_I2C_NOTE_RX_OVER 0x22u     /* arg = overrun count (cannot happen with the hold) */

/* core1 thread, once, after the clock switch and the host pin detection: the driver over m (the
 * regmap instance, rf_core1_rm()). False: the board has no I2C (never on the supported boards). */
bool rf_i2c_slave_init(rm_t *m);
/* core1 thread: IRQ off, IC_ENABLE = 0, park service removed, an open write abandoned (regmap phase 0, so
 * the thread releases its early BUSY; S3 + S4 merge, §15.12), pins back to SIO inputs with pull-ups
 * (host lock lost to another transport, M3-S4 host_link). */
void rf_i2c_slave_disable(void);
/* I2Cn_IRQ handler (SRAM, core1). */
void RF_RAMFUNC(rf_i2c_slave_isr)(void);
/* The ISR body; also the flash park loop's service (SRAM). A no-op before init / after disable. */
void RF_RAMFUNC(rf_i2c_slave_service)(void);
/* core1 thread, every iteration (rf_hook_i2c_poll): a deferred STOP commit (step 5), run as the service
 * with core1's IRQs saved / disabled. Returns at once when none is pending. */
void rf_i2c_slave_poll(void);

/* Fast-mode timing as hardware_i2c's i2c_set_baudrate computes it from clk_sys (pure; host-tested):
 * period = round(clk / baud), lcnt = period * 3 / 5, hcnt = period - lcnt, spklen = lcnt < 16 ? 1 :
 * lcnt / 16, SDA hold = clk * 3 / 10^7 + 1 (300 ns). spike_ns = spklen in ns (rounded down). */
typedef struct { uint32_t period, lcnt, hcnt, spklen, sda_hold, spike_ns; } rf_i2c_timing_t;
void rf_i2c_timing(uint32_t clk_hz, uint32_t baud, rf_i2c_timing_t *t);

typedef struct {
    uint32_t calls;        /* service calls (ISR + park) */
    uint32_t passes;       /* event passes that found work */
    uint32_t rx;           /* bytes drained from the RX FIFO */
    uint32_t tx;           /* bytes answered to RD_REQ */
    uint32_t stops;        /* STOP_DET seen */
    uint32_t stop_commits; /* writes committed at a STOP (FSM idle) */
    uint32_t stale_stops;  /* STOP_DET with the FSM still active (a new transaction on the bus) */
    uint32_t late_commits; /* writes committed by the deferred STOP check (FSM idle later) */
    uint32_t aborts;       /* TX_ABRT */
    uint32_t overruns;     /* RX_OVER (impossible with the hold; counted) */
    uint32_t host_notes;   /* service calls that committed a trigger and called host_link_i2c_note (FR-HOST-1
                              I2C lock signal, §15.11 D-S4.3; S3 + S4 merge, §15.12) */
} rf_i2c_stats_t;
const rf_i2c_stats_t *rf_i2c_slave_stats(void);

#endif /* I2C_SLAVE_H */

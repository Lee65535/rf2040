// SPDX-License-Identifier: MIT
/* Cooperative flash park (docs/m3-design.md §4.1 rule 3, L1, O-16 ruling §0.5; M3-S2).
 *
 * RF_APP_FLASH_PARK = 1 (default, rf_app_cfg.h): rf2040 overrides the SDK's weak
 * get_flash_safety_helper() (pico_flash/flash.c), so every flash_safe_execute() on core0 runs:
 *   enter (core0, flash code, before any flash access):
 *     drain core0's RX FIFO (a stale ack of a timed-out park), gen = s_req_gen + 1, push RF_PARK_REQ into
 *     the SIO FIFO (SIO_IRQ_PROC1 on core1) + __sev, wait for RF_PARK_ACK ^ gen from core1 within the
 *     timeout (RF_APP_FLASH_LOCK_TIMEOUT_MS). On timeout: s_rel_gen = gen (a late park returns at once),
 *     PICO_ERROR_TIMEOUT (rf_flash.c retries, then RF_FL_LOCKOUT). Then core0 masks its own IRQs.
 *   exit (core0, after the callback, XIP is back): restore core0's IRQs, s_rel_gen = gen, __sev.
 *   core1, rf_flash_park_isr (SIO_IRQ_PROC1, SRAM): for every FIFO word RF_PARK_REQ whose generation is
 *     not already released: mask IRQs (PRIMASK), ack RF_PARK_ACK ^ gen, then rf_flash_park_loop until
 *     s_rel_gen == gen; restore. Other FIFO words are discarded (the FIFO is reserved for this
 *     handshake, L1); the sticky FIFO error flags are cleared.
 *   rf_flash_park_loop (SRAM), each pass: the registered service (S3 plugs the I2C slave ISR body
 *     rf_i2c_slave_isr in with rf_flash_park_set_service, so register reads / writes, window / data
 *     port transfers and BUSY keep working; triggers only enter the regmap's committed-transaction ring,
 *     decoded by the thread after the release), then the release flag. Nothing else: no UART, CDC, USB,
 *     LEDs (flash code). Until S3 registers a service the loop serves nothing (structure unchanged).
 *   Priority: SIO_IRQ_PROC1 at RF_APP_FLASH_PARK_PRIO (0x40) = the I2C slave IRQ's priority (§1.2), so
 *     the park preempts USB (0x80), the tick (0xC0) and the thread, but never an I2C ISR in progress:
 *     the loop calls the I2C ISR body itself, which must not be re-entered.
 *   check_ramfunc host roots (build.sh, no --flash-ok, --no-flash-data): rf_flash_park_isr,
 *     rf_flash_park_loop (and rf_flash_op_cb with the one SDK hard_assert boundary, §15.9 D-S2.1);
 *     check_core1_calls ISR root rf_flash_park_isr (must lie in SRAM).
 *
 * RF_APP_FLASH_PARK = 0 (fallback): no override; rf_flash_park_init = flash_safe_execute_core_init()
 * (the SDK multicore_lockout victim on core1); I2C is not served during a flash op (stretch <= 448 ms,
 * G-50). Selected by the CMake cache option RF2040_APP_FLASH_PARK=0 (build.sh variant "applock", built
 * and gated by `./build.sh all`: its strict root and core1 ISR root is the SDK's
 * multicore_lockout_handler; M3-S2 review fix, the fallback was hard-coded off and could not pass the
 * gates).
 *
 * Start gate (§4.1 rule 6): rf_flash_core1_ready() is true once rf_flash_park_init ran on core1 (either
 * mode); rf_flash.c refuses every write before that (RF_FL_NOT_READY). */
#ifndef RF_FLASH_PARK_H
#define RF_FLASH_PARK_H

#include <stdbool.h>
#include <stdint.h>

#define RF_PARK_REQ 0x52465031u     /* "RFP1": core0 -> core1 park request */
#define RF_PARK_ACK 0x4B524150u     /* core1 -> core0: RF_PARK_ACK ^ generation */
#ifndef RF_APP_FLASH_PARK_PRIO
#define RF_APP_FLASH_PARK_PRIO 0x40u   /* = the I2C slave IRQ (§1.2) */
#endif

void rf_flash_park_init(void);                    /* core1, once, before any flash-lane request */
bool rf_flash_core1_ready(void);
void rf_flash_park_set_service(void (*svc)(void)); /* core1 thread (S3 i2c init): the SRAM body served in
                                                     the park loop (NULL = none); set before the I2C IRQ is
                                                     enabled */
void rf_flash_park_isr(void);                     /* SIO_IRQ_PROC1 handler (SRAM) */
void rf_flash_park_loop(uint32_t gen);            /* SRAM; called by the ISR only */

typedef struct {
    uint32_t parks;        /* parks entered (core1) */
    uint32_t releases;     /* parks left (core1) */
    uint32_t svc_calls;    /* service calls inside the loop */
    uint32_t discarded;    /* FIFO words that were not a live request */
    uint32_t timeouts;     /* core0 enter timeouts */
} rf_flash_park_stats_t;
const rf_flash_park_stats_t *rf_flash_park_stats(void);
bool rf_flash_park_parked(void);                  /* core1 is in the loop now (tests, diagnostics) */

#if !defined(RF_FIRMWARE)
/* Host model hooks (defined by fwtest_flash_park): the SIO FIFO as seen by the calling core, the core's
 * PRIMASK, __sev and the clock. */
bool     rf_park_host_fifo_valid(void);
uint32_t rf_park_host_fifo_read(void);
bool     rf_park_host_fifo_ready(void);
void     rf_park_host_fifo_write(uint32_t w);
void     rf_park_host_fifo_clear_err(void);
uint32_t rf_park_host_irq_save(void);
void     rf_park_host_irq_restore(uint32_t s);
void     rf_park_host_sev(void);
void     rf_park_host_irq_install(void (*isr)(void));   /* irq_set_exclusive_handler + enable on core1 */
#endif

#endif /* RF_FLASH_PARK_H */

// SPDX-License-Identifier: MIT
/* Cooperative flash park (docs/m3-design.md §4.1 rule 3; M3-S2). See rf_flash_park.h. core1: init
 * (flash), the ISR and the loop (SRAM); core0: the safety helper's enter / exit (flash, before / after
 * the op). Also the S1 hook rf_hook_core1_park_init (rf_app_hooks.h). */
#include "rf_flash_park.h"

#include "rf_app_cfg.h"      /* RF_APP_FLASH_PARK */
#include "rf_app_hooks.h"
#include "rf_flash.h"        /* RF_FLASH_RAMFUNC */
#include "pico/flash.h"
#include "pico/stdlib.h"     /* time_us_32 */

#if RF_APP_FLASH_PARK
#if defined(RF_FIRMWARE)
#include "hardware/irq.h"
#include "hardware/sync.h"
#include "hardware/structs/sio.h"
#define FIFO_VALID()      ((sio_hw->fifo_st & SIO_FIFO_ST_VLD_BITS) != 0u)
#define FIFO_READ()       (sio_hw->fifo_rd)
#define FIFO_READY()      ((sio_hw->fifo_st & SIO_FIFO_ST_RDY_BITS) != 0u)
#define FIFO_WRITE(w)     (sio_hw->fifo_wr = (w))
#define FIFO_CLEAR_ERR()  (sio_hw->fifo_st = 0xFFu)   /* write clears the sticky WOF / ROE flags */
#define IRQ_SAVE()        save_and_disable_interrupts()
#define IRQ_RESTORE(s)    restore_interrupts(s)
#define SEV()             __sev()
#define DMB()             __dmb()
#else
#define FIFO_VALID()      rf_park_host_fifo_valid()
#define FIFO_READ()       rf_park_host_fifo_read()
#define FIFO_READY()      rf_park_host_fifo_ready()
#define FIFO_WRITE(w)     rf_park_host_fifo_write(w)
#define FIFO_CLEAR_ERR()  rf_park_host_fifo_clear_err()
#define IRQ_SAVE()        rf_park_host_irq_save()
#define IRQ_RESTORE(s)    rf_park_host_irq_restore(s)
#define SEV()             rf_park_host_sev()
#define DMB()             __atomic_thread_fence(__ATOMIC_SEQ_CST)
#endif
#endif /* RF_APP_FLASH_PARK */

static volatile uint32_t s_ready;
static volatile uint32_t s_req_gen;    /* core0-written: the generation of the current request */
static volatile uint32_t s_rel_gen;    /* core0-written: the last released (or cancelled) generation */
static volatile uint32_t s_parked;     /* core1-written */
static void (*volatile s_svc)(void);
static volatile rf_flash_park_stats_t S;

const rf_flash_park_stats_t *rf_flash_park_stats(void) { return (const rf_flash_park_stats_t *)&S; }
bool rf_flash_core1_ready(void) { return s_ready != 0u; }
bool rf_flash_park_parked(void) { return s_parked != 0u; }

void rf_flash_park_set_service(void (*svc)(void))
{
    s_svc = svc;
}

#if RF_APP_FLASH_PARK
/* ---------------------------------------------------------------- core1 (SRAM) */
void RF_FLASH_RAMFUNC(rf_flash_park_loop)(uint32_t gen)
{
    for (;;) {
        DMB();
        if (s_rel_gen == gen) break;
        void (*svc)(void) = s_svc;
        if (svc != (void (*)(void))0) {
            svc();
            S.svc_calls++;
        }
    }
}

void RF_FLASH_RAMFUNC(rf_flash_park_isr)(void)
{
    while (FIFO_VALID()) {
        const uint32_t w = FIFO_READ();
        DMB();
        const uint32_t g = s_req_gen;
        if (w != RF_PARK_REQ || s_rel_gen == g || !FIFO_READY()) {
            S.discarded++;          /* not ours, already released / cancelled, or no room for the ack */
            continue;
        }
        const uint32_t irq = IRQ_SAVE();
        S.parks++;
        s_parked = 1u;
        FIFO_WRITE(RF_PARK_ACK ^ g);
        SEV();
        rf_flash_park_loop(g);
        s_parked = 0u;
        S.releases++;
        IRQ_RESTORE(irq);
    }
    FIFO_CLEAR_ERR();
}

/* ---------------------------------------------------------------- core0 (flash) */
static uint32_t s_irq0;

static int park_enter(uint32_t timeout_ms)
{
    if (s_ready == 0u) return PICO_ERROR_NOT_PERMITTED;
    while (FIFO_VALID()) (void)FIFO_READ();     /* stale acks of a timed-out park */
    uint32_t g = s_req_gen + 1u;
    if (g == s_rel_gen) g++;                      /* never request an already-released generation */
    s_req_gen = g;
    DMB();
    const uint32_t t0 = time_us_32(), lim = timeout_ms * 1000u;
    while (!FIFO_READY()) {
        if ((uint32_t)(time_us_32() - t0) >= lim) goto timeout;
    }
    FIFO_WRITE(RF_PARK_REQ);
    SEV();
    for (;;) {
        if (FIFO_VALID()) {
            if (FIFO_READ() == (RF_PARK_ACK ^ g)) break;
            continue;
        }
        if ((uint32_t)(time_us_32() - t0) >= lim) goto timeout;
    }
    s_irq0 = IRQ_SAVE();
    return PICO_OK;
timeout:
    s_rel_gen = g;                                /* a late park returns at once */
    DMB();
    SEV();
    S.timeouts++;
    return PICO_ERROR_TIMEOUT;
}

static int park_exit(uint32_t timeout_ms)
{
    (void)timeout_ms;
    IRQ_RESTORE(s_irq0);
    s_rel_gen = s_req_gen;
    DMB();
    SEV();
    return PICO_OK;
}

static bool park_core_init(bool init)
{
    if (init) rf_flash_park_init();
    return init;
}

static flash_safety_helper_t s_helper = {
    .core_init_deinit = park_core_init,
    .enter_safe_zone_timeout_ms = park_enter,
    .exit_safe_zone_timeout_ms = park_exit,
};

/* Override of the SDK's weak symbol (pico_flash/flash.c): every flash_safe_execute uses the park. */
flash_safety_helper_t *get_flash_safety_helper(void)
{
    return &s_helper;
}

void rf_flash_park_init(void)
{
    while (FIFO_VALID()) (void)FIFO_READ();
    FIFO_CLEAR_ERR();
#if defined(RF_FIRMWARE)
    irq_set_exclusive_handler(SIO_IRQ_PROC1, rf_flash_park_isr);
    irq_set_priority(SIO_IRQ_PROC1, RF_APP_FLASH_PARK_PRIO);
    irq_set_enabled(SIO_IRQ_PROC1, true);
#else
    rf_park_host_irq_install(rf_flash_park_isr);
#endif
    DMB();
    s_ready = 1u;
}
#else /* RF_APP_FLASH_PARK == 0: the SDK multicore_lockout victim */
void rf_flash_park_init(void)
{
    s_ready = flash_safe_execute_core_init() ? 1u : 0u;
}
#endif

/* S1 hook (rf_app_hooks.h): core1's park init. */
void rf_hook_core1_park_init(void)
{
    rf_flash_park_init();
}

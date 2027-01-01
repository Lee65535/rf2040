// SPDX-License-Identifier: MIT
/* fwtest_flash_park (docs/m3-design.md §4.1 rule 3, §11 S2, §12.2; M3-S2): the cooperative flash park
 * (src/store/rf_flash_park.c, RF_APP_FLASH_PARK = 1) and the core0 backend (src/store/rf_flash.c) on
 * two real threads.
 *
 * Model:
 *   core0 = the main thread: rf_flash_write_sector / flash_safe_execute. pico/flash.h is mocked with
 *     MOCK_FLASH_HELPER: the SDK's own sequence over get_flash_safety_helper() (enter, callback, exit),
 *     so the rf2040 override runs as on the target.
 *   core1 = a pthread with an IRQ dispatcher: between pieces of "thread work" (core1_thread_work, a
 *     flash-resident function) it dispatches the SIO_IRQ_PROC1 handler installed by rf_flash_park_init
 *     while its RX FIFO holds a word, and the I2C slave IRQ (the registered service, when enabled) while
 *     a bus transaction is pending; nothing is dispatched while its PRIMASK is set. A command makes it
 *     mask IRQs for a while (a long critical section: the park cannot be entered in time).
 *   SIO FIFO: two 8-word queues (core0 -> core1, core1 -> core0), selected by the calling thread; a word
 *     written by core1 can be delayed (a late ack). PRIMASK: per thread.
 *   I2C bus = a third thread: register-file transactions (write a byte, read it back) posted one at a
 *     time into a mailbox; i2c_svc (rf_ramtext, the stand-in for the S3 slave ISR body) serves them from
 *     the IRQ or from the park loop.
 *   flash_range_erase / flash_range_program (the SDK RAM functions, rf_ramtext): check that core1 is in
 *     the park (inside the SIO ISR with its IRQs masked) and core0's IRQs are masked, then (with the
 *     service registered) wait until the bus thread has had transactions served inside the park.
 *   Address check: the whole test is built with -finstrument-functions (mocks excluded);
 *     __cyg_profile_func_enter flags every function entered OUTSIDE the "rf_ramtext" section (where
 *     RF_FLASH_RAMFUNC puts rf_flash_op_cb, rf_flash_park_isr, rf_flash_park_loop) by core1 while it is in
 *     the SIO ISR or while core0 is inside the flash callback, and by core0 while it is inside the
 *     callback: on the target such a function would fetch from flash while XIP is off. A positive
 *     control (a flash-resident callback) proves the check fires.
 *
 * Proves: the start gate (nothing before rf_flash_park_init: NOT_READY / NOT_PERMITTED); a park entered
 * and left per op, with or without a service; I2C served inside the park (register writes / reads
 * correct); no flash-resident function on either core during the op; a timed-out park retried and
 * completed (the stale request discarded); three timeouts -> RF_FL_LOCKOUT, nothing written, all stale
 * requests discarded later; a late ack (after core0's timeout) is ignored by generation and the late
 * park returns at once; IRQ masks restored on both cores; core1's thread runs again after every park. */
#define _GNU_SOURCE
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <signal.h>
#include <unistd.h>

#include "pico/stdlib.h"
#include "pico/flash.h"
#include "hardware/flash.h"

#include "rf_app_cfg.h"
#include "rf_app_hooks.h"
#include "rf_flash.h"
#include "rf_flash_park.h"

#define RAMTEXT __attribute__((noinline, section("rf_ramtext")))
#define NOINSTR __attribute__((no_instrument_function))

static atomic_int g_fail, g_checks;
#define CHECK(c, ...) do { atomic_fetch_add(&g_checks, 1); if (!(c)) { atomic_fetch_add(&g_fail, 1); \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

/* ---------------------------------------------------------------- clock */
static struct timespec g_t0;
RAMTEXT static uint64_t now_us64(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)(t.tv_sec - g_t0.tv_sec) * 1000000u + (uint64_t)((t.tv_nsec - g_t0.tv_nsec) / 1000);
}
uint32_t time_us_32(void) { return (uint32_t)now_us64(); }

/* ---------------------------------------------------------------- address check */
extern char __start_rf_ramtext[], __stop_rf_ramtext[];
static __thread int t_core = -1;            /* 0, 1, 2 = bus */
static __thread uint32_t t_primask;
static __thread bool t_in_sio_isr;
static atomic_bool g_check_on;
static atomic_uint g_violations;
static void *_Atomic g_violation_fn;
static atomic_int g_violation_core;
static atomic_bool g_c1_in_sio_isr, g_c1_masked, g_c0_masked;

NOINSTR void __cyg_profile_func_enter(void *fn, void *site)
{
    (void)site;
    if (!atomic_load(&g_check_on) || t_core < 0 || t_core > 1) return;
    if ((char *)fn >= __start_rf_ramtext && (char *)fn < __stop_rf_ramtext) return;
    const bool op = mock_flash_parked;      /* core0 is inside the flash callback */
    if ((t_core == 0 && op) || (t_core == 1 && (op || t_in_sio_isr))) {
        if (atomic_fetch_add(&g_violations, 1u) == 0u) {
            atomic_store(&g_violation_fn, fn);
            atomic_store(&g_violation_core, t_core);
        }
    }
}
NOINSTR void __cyg_profile_func_exit(void *fn, void *site) { (void)fn; (void)site; }

/* ---------------------------------------------------------------- SIO FIFO + PRIMASK model */
typedef struct {
    uint32_t w[8];
    uint64_t vis[8];          /* visible to the reader from this time (late acks) */
    unsigned head, n;
    bool wof, roe;
} fifo_t;
static fifo_t g_q[2];         /* [0]: core0 -> core1 (core1 reads), [1]: core1 -> core0 */
static pthread_mutex_t g_qmx = PTHREAD_MUTEX_INITIALIZER;
static atomic_uint g_ack_delay_us;          /* the next core1 -> core0 word is delayed by this much (once) */
static atomic_uint g_req_delay_cfg, g_req_delay_arm;  /* armed by that delayed word: core0's next word is
                                                         delayed by cfg (an interleaving: core1 leaves the
                                                         ISR before the retry's request arrives) */
static atomic_uint g_sev;

RAMTEXT static fifo_t *rxq(void) { return &g_q[t_core == 1 ? 0 : 1]; }
RAMTEXT static fifo_t *txq(void) { return &g_q[t_core == 1 ? 1 : 0]; }

RAMTEXT bool rf_park_host_fifo_valid(void)
{
    pthread_mutex_lock(&g_qmx);
    fifo_t *q = rxq();
    const bool v = q->n != 0u && q->vis[q->head] <= now_us64();
    pthread_mutex_unlock(&g_qmx);
    return v;
}
RAMTEXT uint32_t rf_park_host_fifo_read(void)
{
    pthread_mutex_lock(&g_qmx);
    fifo_t *q = rxq();
    uint32_t w = 0u;
    if (q->n == 0u || q->vis[q->head] > now_us64()) {
        q->roe = true;
    } else {
        w = q->w[q->head];
        q->head = (q->head + 1u) & 7u;
        q->n--;
    }
    pthread_mutex_unlock(&g_qmx);
    return w;
}
RAMTEXT bool rf_park_host_fifo_ready(void)
{
    pthread_mutex_lock(&g_qmx);
    const bool r = txq()->n < 8u;
    pthread_mutex_unlock(&g_qmx);
    return r;
}
RAMTEXT void rf_park_host_fifo_write(uint32_t w)
{
    pthread_mutex_lock(&g_qmx);
    fifo_t *q = txq();
    if (q->n >= 8u) {
        q->wof = true;
    } else {
        const unsigned i = (q->head + q->n) & 7u;
        q->w[i] = w;
        q->vis[i] = now_us64();
        if (t_core == 1) {
            const unsigned d = atomic_exchange(&g_ack_delay_us, 0u);
            q->vis[i] += d;
            if (d != 0u) atomic_store(&g_req_delay_arm, atomic_exchange(&g_req_delay_cfg, 0u));
        } else {
            q->vis[i] += atomic_exchange(&g_req_delay_arm, 0u);
        }
        q->n++;
    }
    pthread_mutex_unlock(&g_qmx);
}
RAMTEXT void rf_park_host_fifo_clear_err(void)
{
    pthread_mutex_lock(&g_qmx);
    rxq()->roe = false;
    txq()->wof = false;
    pthread_mutex_unlock(&g_qmx);
}
RAMTEXT uint32_t rf_park_host_irq_save(void)
{
    const uint32_t s = t_primask;
    t_primask = 1u;
    atomic_store(t_core == 1 ? &g_c1_masked : &g_c0_masked, true);
    return s;
}
RAMTEXT void rf_park_host_irq_restore(uint32_t s)
{
    t_primask = s;
    atomic_store(t_core == 1 ? &g_c1_masked : &g_c0_masked, s != 0u);
}
RAMTEXT void rf_park_host_sev(void) { atomic_fetch_add(&g_sev, 1u); }

static void (*volatile g_sio_isr)(void);
void rf_park_host_irq_install(void (*isr)(void)) { g_sio_isr = isr; }

bool rf_flash_host_masked(void) { return t_primask != 0u; }

/* ---------------------------------------------------------------- flash model */
static uint8_t g_fl[RF_FLASH_SIZE_MIN];
uint8_t *rf_flash_host_mem = g_fl;

/* ---------------------------------------------------------------- I2C bus + service */
static uint8_t g_regs[64];
static atomic_int g_bus_op;            /* 0 none, 1 write, 2 read: posted by the bus thread */
static atomic_uint g_bus_addr, g_bus_val;
static atomic_uint g_bus_served, g_bus_served_parked, g_bus_bad;
static atomic_bool g_bus_run, g_stop;
static atomic_bool g_i2c_irq_en;

/* the stand-in for the S3 I2C slave ISR body: SRAM, calls nothing in flash */
RAMTEXT void i2c_svc(void)
{
    const int op = atomic_load(&g_bus_op);
    if (op == 0) return;
    const unsigned a = atomic_load(&g_bus_addr) & 63u;
    if (op == 1) g_regs[a] = (uint8_t)atomic_load(&g_bus_val);
    else atomic_store(&g_bus_val, g_regs[a]);
    atomic_fetch_add(&g_bus_served, 1u);
    if (t_in_sio_isr) atomic_fetch_add(&g_bus_served_parked, 1u);
    atomic_store(&g_bus_op, 0);
}

static void *bus_main(void *arg)
{
    (void)arg;
    t_core = 2;
    unsigned k = 0u;
    while (!atomic_load(&g_stop)) {
        if (!atomic_load(&g_bus_run)) {
            sched_yield();
            continue;
        }
        const unsigned a = k % 64u, v = (k * 37u + 11u) & 0xFFu;
        k++;
        for (int ph = 1; ph <= 2 && !atomic_load(&g_stop); ph++) {
            atomic_store(&g_bus_addr, a);
            atomic_store(&g_bus_val, ph == 1 ? v : 0u);
            atomic_store(&g_bus_op, ph);
            const uint64_t t = now_us64();
            while (atomic_load(&g_bus_op) != 0 && now_us64() - t < 2000000u && !atomic_load(&g_stop)) sched_yield();
            if (atomic_load(&g_stop)) break;
            if (atomic_load(&g_bus_op) != 0) {
                atomic_fetch_add(&g_bus_bad, 1u);      /* clock stretched > 2 s: never served */
                atomic_store(&g_bus_op, 0);
            } else if (ph == 2 && atomic_load(&g_bus_val) != v) {
                atomic_fetch_add(&g_bus_bad, 1u);      /* read back wrong */
            }
        }
    }
    return NULL;
}

/* ---------------------------------------------------------------- the SDK RAM functions */
static atomic_uint g_prims, g_not_parked, g_bus_wait_fail;
static atomic_bool g_need_bus;

RAMTEXT static void op_checks(void)
{
    atomic_fetch_add(&g_prims, 1u);
    if (!atomic_load(&g_c1_in_sio_isr) || !atomic_load(&g_c1_masked) || !atomic_load(&g_c0_masked) || t_core != 0)
        atomic_fetch_add(&g_not_parked, 1u);
    if (atomic_load(&g_need_bus)) {
        const unsigned s0 = atomic_load(&g_bus_served_parked);
        const uint64_t t = now_us64();
        while (atomic_load(&g_bus_served_parked) - s0 < 4u) {
            if (now_us64() - t > 2000000u) {
                atomic_fetch_add(&g_bus_wait_fail, 1u);
                break;
            }
            sched_yield();
        }
    }
}
RAMTEXT void flash_range_erase(uint32_t off, size_t count)
{
    op_checks();
    memset(g_fl + off, 0xFF, count);
}
RAMTEXT void flash_range_program(uint32_t off, const uint8_t *data, size_t count)
{
    op_checks();
    for (size_t i = 0; i < count; i++) g_fl[off + i] &= data[i];
}

/* ---------------------------------------------------------------- core1 */
static atomic_uint g_c1_work, g_c1_mask_ms, g_c1_cmd_svc, g_c1_installed;
static atomic_uint g_c1_mask_after_park_ms;   /* a critical section right after the next park ends */
static volatile unsigned g_c1_sink;

/* flash-resident core1 thread code: must never run while core0 is inside the flash callback */
__attribute__((noinline)) static void core1_thread_work(void)
{
    for (unsigned i = 0; i < 50u; i++) g_c1_sink = g_c1_sink + i;
    atomic_fetch_add(&g_c1_work, 1u);
}

static void *core1_main(void *arg)
{
    (void)arg;
    t_core = 1;
    rf_hook_core1_park_init();
    atomic_store(&g_c1_installed, 1u);
    while (!atomic_load(&g_stop)) {
        if (atomic_exchange(&g_c1_cmd_svc, 0u) != 0u) {
            rf_flash_park_set_service(i2c_svc);   /* S3's i2c init: before the I2C IRQ is enabled */
            atomic_store(&g_i2c_irq_en, true);
        }
        const unsigned mask_ms = atomic_exchange(&g_c1_mask_ms, 0u);
        if (mask_ms != 0u) {                       /* a long critical section */
            const uint32_t s = rf_park_host_irq_save();
            const uint64_t t = now_us64();
            while (now_us64() - t < (uint64_t)mask_ms * 1000u) core1_thread_work();
            rf_park_host_irq_restore(s);
        }
        if (t_primask == 0u) {
            if (g_sio_isr != NULL && rf_park_host_fifo_valid()) {
                t_in_sio_isr = true;
                atomic_store(&g_c1_in_sio_isr, true);
                g_sio_isr();
                atomic_store(&g_c1_in_sio_isr, false);
                t_in_sio_isr = false;
                CHECK(t_primask == 0u, "core1 PRIMASK restored after the park");
                const unsigned after = atomic_exchange(&g_c1_mask_after_park_ms, 0u);
                if (after != 0u) atomic_store(&g_c1_mask_ms, after);
            }
            if (atomic_load(&g_i2c_irq_en) && atomic_load(&g_bus_op) != 0) i2c_svc();   /* I2C IRQ */
        }
        core1_thread_work();
    }
    return NULL;
}

/* ---------------------------------------------------------------- helpers */
static void wait_work(unsigned n)
{
    const unsigned w0 = atomic_load(&g_c1_work);
    const uint64_t t = now_us64();
    while (atomic_load(&g_c1_work) - w0 < n && now_us64() - t < 2000000u) sched_yield();
    CHECK(atomic_load(&g_c1_work) - w0 >= n, "core1 thread runs");
}

static void bad_cb(void *p) { (void)p; }

/* core1 has taken the mask command (its critical section started) */
static void wait_c1_masked(void)
{
    const uint64_t t = now_us64();
    while (!atomic_load(&g_c1_masked) && now_us64() - t < 2000000u) sched_yield();
    CHECK(atomic_load(&g_c1_masked), "core1 masked");
}   /* flash-resident: the positive control */

static void on_alarm(int sig)
{
    (void)sig;
    static const char m[] = "FAIL fwtest_flash_park: watchdog: no progress in 120 s (a park never released?)\n";
    (void)!write(1, m, sizeof m - 1u);
    _exit(1);
}

static uint8_t g_buf[4096];
static uint8_t g_buf2[4096];

int main(void)
{
    clock_gettime(CLOCK_MONOTONIC, &g_t0);
    signal(SIGALRM, on_alarm);
    alarm(120);                       /* a hung park (core1 never released) fails instead of hanging */
    t_core = 0;
    memset(g_fl, 0xFF, sizeof g_fl);
    for (unsigned i = 0; i < sizeof g_buf; i++) g_buf[i] = (uint8_t)(i * 13u + 1u);
    for (unsigned i = 0; i < sizeof g_buf2; i++) g_buf2[i] = (uint8_t)(i * 7u + 5u);
    const uint32_t OFF = RF_FLASH_SLOTS_OFF + 0x3000u;
    atomic_store(&g_check_on, true);

    /* 1. start gate: nothing before core1's park init */
    rf_flash_lane(true);
    CHECK(!rf_flash_core1_ready() && rf_flash_write_sector(OFF, g_buf) == RF_FL_NOT_READY && g_fl[OFF] == 0xFFu,
          "before the park init: RF_FL_NOT_READY");
    rf_flash_op_t op0 = { OFF, g_buf, 4096u, 1u, 0u };
    CHECK(flash_safe_execute(rf_flash_op_cb, &op0, 50u) == PICO_ERROR_NOT_PERMITTED && !op0.ran,
          "flash_safe_execute before the park init: NOT_PERMITTED, callback not run");

    pthread_t c1, bus;
    pthread_create(&c1, NULL, core1_main, NULL);
    pthread_create(&bus, NULL, bus_main, NULL);
    for (uint64_t t = now_us64(); !atomic_load(&g_c1_installed) && now_us64() - t < 2000000u;) sched_yield();
    CHECK(rf_flash_core1_ready(), "core1 ready after rf_flash_park_init");
    wait_work(10u);

    /* 2. a park without a service */
    const rf_flash_park_stats_t *ps = rf_flash_park_stats();
    CHECK(rf_flash_write_sector(OFF, g_buf) == RF_FL_OK && memcmp(g_fl + OFF, g_buf, 4096) == 0,
          "write with the park (no service)");
    for (uint64_t t = now_us64(); ps->releases != ps->parks && now_us64() - t < 2000000u;) sched_yield();
    CHECK(ps->parks == 1u && ps->releases == 1u && ps->svc_calls == 0u && ps->timeouts == 0u,
          "one park, one release, no service calls (%u %u %u %u)", ps->parks, ps->releases, ps->svc_calls,
          ps->timeouts);
    CHECK(atomic_load(&g_prims) == 2u && atomic_load(&g_not_parked) == 0u, "erase + program, both parked");
    CHECK(!t_primask && !atomic_load(&g_c0_masked), "core0 IRQs restored");
    wait_work(10u);
    CHECK(!rf_flash_park_parked(), "core1 left the park");

    /* 3. I2C served inside the park */
    atomic_store(&g_c1_cmd_svc, 1u);
    for (uint64_t t = now_us64(); !atomic_load(&g_i2c_irq_en) && now_us64() - t < 2000000u;) sched_yield();
    atomic_store(&g_bus_run, true);
    for (uint64_t t = now_us64(); atomic_load(&g_bus_served) < 20u && now_us64() - t < 2000000u;) sched_yield();
    CHECK(atomic_load(&g_bus_served) >= 20u && atomic_load(&g_bus_served_parked) == 0u,
          "I2C served by its IRQ outside a park");
    atomic_store(&g_need_bus, true);
    for (int i = 0; i < 20; i++) {
        const unsigned parks0 = ps->parks;
        const uint8_t *src = (i & 1) ? g_buf : g_buf2;
        CHECK(rf_flash_write_sector(OFF + (uint32_t)(i % 4) * 4096u, src) == RF_FL_OK &&
              memcmp(g_fl + OFF + (uint32_t)(i % 4) * 4096u, src, 4096) == 0, "write %d with I2C traffic", i);
        for (uint64_t t = now_us64(); ps->releases != ps->parks && now_us64() - t < 2000000u;) sched_yield();
        CHECK(ps->parks == parks0 + 1u && ps->releases == ps->parks, "write %d: one park, released", i);
    }
    CHECK(atomic_load(&g_bus_served_parked) >= 160u && atomic_load(&g_bus_wait_fail) == 0u &&
          ps->svc_calls >= atomic_load(&g_bus_served_parked),
          "I2C served inside the park (%u parked, %u svc calls, %u waits failed)",
          atomic_load(&g_bus_served_parked), ps->svc_calls, atomic_load(&g_bus_wait_fail));
    CHECK(atomic_load(&g_not_parked) == 0u, "every primitive with core1 parked and both cores masked");
    atomic_store(&g_need_bus, false);

    /* 4. a timed-out park is retried; the stale request is discarded */
    const unsigned to0 = ps->timeouts, d0 = ps->discarded;
    const rf_flash_stats_t *fs = rf_flash_stats();
    const unsigned lo0 = fs->lockouts;
    atomic_store(&g_c1_mask_ms, (unsigned)RF_APP_FLASH_LOCK_TIMEOUT_MS + 20u);
    wait_c1_masked();
    CHECK(rf_flash_write_sector(OFF, g_buf2) == RF_FL_OK && memcmp(g_fl + OFF, g_buf2, 4096) == 0,
          "write after one park timeout");
    for (uint64_t t = now_us64(); atomic_load(&g_c1_masked) && now_us64() - t < 2000000u;) sched_yield();
    wait_work(10u);
    CHECK(ps->timeouts == to0 + 1u && fs->lockouts == lo0 + 1u && ps->discarded >= d0 + 1u &&
          ps->releases == ps->parks, "one timeout, one retry, the stale request discarded (%u %u %u)",
          ps->timeouts - to0, fs->lockouts - lo0, ps->discarded - d0);

    /* 5. three timeouts: RF_FL_LOCKOUT, nothing written */
    const unsigned parks1 = ps->parks, to1 = ps->timeouts, d1 = ps->discarded;
    atomic_store(&g_c1_mask_ms, 4u * (unsigned)RF_APP_FLASH_LOCK_TIMEOUT_MS);
    wait_c1_masked();
    memcpy(g_buf + 100, "lockout", 7);
    CHECK(rf_flash_write_sector(OFF, g_buf) == RF_FL_LOCKOUT && memcmp(g_fl + OFF, g_buf2, 4096) == 0,
          "three timeouts: RF_FL_LOCKOUT, flash unchanged");
    CHECK(!t_primask && !atomic_load(&g_c0_masked), "core0 IRQs not masked after a lockout");
    for (uint64_t t = now_us64(); atomic_load(&g_c1_masked) && now_us64() - t < 2000000u;) sched_yield();
    wait_work(10u);
    CHECK(ps->timeouts == to1 + 3u && ps->parks == parks1 && ps->discarded == d1 + 3u,
          "the three late requests discarded, no park (%u %u %u)", ps->timeouts - to1, ps->parks - parks1,
          ps->discarded - d1);
    CHECK(rf_flash_write_sector(OFF, g_buf) == RF_FL_OK && memcmp(g_fl + OFF, g_buf, 4096) == 0,
          "next write after the lockout");

    /* 6. a late ack: core1 parks, its ack arrives after core0 gave up -> the late park returns at once,
     * the ack of the old generation is ignored, the retry parks again */
    const unsigned parks2 = ps->parks, to2 = ps->timeouts;
    atomic_store(&g_ack_delay_us, (unsigned)RF_APP_FLASH_LOCK_TIMEOUT_MS * 1000u + 15000u);
    CHECK(rf_flash_write_sector(OFF, g_buf2) == RF_FL_OK && memcmp(g_fl + OFF, g_buf2, 4096) == 0,
          "write after a late ack");
    wait_work(10u);
    CHECK(ps->timeouts == to2 + 1u && ps->parks == parks2 + 2u && ps->releases == ps->parks,
          "late ack: one timeout, two parks (the late one released at once) (%u %u)", ps->timeouts - to2,
          ps->parks - parks2);

    /* 6b. a late ack, and core1 left the ISR before the retry's request arrived and then masked its IRQs
     * (a thread critical section): the stale ack of the old generation arrives while core1 runs thread
     * code and must not let core0 start the op (it waits; the third attempt parks core1) */
    const unsigned to3 = ps->timeouts, np0 = atomic_load(&g_not_parked), v3 = atomic_load(&g_violations);
    atomic_store(&g_c1_mask_after_park_ms, (unsigned)RF_APP_FLASH_LOCK_TIMEOUT_MS + 20u);
    atomic_store(&g_req_delay_cfg, 20000u);
    atomic_store(&g_ack_delay_us, (unsigned)RF_APP_FLASH_LOCK_TIMEOUT_MS * 1000u + 10000u);
    CHECK(rf_flash_write_sector(OFF, g_buf) == RF_FL_OK && memcmp(g_fl + OFF, g_buf, 4096) == 0,
          "write after a late ack + a busy core1");
    for (uint64_t t = now_us64(); atomic_load(&g_c1_masked) && now_us64() - t < 2000000u;) sched_yield();
    wait_work(10u);
    CHECK(atomic_load(&g_not_parked) == np0 && atomic_load(&g_violations) == v3 && ps->timeouts == to3 + 2u &&
          ps->releases == ps->parks, "the stale ack was ignored: every primitive parked (%u not parked, "
          "%u violations, %u timeouts)", atomic_load(&g_not_parked) - np0, atomic_load(&g_violations) - v3,
          ps->timeouts - to3);

    /* 7. the positive control: a flash-resident callback is flagged by the address check */
    const unsigned v0 = atomic_load(&g_violations);
    CHECK(v0 == 0u, "no flash-resident function while parked / inside the callback (%u, first %p on core %d)", v0,
          atomic_load(&g_violation_fn), atomic_load(&g_violation_core));
    CHECK(flash_safe_execute(bad_cb, NULL, 50u) == PICO_OK && atomic_load(&g_violations) > v0,
          "positive control: a flash-resident callback is detected");
    atomic_store(&g_check_on, false);

    rf_flash_lane(false);
    atomic_store(&g_bus_run, false);
    for (uint64_t t = now_us64(); now_us64() - t < 50000u;) sched_yield();   /* the last transaction completes */
    atomic_store(&g_stop, true);
    pthread_join(bus, NULL);
    pthread_join(c1, NULL);
    CHECK(atomic_load(&g_bus_bad) == 0u, "every I2C transaction served and read back correctly (%u bad)",
          atomic_load(&g_bus_bad));
    printf("fwtest_flash_park: %d checks, %d failures; parks %u, timeouts %u, discarded %u, svc calls %u, "
           "I2C served %u (%u in the park), core1 work %u, sev %u\n",
           atomic_load(&g_checks), atomic_load(&g_fail), ps->parks, ps->timeouts, ps->discarded, ps->svc_calls,
           atomic_load(&g_bus_served), atomic_load(&g_bus_served_parked), atomic_load(&g_c1_work),
           atomic_load(&g_sev));
    return atomic_load(&g_fail) ? EXIT_FAILURE : EXIT_SUCCESS;
}

// SPDX-License-Identifier: MIT
/* I2C slave driver (docs/m3-design.md §5.10; M3-S3). See i2c_slave.h. core1: setup in flash (thread),
 * rf_i2c_slave_isr / rf_i2c_slave_service in SRAM. Register semantics from the RP2040 datasheet
 * (DW_apb_i2c chapter) and the pico-sdk register headers; no S11 code is reproduced (S11 X_I2C.c is the
 * behaviour reference, §5.1). Also the M3-S1 slice hook rf_hook_i2c_init (rf_app_hooks.h). */
#include "i2c_slave.h"

#include "rf_app_hooks.h"   /* rf_hook_i2c_init / _poll / _disable */
#include "rf_board.h"
#include "rf_flash_park.h"  /* rf_flash_park_set_service */
#include "rf_log.h"         /* rf_log_isr_note */
#include "rf_mailbox.h"     /* RF_MB_IRQ_SAVE / RESTORE */
#include "host_link.h"      /* host_link_i2c_note (M3-S4; S3 + S4 merge) */

#if defined(RF_FIRMWARE)
#include "hardware/i2c.h"
#include "hardware/irq.h"
#include "hardware/gpio.h"
#include "hardware/clocks.h"
#include "hardware/regs/i2c.h"
#include "hardware/regs/intctrl.h"
/* b = the instance's register block (a local copy of s_base) */
#define I2S_RD(o)    (*(volatile uint32_t *)(b + (o)))
#define I2S_WR(o, v) (*(volatile uint32_t *)(b + (o)) = (uint32_t)(v))
#else
#include "hardware/i2c.h"   /* tests/host/mock: the DW_apb_i2c register model */
#define I2S_RD(o)    ((void)b, mock_i2c_rd((uint32_t)(o)))
#define I2S_WR(o, v) ((void)b, mock_i2c_wr((uint32_t)(o), (uint32_t)(v)))
#endif

#define IRQ_BITS (I2C_IC_INTR_MASK_M_RX_FULL_BITS | I2C_IC_INTR_MASK_M_RD_REQ_BITS | \
                  I2C_IC_INTR_MASK_M_START_DET_BITS | I2C_IC_INTR_MASK_M_RESTART_DET_BITS | \
                  I2C_IC_INTR_MASK_M_STOP_DET_BITS | I2C_IC_INTR_MASK_M_TX_ABRT_BITS | \
                  I2C_IC_INTR_MASK_M_RX_OVER_BITS)

static volatile uintptr_t s_base;   /* the instance's register block; 0 = not running */
static rm_t *volatile s_m;
static uint8_t s_idx;
static volatile rf_i2c_stats_t S;
/* A STOP_DET seen while a write was open but the slave FSM was not idle (see i2c_slave.h, step 5): the
 * write is committed once the FSM is idle with the RX FIFO empty -- by the next service call (ISR or park
 * pass) or by the core1 thread's rf_i2c_slave_poll (every iteration, >= once per 1 ms tick). */
static volatile uint8_t s_stop_pend;

const rf_i2c_stats_t *rf_i2c_slave_stats(void) { return (const rf_i2c_stats_t *)&S; }

/* ---------------------------------------------------------------- timing (pure) */
void rf_i2c_timing(uint32_t clk_hz, uint32_t baud, rf_i2c_timing_t *t)
{
    t->period = (clk_hz + baud / 2u) / baud;
    t->lcnt = t->period * 3u / 5u;
    t->hcnt = t->period - t->lcnt;
    t->spklen = t->lcnt < 16u ? 1u : t->lcnt / 16u;
    t->sda_hold = clk_hz * 3u / 10000000u + 1u;   /* < 2^32 for clk <= 1.43 GHz */
    t->spike_ns = (uint32_t)((uint64_t)t->spklen * 1000000000u / clk_hz);
}

/* ---------------------------------------------------------------- ISR body (SRAM) */
/* FR-HOST-1 I2C lock signal (§6.5, §15.11 D-S4.3; S3 + S4 merge, §15.12): the transactions this service
 * call committed are the txq entries from h0 (txq_head at its start) to txq_head now. The only other
 * producer, the PN532 tunnel's rm_commit_at, runs on the core1 thread with IRQs masked, so it never
 * lands inside a service call (ISR, park pass, or rf_i2c_slave_poll with IRQs saved). Every committed
 * entry that is a trigger (§5.10: a trigger start address or a block covering EpWrite; txq holds only
 * those and NFCStatus writes) notes the host once per call; a plain NFCStatus clear, a refused (lent)
 * write, a read or a non-actionable register write is no proof of an I2C host and notes nothing. */
static void RF_RAMFUNC(i2s_note_host_)(const rm_t *m, uint8_t h0)
{
    uint8_t n = (uint8_t)(m->txq_head - h0);
    if (n > RM_TXQ_DEPTH) n = RM_TXQ_DEPTH;
    for (uint8_t i = 0u; i < n; i++) {
        const rm_txn_t *t = &m->txq[(uint8_t)(h0 + i) & (RM_TXQ_DEPTH - 1u)];
        if (t->start != RM_A_NFCSTATUS || (t->flags & RM_TX_EPWRITE_COVERED) != 0u) {
            host_link_i2c_note();
            S.host_notes++;
            return;
        }
    }
}

static void RF_RAMFUNC(i2s_drain_)(uintptr_t b, rm_t *m)
{
    uint32_t n = I2S_RD(I2C_IC_RXFLR_OFFSET);
    while (n != 0u) {
        do {
            const uint32_t w = I2S_RD(I2C_IC_DATA_CMD_OFFSET);
            rm_isr_write_byte(m, (uint8_t)w, (w & I2C_IC_DATA_CMD_FIRST_DATA_BYTE_BITS) != 0u);
            S.rx++;
        } while (--n != 0u);
        n = I2S_RD(I2C_IC_RXFLR_OFFSET);
    }
}

/* Sample activity first. A final byte and STOP can arrive between these two reads.
 * An empty FIFO sampled before idle would then let us commit a partial write. */
static bool RF_RAMFUNC(i2s_idle_empty_)(uintptr_t b)
{
    const uint32_t status = I2S_RD(I2C_IC_STATUS_OFFSET);
    return I2S_RD(I2C_IC_RXFLR_OFFSET) == 0u && (status & I2C_IC_STATUS_SLV_ACTIVITY_BITS) == 0u;
}

void RF_RAMFUNC(rf_i2c_slave_service)(void)
{
    rm_t *m = s_m;
    const uintptr_t b = s_base;
    if (b == 0u || m == (rm_t *)0) return;
    S.calls++;
    const uint8_t h0 = m->txq_head;   /* FR-HOST-1: what this call commits (i2s_note_host_) */
    for (uint32_t pass = 0; pass < RF_I2C_SVC_PASSES; pass++) {
        const uint32_t st = I2S_RD(I2C_IC_INTR_STAT_OFFSET);
        if (st == 0u && I2S_RD(I2C_IC_RXFLR_OFFSET) == 0u) break;
        S.passes++;
        i2s_drain_(b, m);                                                    /* 1 */
        if (st & I2C_IC_INTR_STAT_R_START_DET_BITS) {                    /* 2 */
            (void)I2S_RD(I2C_IC_CLR_START_DET_OFFSET);
            rm_isr_start(m);
        }
        if (st & I2C_IC_INTR_STAT_R_RESTART_DET_BITS) {
            (void)I2S_RD(I2C_IC_CLR_RESTART_DET_OFFSET);
            rm_isr_restart(m);
        }
        if (st & I2C_IC_INTR_STAT_R_TX_ABRT_BITS) {                      /* 3 */
            const uint32_t src = I2S_RD(I2C_IC_TX_ABRT_SOURCE_OFFSET);   /* cleared with TX_ABRT */
            (void)I2S_RD(I2C_IC_CLR_TX_ABRT_OFFSET);
            S.aborts++;
            rf_log_isr_note(RF_I2C_NOTE_TX_ABRT, (uint16_t)src);
        }
        if (st & I2C_IC_INTR_STAT_R_RX_OVER_BITS) {
            (void)I2S_RD(I2C_IC_CLR_RX_OVER_OFFSET);
            S.overruns++;
            rf_log_isr_note(RF_I2C_NOTE_RX_OVER, (uint16_t)S.overruns);
        }
        if (st & I2C_IC_INTR_STAT_R_RD_REQ_BITS) {                       /* 4 */
            const uint8_t v = rm_isr_read_byte(m);
            I2S_WR(I2C_IC_DATA_CMD_OFFSET, v);
            (void)I2S_RD(I2C_IC_CLR_RD_REQ_OFFSET);
            S.tx++;
        }
        if (st & I2C_IC_INTR_STAT_R_STOP_DET_BITS) {                     /* 5 */
            (void)I2S_RD(I2C_IC_CLR_STOP_DET_OFFSET);
            S.stops++;
            uint32_t k = 0u;
            if (m->phase == 2u || m->phase == 3u) {
                while (k < RF_I2C_IDLE_SPIN &&
                       (I2S_RD(I2C_IC_STATUS_OFFSET) & I2C_IC_STATUS_SLV_ACTIVITY_BITS) != 0u) k++;
            }
            if (k < RF_I2C_IDLE_SPIN) {
                /* Even a read's STOP may have coalesced with a write's STOP after step 1.
                 * Drain before resetting the address phase, then recheck for a new transfer. */
                i2s_drain_(b, m);
                if (i2s_idle_empty_(b)) {
                    if (m->phase == 2u || m->phase == 3u) S.stop_commits++;
                    rm_isr_stop(m);
                    continue;
                }
            }
            if (m->phase == 2u || m->phase == 3u) {
                S.stale_stops++;            /* a new transaction (ours or another device's) is on the bus */
                s_stop_pend = 1u;
            }
        }
    }
    if (s_stop_pend != 0u) {                                              /* deferred STOP (step 5) */
        if (m->phase != 2u && m->phase != 3u) {
            s_stop_pend = 0u;               /* committed meanwhile (FIRST_DATA_BYTE, RD_REQ, own STOP) */
        } else if (i2s_idle_empty_(b)) {
            /* the FSM is idle and the FIFO empty: the open write is not on the bus any more, so the
             * STOP_DET was its own (an open write of ours keeps the FSM active until its STOP) */
            rm_isr_stop(m);
            s_stop_pend = 0u;
            S.late_commits++;
        }
    }
    if (m->txq_head != h0) i2s_note_host_(m, h0);
}

void rf_i2c_slave_poll(void)
{
    if (s_stop_pend == 0u) return;
    const uint32_t irq = RF_MB_IRQ_SAVE();      /* the service is the ISR body: never re-entered */
    rf_i2c_slave_service();
    RF_MB_IRQ_RESTORE(irq);
}

void RF_RAMFUNC(rf_i2c_slave_isr)(void)
{
    rf_i2c_slave_service();
}

/* ---------------------------------------------------------------- setup (flash, core1 thread) */
bool rf_i2c_slave_init(rm_t *m)
{
    const uint8_t idx = rf_board.i2c_index;
    const uint sda = rf_board.i2c_sda, scl = rf_board.i2c_scl;
    if (m == (rm_t *)0 || idx > 1u) return false;
    s_idx = idx;
#if defined(RF_FIRMWARE)
    const uint irq = (uint)(I2C0_IRQ + idx);
    irq_set_enabled(irq, false);
    i2c_inst_t *inst = idx ? i2c1 : i2c0;
    (void)i2c_init(inst, RF_I2C_BAUD);          /* clk_sys timing incl. SDA hold and the spike filter */
    i2c_set_slave_mode(inst, true, RF_I2C_ADDR);
    s_base = 0u;
    const uintptr_t base = (uintptr_t)i2c_get_hw(inst);
    rf_i2c_timing_t t;
    rf_i2c_timing(clock_get_hz(clk_sys), RF_I2C_BAUD, &t);
#define W(o, v) (*(volatile uint32_t *)(base + (o)) = (uint32_t)(v))
#define R(o)    (*(volatile uint32_t *)(base + (o)))
#else
    s_base = 0u;
    mock_i2c_setup_init(idx, RF_I2C_BAUD, RF_I2C_ADDR);
    rf_i2c_timing_t t;
    rf_i2c_timing(mock_i2c_clk_sys(), RF_I2C_BAUD, &t);
#define W(o, v) mock_i2c_wr((uint32_t)(o), (uint32_t)(v))
#define R(o)    mock_i2c_rd((uint32_t)(o))
#endif
    W(I2C_IC_ENABLE_OFFSET, 0u);
    /* STOP_DET_IFADDRESSED = 0 (review fix): a STOP_DET for every STOP on the bus. With 1 a write of ours
     * ended by a repeated START to another address (W@0x48 .. Sr W/R@other .. P, Linux I2C_RDWR) never
     * saw a STOP_DET of ours: it stayed open with early BUSY up until the host next addressed 0x48. A
     * foreign STOP goes through the step 5 rule like any other (FSM idle: commit; active: deferred). */
    W(I2C_IC_CON_OFFSET, (R(I2C_IC_CON_OFFSET) | I2C_IC_CON_RX_FIFO_FULL_HLD_CTRL_BITS) &
                         ~(uint32_t)I2C_IC_CON_STOP_DET_IFADDRESSED_BITS);
    W(I2C_IC_FS_SPKLEN_OFFSET, t.spklen);       /* = i2c_init's value; explicit for B5 (91 / 88 ns) */
    W(I2C_IC_ACK_GENERAL_CALL_OFFSET, 0u);
    W(I2C_IC_RX_TL_OFFSET, 0u);
    W(I2C_IC_INTR_MASK_OFFSET, IRQ_BITS);
    W(I2C_IC_ENABLE_OFFSET, 1u);
    (void)R(I2C_IC_CLR_INTR_OFFSET);            /* stale START / STOP / RD_REQ of before the enable */
#undef W
#undef R
    s_m = m;
    s_stop_pend = 0u;
    rf_flash_park_set_service(rf_i2c_slave_service);   /* §4.1 rule 3: before the IRQ is enabled */
#if defined(RF_FIRMWARE)
    gpio_set_function(sda, GPIO_FUNC_I2C);
    gpio_set_function(scl, GPIO_FUNC_I2C);
    gpio_pull_up(sda);                          /* as S11 X_I2C.c:170-171; the host adds its own */
    gpio_pull_up(scl);
    s_base = base;
    irq_set_exclusive_handler(irq, rf_i2c_slave_isr);
    irq_set_priority(irq, RF_I2C_IRQ_PRIO);
    irq_set_enabled(irq, true);                 /* this core's NVIC: core1 */
#else
    mock_i2c_setup_pins(sda, scl, true);
    s_base = 1u;
    mock_i2c_setup_irq(rf_i2c_slave_isr, RF_I2C_IRQ_PRIO, true);
#endif
    return true;
}

void rf_i2c_slave_disable(void)
{
    const uint sda = rf_board.i2c_sda, scl = rf_board.i2c_scl;
#if defined(RF_FIRMWARE)
    irq_set_enabled((uint)(I2C0_IRQ + s_idx), false);
#else
    mock_i2c_setup_irq(rf_i2c_slave_isr, RF_I2C_IRQ_PRIO, false);
#endif
    rf_flash_park_set_service((void (*)(void))0);
    const uintptr_t b = s_base;
    if (b != 0u) I2S_WR(I2C_IC_ENABLE_OFFSET, 0u);
    s_base = 0u;
    /* S3 + S4 merge (§15.12): a write still open on the bus (host_link locked another transport between its
     * first data byte and its STOP) is abandoned -- its STOP will never be seen. Without this the regmap
     * kept phase 3 with wr_trig set, so rm_thread_poll never released the early BUSY (pin and NFCStatus bit
     * stuck high, also for a UART host's tunnelled ReadRegister of NFCStatus). No service can run here
     * any more (IRQ off, park service removed), so the bus-side field is the thread's now. */
    rm_t *m = s_m;
    if (m != (rm_t *)0) m->phase = 0u;
    s_m = (rm_t *)0;
    s_stop_pend = 0u;
#if defined(RF_FIRMWARE)
    gpio_init(sda);                             /* SIO input */
    gpio_init(scl);
    gpio_pull_up(sda);
    gpio_pull_up(scl);
#else
    mock_i2c_setup_pins(sda, scl, false);
#endif
}

/* M3-S1 slice hook (rf_app_hooks.h): rf_core1_init binds the driver to the regmap instance. */
void rf_hook_i2c_init(void *rm)
{
    (void)rf_i2c_slave_init((rm_t *)rm);
}

/* M3-S3 hook (rf_app_hooks.h): every core1 thread iteration, before rm_thread_poll. */
void rf_hook_i2c_poll(void)
{
    rf_i2c_slave_poll();
}

/* M3-S4 hook (rf_app_hooks.h; S3 + S4 merge, §15.12): host_link_poll calls it once when the host lock is
 * not I2C (UART / SPI->UART lock, a fixed UART transport, USB only). */
void rf_hook_i2c_disable(void)
{
    rf_i2c_slave_disable();
}

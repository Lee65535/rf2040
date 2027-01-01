/* SPDX-License-Identifier: MIT
 * DW_apb_i2c slave register model behind tests/host/mock/hardware/i2c.h (see there for what is
 * modelled). Register semantics from the RP2040 datasheet I2C chapter: sticky START_DET / STOP_DET /
 * RESTART_DET / RD_REQ / TX_ABRT / RX_OVER cleared by their IC_CLR_* reads, RX_FULL a level of
 * IC_RXFLR > IC_RX_TL, FIRST_DATA_BYTE in IC_DATA_CMD, RX_FIFO_FULL_HLD_CTRL stretching, a TX FIFO that
 * stays flushed (writes ignored) while TX_ABRT is set. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "hardware/i2c.h"

#define FIFO 16u
#define QMAX 4096u
#define CLEARABLE (I2C_IC_INTR_STAT_R_RX_UNDER_BITS | I2C_IC_INTR_STAT_R_RX_OVER_BITS | \
                   I2C_IC_INTR_STAT_R_TX_OVER_BITS | I2C_IC_INTR_STAT_R_RD_REQ_BITS | \
                   I2C_IC_INTR_STAT_R_TX_ABRT_BITS | I2C_IC_INTR_STAT_R_RX_DONE_BITS | \
                   I2C_IC_INTR_STAT_R_ACTIVITY_BITS | I2C_IC_INTR_STAT_R_STOP_DET_BITS | \
                   I2C_IC_INTR_STAT_R_START_DET_BITS | I2C_IC_INTR_STAT_R_GEN_CALL_BITS | \
                   I2C_IC_INTR_STAT_R_RESTART_DET_BITS)

typedef enum { S_START, S_BYTE, S_READ, S_STOP } sym_kind_t;
typedef struct { sym_kind_t k; uint8_t v; bool rd, last; uint8_t *dst; } sym_t;

static struct {
    uint32_t clk;
    uint32_t reg[0x100 / 4];
    uint16_t rxf[FIFO]; unsigned rx_h, rx_n;
    uint8_t txf[FIFO]; unsigned tx_h, tx_n;
    uint32_t raw;                 /* sticky bits (RX_FULL is computed) */
    bool held, ours, dir_rd, first, rd_wait, stall_rx;
    unsigned idle_left, idle_lag;
    bool foreign_act;
    mi2c_isr_mode_t mode;
    bool blackout;
    sym_t q[QMAX]; unsigned q_h, q_n;
    mi2c_stats_t st;
    struct { uint32_t off; unsigned nth, nsym, seen, fired; bool armed; } inj[MI2C_MIDPASS_SLOTS];
} M;

#define R(o) M.reg[(o) / 4u]

void mi2c_reset(uint32_t clk_sys_hz)
{
    memset(&M, 0, sizeof M);
    M.clk = clk_sys_hz;
    /* reset values (datasheet): IC_CON 0x65 (master, fast, restart en, slave disabled), SAR 0x55 */
    R(I2C_IC_CON_OFFSET) = 0x65u;
    R(I2C_IC_SAR_OFFSET) = 0x55u;
    R(I2C_IC_INTR_MASK_OFFSET) = 0x8ffu;
    R(I2C_IC_ACK_GENERAL_CALL_OFFSET) = 1u;
    R(I2C_IC_FS_SPKLEN_OFFSET) = 7u;
}

const mi2c_stats_t *mi2c_stats(void) { return &M.st; }
void mi2c_cfg_isr_mode(mi2c_isr_mode_t m) { M.mode = m; }
void mi2c_cfg_idle_lag(unsigned n) { M.idle_lag = n; }
void mi2c_cfg_foreign_active(bool on) { M.foreign_act = on; }
uint32_t mi2c_reg(uint32_t off) { return R(off); }
bool mi2c_bus_held(void) { return M.held && M.ours; }
unsigned mi2c_pending(void) { return M.q_n; }

static bool enabled_(void) { return (R(I2C_IC_ENABLE_OFFSET) & 1u) != 0u; }

uint32_t mi2c_raw(void)
{
    uint32_t r = M.raw;
    if (M.rx_n > (R(I2C_IC_RX_TL_OFFSET) & 0xffu)) r |= I2C_IC_INTR_STAT_R_RX_FULL_BITS;
    return r;
}

static uint32_t intr_stat_(void) { return mi2c_raw() & R(I2C_IC_INTR_MASK_OFFSET); }

static void flush_tx_(void) { M.st.tx_flushed += M.tx_n; M.tx_n = 0; M.tx_h = 0; }

void mi2c_raise_tx_abrt(void)
{
    flush_tx_();
    M.raw |= I2C_IC_INTR_STAT_R_TX_ABRT_BITS;
    R(I2C_IC_TX_ABRT_SOURCE_OFFSET) |= 1u << 15;   /* ABRT_SLVFLUSH_TXFIFO */
}

/* ---------------------------------------------------------------- driver side */
static bool step_(const sym_t *s);

void mi2c_cfg_midpass(unsigned slot, uint32_t off, unsigned nth, unsigned nsym)
{
    if (slot >= MI2C_MIDPASS_SLOTS || nth == 0u) { fprintf(stderr, "i2c_model: bad midpass slot\n"); abort(); }
    M.inj[slot].off = off;
    M.inj[slot].nth = nth;
    M.inj[slot].nsym = nsym;
    M.inj[slot].seen = 0u;
    M.inj[slot].fired = 0u;
    M.inj[slot].armed = true;
}

unsigned mi2c_midpass_fired(unsigned slot) { return slot < MI2C_MIDPASS_SLOTS ? M.inj[slot].fired : 0u; }

/* after the driver's register read: an armed slot counting reads of this register steps the next script
 * symbols at once, inside the driver's service pass (no ISR call; a stalling symbol stops it) */
static void midpass_(uint32_t off)
{
    for (unsigned i = 0; i < MI2C_MIDPASS_SLOTS; i++) {
        if (!M.inj[i].armed || M.inj[i].off != off || ++M.inj[i].seen != M.inj[i].nth) continue;
        M.inj[i].armed = false;
        for (unsigned k = 0; k < M.inj[i].nsym && M.q_n != 0u; k++) {
            if (!step_(&M.q[M.q_h])) break;
            M.q_h = (M.q_h + 1u) % QMAX;
            M.q_n--;
            M.inj[i].fired++;
        }
    }
}

static uint32_t rd_(uint32_t off);

uint32_t mock_i2c_rd(uint32_t off)
{
    const uint32_t v = rd_(off);
    midpass_(off);
    return v;
}

static uint32_t rd_(uint32_t off)
{
    switch (off) {
    case I2C_IC_DATA_CMD_OFFSET: {
        if (M.rx_n == 0u) { M.raw |= I2C_IC_INTR_STAT_R_RX_UNDER_BITS; return 0u; }
        uint16_t w = M.rxf[M.rx_h];
        M.rx_h = (M.rx_h + 1u) % FIFO;
        M.rx_n--;
        return w;
    }
    case I2C_IC_RXFLR_OFFSET: return M.rx_n;
    case I2C_IC_TXFLR_OFFSET: return M.tx_n;
    case I2C_IC_RAW_INTR_STAT_OFFSET: return mi2c_raw();
    case I2C_IC_INTR_STAT_OFFSET: return intr_stat_();
    case I2C_IC_CLR_INTR_OFFSET: M.raw &= ~(uint32_t)CLEARABLE; return 0u;
    case I2C_IC_CLR_RX_UNDER_OFFSET: M.raw &= ~(uint32_t)I2C_IC_INTR_STAT_R_RX_UNDER_BITS; return 0u;
    case I2C_IC_CLR_RX_OVER_OFFSET: M.raw &= ~(uint32_t)I2C_IC_INTR_STAT_R_RX_OVER_BITS; return 0u;
    case I2C_IC_CLR_TX_OVER_OFFSET: M.raw &= ~(uint32_t)I2C_IC_INTR_STAT_R_TX_OVER_BITS; return 0u;
    case I2C_IC_CLR_RD_REQ_OFFSET: M.raw &= ~(uint32_t)I2C_IC_INTR_STAT_R_RD_REQ_BITS; return 0u;
    case I2C_IC_CLR_TX_ABRT_OFFSET:
        M.raw &= ~(uint32_t)I2C_IC_INTR_STAT_R_TX_ABRT_BITS;
        R(I2C_IC_TX_ABRT_SOURCE_OFFSET) = 0u;
        return 0u;
    case I2C_IC_CLR_RX_DONE_OFFSET: M.raw &= ~(uint32_t)I2C_IC_INTR_STAT_R_RX_DONE_BITS; return 0u;
    case I2C_IC_CLR_ACTIVITY_OFFSET: M.raw &= ~(uint32_t)I2C_IC_INTR_STAT_R_ACTIVITY_BITS; return 0u;
    case I2C_IC_CLR_STOP_DET_OFFSET: M.raw &= ~(uint32_t)I2C_IC_INTR_STAT_R_STOP_DET_BITS; return 0u;
    case I2C_IC_CLR_START_DET_OFFSET: M.raw &= ~(uint32_t)I2C_IC_INTR_STAT_R_START_DET_BITS; return 0u;
    case I2C_IC_CLR_GEN_CALL_OFFSET: M.raw &= ~(uint32_t)I2C_IC_INTR_STAT_R_GEN_CALL_BITS; return 0u;
    case I2C_IC_CLR_RESTART_DET_OFFSET: M.raw &= ~(uint32_t)I2C_IC_INTR_STAT_R_RESTART_DET_BITS; return 0u;
    case I2C_IC_STATUS_OFFSET: {
        bool act = M.held && (M.ours || M.foreign_act);
        if (!act && M.idle_left != 0u) { M.idle_left--; act = true; }
        return act ? (I2C_IC_STATUS_SLV_ACTIVITY_BITS | 1u) : 0u;
    }
    default:
        if (off >= 0x100u || (off & 3u)) { fprintf(stderr, "i2c_model: bad read 0x%x\n", off); abort(); }
        return R(off);
    }
}

void mock_i2c_wr(uint32_t off, uint32_t v)
{
    if (off >= 0x100u || (off & 3u)) { fprintf(stderr, "i2c_model: bad write 0x%x\n", off); abort(); }
    switch (off) {
    case I2C_IC_DATA_CMD_OFFSET:
        if (M.raw & I2C_IC_INTR_STAT_R_TX_ABRT_BITS) return;   /* TX FIFO held flushed until CLR_TX_ABRT */
        if (v & 0x100u) { M.raw |= I2C_IC_INTR_STAT_R_TX_ABRT_BITS; return; }   /* read cmd in slave mode */
        if (M.tx_n >= FIFO) { M.raw |= I2C_IC_INTR_STAT_R_TX_OVER_BITS; return; }
        M.txf[(M.tx_h + M.tx_n) % FIFO] = (uint8_t)v;
        M.tx_n++;
        return;
    case I2C_IC_ENABLE_OFFSET:
        R(off) = v & 1u;
        if (!(v & 1u)) { M.rx_n = 0; M.rx_h = 0; M.tx_n = 0; M.tx_h = 0; M.raw = 0; M.rd_wait = false; }
        return;
    case I2C_IC_CON_OFFSET: case I2C_IC_SAR_OFFSET: case I2C_IC_RX_TL_OFFSET: case I2C_IC_FS_SPKLEN_OFFSET:
    case I2C_IC_SDA_HOLD_OFFSET: case I2C_IC_FS_SCL_HCNT_OFFSET: case I2C_IC_FS_SCL_LCNT_OFFSET:
    case I2C_IC_TX_TL_OFFSET: case I2C_IC_ACK_GENERAL_CALL_OFFSET:
        if (enabled_() && off != I2C_IC_TX_TL_OFFSET && off != I2C_IC_RX_TL_OFFSET) {
            fprintf(stderr, "i2c_model: write 0x%x while IC_ENABLE = 1 (ignored by the hardware)\n", off);
            abort();
        }
        R(off) = v;
        return;
    case I2C_IC_INTR_MASK_OFFSET:
        R(off) = v & 0x1fffu;
        return;
    default:
        fprintf(stderr, "i2c_model: unexpected write 0x%x\n", off);
        abort();
    }
}

void mock_i2c_setup_init(unsigned idx, uint32_t baud, uint8_t addr)
{
    M.st.init_calls++;
    M.st.init_idx = idx;
    M.st.init_baud = baud;
    M.st.init_addr = addr;
    /* i2c_init: disable, CON = fast | master | slave-disable | restart-en | tx-empty-ctrl; baudrate */
    mock_i2c_wr(I2C_IC_ENABLE_OFFSET, 0u);
    mock_i2c_wr(I2C_IC_CON_OFFSET, 0x4u | 0x1u | 0x40u | 0x20u | 0x100u);
    uint32_t period = (M.clk + baud / 2u) / baud, lcnt = period * 3u / 5u, hcnt = period - lcnt;
    mock_i2c_wr(I2C_IC_FS_SCL_HCNT_OFFSET, hcnt);
    mock_i2c_wr(I2C_IC_FS_SCL_LCNT_OFFSET, lcnt);
    mock_i2c_wr(I2C_IC_FS_SPKLEN_OFFSET, lcnt < 16u ? 1u : lcnt / 16u);
    mock_i2c_wr(I2C_IC_SDA_HOLD_OFFSET, M.clk * 3u / 10000000u + 1u);
    mock_i2c_wr(I2C_IC_ENABLE_OFFSET, 1u);
    /* i2c_set_slave_mode(.., true, addr) */
    mock_i2c_wr(I2C_IC_ENABLE_OFFSET, 0u);
    uint32_t con = R(I2C_IC_CON_OFFSET) & ~(uint32_t)(I2C_IC_CON_MASTER_MODE_BITS | I2C_IC_CON_IC_SLAVE_DISABLE_BITS);
    mock_i2c_wr(I2C_IC_CON_OFFSET, con | I2C_IC_CON_RX_FIFO_FULL_HLD_CTRL_BITS);
    mock_i2c_wr(I2C_IC_SAR_OFFSET, addr);
    mock_i2c_wr(I2C_IC_ENABLE_OFFSET, 1u);
}

uint32_t mock_i2c_clk_sys(void) { return M.clk; }

void mock_i2c_setup_pins(unsigned sda, unsigned scl, bool i2c)
{
    M.st.pin_sda = sda;
    M.st.pin_scl = scl;
    M.st.pins_i2c = i2c;
    M.st.pin_calls++;
}

void mock_i2c_setup_irq(void (*isr)(void), uint32_t prio, bool en)
{
    M.st.isr = isr;
    M.st.irq_prio = prio;
    M.st.irq_en = en;
}

/* ---------------------------------------------------------------- master side */
static void q_push_(sym_t s)
{
    if (M.q_n >= QMAX) { fprintf(stderr, "i2c_model: script full\n"); abort(); }
    M.q[(M.q_h + M.q_n) % QMAX] = s;
    M.q_n++;
}

void mi2c_q_start(uint8_t addr7, bool read) { q_push_((sym_t){ S_START, addr7, read, false, NULL }); }
void mi2c_q_byte(uint8_t b) { q_push_((sym_t){ S_BYTE, b, false, false, NULL }); }
void mi2c_q_stop(void) { q_push_((sym_t){ S_STOP, 0, false, false, NULL }); }
void mi2c_q_read(uint8_t *dst, unsigned n)
{
    for (unsigned i = 0; i < n; i++) q_push_((sym_t){ S_READ, 0, true, i + 1u == n, dst + i });
}

void mi2c_q_write(uint8_t addr7, const uint8_t *d, unsigned n, bool stop)
{
    mi2c_q_start(addr7, false);
    for (unsigned i = 0; i < n; i++) mi2c_q_byte(d[i]);
    if (stop) mi2c_q_stop();
}

void mi2c_q_reg_write(uint16_t reg, const uint8_t *d, unsigned n)
{
    mi2c_q_start(0x48u, false);
    mi2c_q_byte((uint8_t)(reg >> 8));
    mi2c_q_byte((uint8_t)reg);
    for (unsigned i = 0; i < n; i++) mi2c_q_byte(d[i]);
    mi2c_q_stop();
}

void mi2c_q_reg_read(uint16_t reg, uint8_t *dst, unsigned n)
{
    mi2c_q_start(0x48u, false);
    mi2c_q_byte((uint8_t)(reg >> 8));
    mi2c_q_byte((uint8_t)reg);
    mi2c_q_start(0x48u, true);
    mi2c_q_read(dst, n);
    mi2c_q_stop();
}

/* one bus symbol; false = the slave stretches SCL (the master waits) */
static bool step_(const sym_t *s)
{
    switch (s->k) {
    case S_START: {
        bool restart = M.held;
        if (!enabled_()) {
            if (s->v == (R(I2C_IC_SAR_OFFSET) & 0x7fu)) M.st.nacked++;
            M.held = true; M.ours = false;
            return true;
        }
        M.raw |= I2C_IC_INTR_STAT_R_START_DET_BITS;
        bool was_ours = M.held && M.ours;
        bool gc = s->v == 0u && !s->rd && (R(I2C_IC_ACK_GENERAL_CALL_OFFSET) & 1u);
        M.held = true;
        M.ours = s->v == (R(I2C_IC_SAR_OFFSET) & 0x7fu) || gc;
        if (gc) M.raw |= I2C_IC_INTR_STAT_R_GEN_CALL_BITS;
        if (M.ours) {
            if (restart && was_ours) M.raw |= I2C_IC_INTR_STAT_R_RESTART_DET_BITS;
            M.idle_left = 0;
            M.first = true;
            M.dir_rd = s->rd;
            if (s->rd && M.tx_n != 0u) mi2c_raise_tx_abrt();   /* stale TX data at a read command */
        }
        return true;
    }
    case S_BYTE:
        if (!M.held || !M.ours) return true;   /* another device's byte */
        if (M.dir_rd) { fprintf(stderr, "i2c_model: write byte in a read transaction\n"); abort(); }
        if (M.rx_n >= FIFO) {
            if (R(I2C_IC_CON_OFFSET) & I2C_IC_CON_RX_FIFO_FULL_HLD_CTRL_BITS) {
                if (!M.stall_rx) { M.st.stretch_rx++; M.stall_rx = true; }
                return false;
            }
            M.st.rx_lost++;
            M.raw |= I2C_IC_INTR_STAT_R_RX_OVER_BITS;
            M.first = false;
            return true;
        }
        M.stall_rx = false;
        M.rxf[(M.rx_h + M.rx_n) % FIFO] = (uint16_t)(s->v | (M.first ? I2C_IC_DATA_CMD_FIRST_DATA_BYTE_BITS : 0u));
        M.rx_n++;
        M.first = false;
        return true;
    case S_READ:
        if (!M.held || !M.ours) { *s->dst = 0xffu; return true; }
        if (!M.dir_rd) { fprintf(stderr, "i2c_model: read byte in a write transaction\n"); abort(); }
        if (M.tx_n != 0u) {
            *s->dst = M.txf[M.tx_h];
            M.tx_h = (M.tx_h + 1u) % FIFO;
            M.tx_n--;
            M.rd_wait = false;
            M.first = false;
            return true;
        }
        if (!M.rd_wait) {
            M.rd_wait = true;
            M.raw |= I2C_IC_INTR_STAT_R_RD_REQ_BITS;
            M.st.stretch_rd++;
        }
        return false;
    case S_STOP:
        if (!M.held) return true;
        if (M.ours) {
            M.raw |= I2C_IC_INTR_STAT_R_STOP_DET_BITS;
            M.idle_left = M.idle_lag;
            if (M.dir_rd && M.tx_n != 0u) flush_tx_();
        } else if (enabled_() && !(R(I2C_IC_CON_OFFSET) & I2C_IC_CON_STOP_DET_IFADDRESSED_BITS)) {
            M.raw |= I2C_IC_INTR_STAT_R_STOP_DET_BITS;
        }
        M.held = false;
        M.ours = false;
        M.dir_rd = false;
        M.rd_wait = false;
        return true;
    }
    return true;
}

static bool irq_live_(void) { return M.st.isr && M.st.irq_en && !M.blackout; }
unsigned mi2c_run(void);

/* the IRQ is level-triggered: the handler runs while INTR_STAT != 0 (bounded) */
static void deliver_(void)
{
    for (unsigned k = 0; k < 8u && irq_live_() && intr_stat_() != 0u; k++) {
        M.st.isr_calls++;
        M.st.isr();
    }
}

void mi2c_blackout(bool on)
{
    M.blackout = on;
    if (!on) (void)mi2c_run();   /* the IRQ is unmasked: the pending ISR runs, the master continues */
}

unsigned mi2c_run(void)
{
    unsigned stuck = 0;
    while (M.q_n != 0u) {
        const sym_t *s = &M.q[M.q_h];
        if (step_(s)) {
            M.q_h = (M.q_h + 1u) % QMAX;
            M.q_n--;
            stuck = 0;
            if (M.mode == MI2C_EAGER) deliver_();
            continue;
        }
        if (!irq_live_() || ++stuck > 3u) return M.q_n;   /* the master waits (SCL stretched) */
        deliver_();
    }
    deliver_();
    return 0u;
}

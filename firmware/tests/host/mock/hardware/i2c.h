/* SPDX-License-Identifier: MIT
 * Host mock of "hardware/i2c.h" (+ the hardware/regs/i2c.h names src/host/i2c_slave.c uses) for
 * tests/host/fwtest_i2c_slave.c and the M3-S3 e2e harness (docs/m3-design.md §12.2): a register model of
 * the RP2040 DW_apb_i2c block in slave mode (tests/host/i2c_model.c). Register offsets and bit values as
 * the pico-sdk hardware_regs header (RP2040 datasheet, I2C chapter). Modelled:
 *   - RX FIFO, 16 deep; IC_DATA_CMD reads pop it, FIRST_DATA_BYTE (bit 11) on the first data byte after
 *     every address phase; IC_RXFLR; RX_FULL = RXFLR > IC_RX_TL (level);
 *   - IC_CON.RX_FIFO_FULL_HLD_CTRL: a write byte with the FIFO full stalls the master (SCL stretched)
 *     until the FIFO drains; without it the byte is lost and RX_OVER is raised;
 *   - RD_REQ: a master read of a byte with the TX FIFO empty raises RD_REQ (sticky until IC_CLR_RD_REQ)
 *     and stalls the master until the slave writes IC_DATA_CMD; at the end of a read, bytes left in the
 *     TX FIFO are flushed with TX_ABRT (the slave flush abort);
 *   - START_DET (any START / repeated START on the bus, also for another address), RESTART_DET (a
 *     repeated START of our transaction), STOP_DET (only addressed transactions when
 *     IC_CON.STOP_DET_IFADDRESSED is set, every STOP otherwise): sticky, cleared by their IC_CLR_* read;
 *     IC_CLR_INTR clears them all; IC_INTR_STAT = raw & IC_INTR_MASK;
 *   - IC_STATUS.SLV_ACTIVITY: 1 from our address phase to the STOP, then still 1 for `idle_lag` IC_STATUS
 *     reads (the FSM settling; mi2c_cfg_idle_lag); optionally also 1 during ANOTHER device's transaction
 *     (mi2c_cfg_foreign_active: the pessimistic reading of the datasheet, whose slave FSM may leave IDLE
 *     at any START to receive the address);
 *   - IC_ACK_GENERAL_CALL: a general-call write (address 0) is received only when 1;
 *   - IC_ENABLE = 0 flushes both FIFOs and clears the raw interrupts.
 * The master side is a script of bus symbols (mi2c_*) run by mi2c_run(): it advances as far as the slave
 * lets it and calls the registered IRQ handler (the driver's ISR) when INTR_STAT != 0 and the IRQ is
 * enabled and not blacked out -- after every symbol (MI2C_EAGER, an ISR that is never late) or only
 * when the master stalls or the script ends (MI2C_LAZY: an ISR that runs late, so events coalesce). */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "pico.h"

#define I2C_IC_CON_OFFSET                     0x00u
#define I2C_IC_CON_RX_FIFO_FULL_HLD_CTRL_BITS 0x200u
#define I2C_IC_CON_STOP_DET_IFADDRESSED_BITS  0x080u
#define I2C_IC_CON_IC_SLAVE_DISABLE_BITS      0x040u
#define I2C_IC_CON_IC_RESTART_EN_BITS         0x020u
#define I2C_IC_CON_SPEED_BITS                 0x006u
#define I2C_IC_CON_MASTER_MODE_BITS           0x001u
#define I2C_IC_SAR_OFFSET                     0x08u
#define I2C_IC_DATA_CMD_OFFSET                0x10u
#define I2C_IC_DATA_CMD_FIRST_DATA_BYTE_BITS  0x800u
#define I2C_IC_DATA_CMD_DAT_BITS              0x0ffu
#define I2C_IC_FS_SCL_HCNT_OFFSET             0x1cu
#define I2C_IC_FS_SCL_LCNT_OFFSET             0x20u
#define I2C_IC_INTR_STAT_OFFSET               0x2cu
#define I2C_IC_INTR_MASK_OFFSET               0x30u
#define I2C_IC_RAW_INTR_STAT_OFFSET           0x34u
#define I2C_IC_RX_TL_OFFSET                   0x38u
#define I2C_IC_TX_TL_OFFSET                   0x3cu
#define I2C_IC_CLR_INTR_OFFSET                0x40u
#define I2C_IC_CLR_RX_UNDER_OFFSET            0x44u
#define I2C_IC_CLR_RX_OVER_OFFSET             0x48u
#define I2C_IC_CLR_TX_OVER_OFFSET             0x4cu
#define I2C_IC_CLR_RD_REQ_OFFSET              0x50u
#define I2C_IC_CLR_TX_ABRT_OFFSET             0x54u
#define I2C_IC_CLR_RX_DONE_OFFSET             0x58u
#define I2C_IC_CLR_ACTIVITY_OFFSET            0x5cu
#define I2C_IC_CLR_STOP_DET_OFFSET            0x60u
#define I2C_IC_CLR_START_DET_OFFSET           0x64u
#define I2C_IC_CLR_GEN_CALL_OFFSET            0x68u
#define I2C_IC_ENABLE_OFFSET                  0x6cu
#define I2C_IC_STATUS_OFFSET                  0x70u
#define I2C_IC_STATUS_SLV_ACTIVITY_BITS       0x40u
#define I2C_IC_TXFLR_OFFSET                   0x74u
#define I2C_IC_RXFLR_OFFSET                   0x78u
#define I2C_IC_SDA_HOLD_OFFSET                0x7cu
#define I2C_IC_TX_ABRT_SOURCE_OFFSET          0x80u
#define I2C_IC_ACK_GENERAL_CALL_OFFSET        0x98u
#define I2C_IC_FS_SPKLEN_OFFSET               0xa0u
#define I2C_IC_CLR_RESTART_DET_OFFSET         0xa8u

#define I2C_IC_INTR_STAT_R_RX_UNDER_BITS    0x0001u
#define I2C_IC_INTR_STAT_R_RX_OVER_BITS     0x0002u
#define I2C_IC_INTR_STAT_R_RX_FULL_BITS     0x0004u
#define I2C_IC_INTR_STAT_R_TX_OVER_BITS     0x0008u
#define I2C_IC_INTR_STAT_R_TX_EMPTY_BITS    0x0010u
#define I2C_IC_INTR_STAT_R_RD_REQ_BITS      0x0020u
#define I2C_IC_INTR_STAT_R_TX_ABRT_BITS     0x0040u
#define I2C_IC_INTR_STAT_R_RX_DONE_BITS     0x0080u
#define I2C_IC_INTR_STAT_R_ACTIVITY_BITS    0x0100u
#define I2C_IC_INTR_STAT_R_STOP_DET_BITS    0x0200u
#define I2C_IC_INTR_STAT_R_START_DET_BITS   0x0400u
#define I2C_IC_INTR_STAT_R_GEN_CALL_BITS    0x0800u
#define I2C_IC_INTR_STAT_R_RESTART_DET_BITS 0x1000u
#define I2C_IC_INTR_MASK_M_RX_OVER_BITS     0x0002u
#define I2C_IC_INTR_MASK_M_RX_FULL_BITS     0x0004u
#define I2C_IC_INTR_MASK_M_RD_REQ_BITS      0x0020u
#define I2C_IC_INTR_MASK_M_TX_ABRT_BITS     0x0040u
#define I2C_IC_INTR_MASK_M_STOP_DET_BITS    0x0200u
#define I2C_IC_INTR_MASK_M_START_DET_BITS   0x0400u
#define I2C_IC_INTR_MASK_M_RESTART_DET_BITS 0x1000u

/* ---- the driver's side (src/host/i2c_slave.c, host build) */
uint32_t mock_i2c_rd(uint32_t off);
void mock_i2c_wr(uint32_t off, uint32_t v);
/* i2c_init(i2cN, baud) + i2c_set_slave_mode(i2cN, true, addr) as the SDK does them: IC_CON fast-mode
 * slave with RESTART_EN and RX_FIFO_FULL_HLD_CTRL, SAR = addr, SCL counts / SDA hold / FS_SPKLEN from
 * clk_sys, IC_ENABLE = 1. */
void mock_i2c_setup_init(unsigned idx, uint32_t baud, uint8_t addr);
uint32_t mock_i2c_clk_sys(void);                     /* clock_get_hz(clk_sys) */
void mock_i2c_setup_pins(unsigned sda, unsigned scl, bool i2c);   /* funcsel I2C + pull-ups / SIO */
void mock_i2c_setup_irq(void (*isr)(void), uint32_t prio, bool en);

/* ---- the test's side */
typedef enum { MI2C_EAGER = 0, MI2C_LAZY = 1 } mi2c_isr_mode_t;
typedef struct {
    unsigned init_calls, init_idx; uint32_t init_baud; uint8_t init_addr;
    unsigned pin_sda, pin_scl; bool pins_i2c; unsigned pin_calls;
    void (*isr)(void); uint32_t irq_prio; bool irq_en;
    unsigned isr_calls;            /* ISR invocations by the model */
    unsigned stretch_rx;           /* master stalls on a full RX FIFO (SCL stretched) */
    unsigned stretch_rd;           /* master stalls on RD_REQ */
    unsigned rx_lost;              /* write bytes lost (no hold, FIFO full) */
    unsigned tx_flushed;           /* TX bytes flushed with TX_ABRT at the end of a read */
    unsigned nacked;               /* transactions to our address that were not ACKed (disabled) */
} mi2c_stats_t;

void mi2c_reset(uint32_t clk_sys_hz);                 /* model + script + stats; registers at reset */
void mi2c_cfg_isr_mode(mi2c_isr_mode_t m);
void mi2c_cfg_idle_lag(unsigned status_reads);        /* SLV_ACTIVITY stays 1 that many reads after STOP */
void mi2c_cfg_foreign_active(bool on);                /* SLV_ACTIVITY 1 during another device's transaction */
void mi2c_blackout(bool on);                          /* true: the ISR is never called (IRQ masked);
                                                         false: runs the pending ISR and the script */
/* script: queue bus symbols; nothing happens before mi2c_run() */
void mi2c_q_start(uint8_t addr7, bool read);          /* START, or repeated START if the bus is held */
void mi2c_q_byte(uint8_t b);                          /* master write byte */
void mi2c_q_read(uint8_t *dst, unsigned n);           /* n master read bytes (the last one NACKed) */
void mi2c_q_stop(void);
/* convenience: START addr W, bytes, [STOP] / START addr W AH AL, RESTART R, n bytes, STOP */
void mi2c_q_write(uint8_t addr7, const uint8_t *d, unsigned n, bool stop);
void mi2c_q_reg_write(uint16_t reg, const uint8_t *d, unsigned n);
void mi2c_q_reg_read(uint16_t reg, uint8_t *dst, unsigned n);
/* advance the script as far as the slave lets it; returns the number of symbols still queued (0 = done) */
unsigned mi2c_run(void);
unsigned mi2c_pending(void);
bool mi2c_bus_held(void);                             /* a transaction of ours is between START and STOP */
const mi2c_stats_t *mi2c_stats(void);
uint32_t mi2c_reg(uint32_t off);                      /* peek without side effects */
uint32_t mi2c_raw(void);                              /* raw interrupt bits incl. RX_FULL */
void mi2c_raise_tx_abrt(void);                        /* inject a TX_ABRT */
/* mid-pass injection (docs/m3-design.md §15.10, review fixes): right after the driver's nth read (1-based,
 * counted from this call) of register `off` returns, the model steps the next `nsym` queued symbols at
 * once -- no ISR call, the driver is inside a service pass -- so a byte, START or STOP lands between two
 * register reads of one pass (the IC_STATUS idle spin, between IC_INTR_STAT and the step 1 drain, between
 * the loop's last IC_RXFLR read and the deferred-STOP check). One-shot per slot; mi2c_reset disarms all.
 * A symbol the slave stalls on ends the injection (mi2c_run continues from there). */
#define MI2C_MIDPASS_SLOTS 4u
void mi2c_cfg_midpass(unsigned slot, uint32_t off, unsigned nth, unsigned nsym);
unsigned mi2c_midpass_fired(unsigned slot);           /* symbols that slot stepped */

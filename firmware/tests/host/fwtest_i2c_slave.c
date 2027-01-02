// SPDX-License-Identifier: MIT
/* fwtest_i2c_slave (docs/m3-design.md §5.10, §12.2; M3-S3): the REAL I2C slave driver
 * (src/host/i2c_slave.c) on the DW_apb_i2c register model (tests/host/i2c_model.c behind
 * mock/hardware/i2c.h), bound by the REAL core1 init (rf_core1.c, rf_hook_i2c_init) to the REAL regmap,
 * with the REAL dispatcher (rf_dispatch.c) and status slot (rf_status.c) behind it. Mocked: the RF layer
 * (rf_reader_field / rf_reader_xfer record what they are given and answer an ATQA), the personality
 * runtime, the flash park (rf_flash_park_set_service captures the service the driver registers) and the
 * other slices' hooks. Single thread: per virtual ms one dispatcher iteration, one core1 tick + step; the
 * model calls the driver's ISR synchronously while the bus master advances (MI2C_EAGER: after every bus
 * symbol, an ISR that is never late; MI2C_LAZY: only when the master stalls or the script ends, so
 * events coalesce).
 *
 * Proves (§12.2 list first):
 *   1. coalesced START + data + STOP in one ISR call: the write is committed and triggers;
 *   2. RESTART reads (write AH AL, repeated START, read) and current-address reads; read index 0 per
 *      START / RESTART; foreign-address traffic and a general call change nothing;
 *   3. stretch with RX full: a 24-byte data-port write during a blackout stalls the master at byte 17
 *      (RX FIFO 16, IC_CON.RX_FIFO_FULL_HLD_CTRL), no byte is lost, the frame arrives whole;
 *   4. two writes + one read queued during a 448 ms blackout (a flash op with RF_APP_FLASH_PARK = 0,
 *      core1 locked out): both writes committed, in bus order, the read served after them (it sees the
 *      second write); BUSY seen by the read;
 *   5. BUSY (pin and bit 0x8000) rises at the first data byte of a trigger write, before the STOP; not
 *      at AH / AL, not for a non-trigger write;
 *   6. seq-based BUSY: "RFOn = 1, then data" -- BUSY stays high (polled over the bus every ms and from
 *      inside the XFER) until the XFER completes; a data write right after BUSY drops is accepted (not
 *      dropped) and runs;
 *   7. the sticky-STOP rule (§15.3/§15.6 driver note): a STOP_DET that arrives with the next write
 *      already on the bus commits nothing early (stale_stops), the next write commits at its own STOP;
 *      with a slow FSM (SLV_ACTIVITY still 1 after RF_I2C_IDLE_SPIN polls) the open write is committed by
 *      the next transaction (FIRST_DATA_BYTE or RD_REQ) or, with no traffic, by the deferred STOP check
 *      of the core1 thread (rf_hook_i2c_poll) once the FSM is idle; a STOP followed at once by ANOTHER
 *      device's transaction (FSM active for it) is committed when that transaction ends (its STOP_DET,
 *      IFADDRESSED 0), with no event of ours (a host waiting on the BUSY pin would otherwise wait for
 *      ever); a write of ours ended by a repeated START to another address (W@0x48 .. Sr W/R@0x50 .. P)
 *      is committed at the transfer's STOP; foreign STOPs keep the read pointer;
 *   8. TX_ABRT pending at an RD_REQ is cleared before the answer is written (the block ignores
 *      IC_DATA_CMD writes while TX_ABRT is set): the read completes; noted in the log;
 *   9. the park service: registered at init (before the IRQ is enabled), serves writes and reads with the
 *      IRQ blacked out (as the park loop calls it); removed by rf_i2c_slave_disable, after which the
 *      block NACKs and the pins are SIO again;
 *  10. setup: instance / pins from rf_board on both boards (Pico GP10 / GP27, Zero GP6 / GP15, I2C1),
 *      address 0x48, IRQ priority 0x40, IC_CON hold, STOP_DET_IFADDRESSED 0, general call off, RX_TL 0,
 *      the interrupt mask, FS_SPKLEN = the SDK value; rf_i2c_timing: 91 ns at 339 MHz, 88 ns at
 *      135.6 MHz (bench B5); I2C init after the host init (§2.5 order);
 *  11. every case in both ISR modes (eager / lazy) where the timing differs;
 *  13. (S3 + S4 merge, §15.12) the FR-HOST-1 I2C lock signal: host_link_i2c_note once per service call
 *      that committed a trigger (Mode / Shortcut / RFOn / data port / SettingsCtl, an EpWrite-covering
 *      block), also through an implicit commit (next FIRST_DATA_BYTE, RD_REQ), the deferred STOP of the
 *      core1 thread and a park pass; never for a plain NFCStatus clear, a non-actionable register write
 *      (TagAddr), a read, a refused data-port write (tx_hold) or a PN532 tunnel commit (rm_commit_at),
 *      nor after rf_hook_i2c_disable (= rf_i2c_slave_disable: IRQ off, pins SIO, park service gone); a
 *      disable with a trigger write open (early BUSY up) abandons it and BUSY drops;
 *  12. bus events inside a service pass (mi2c_cfg_midpass, review fix; eager mode): the last data byte
 *      and STOP of a write arriving during the IC_STATUS idle spin (the second drain collects it), the
 *      same arriving between the loop's last IC_RXFLR read and the deferred-STOP check (no late commit
 *      with a byte in the FIFO), the next write's START + AH arriving while a read's STOP_DET is handled
 *      (the read-STOP branch keeps phase 1).
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pico/stdlib.h"
#include "pico/flash.h"
#include "hardware/i2c.h"

#include "rf_app_cfg.h"
#include "rf_app_hooks.h"
#include "rf_board.h"
#include "rf_dispatch.h"
#include "rf_core1.h"
#include "rf_status.h"
#include "rf_mailbox.h"
#include "rf_log.h"
#include "rf_pers.h"
#include "rf_reader.h"
#include "rf_settings.h"
#include "rf_flash_park.h"
#include "nfcstatus.h"
#include "regmap.h"
#include "i2c_slave.h"
#include "hal/rf_leds.h"

int g_irq_depth, g_irq_errors;   /* hardware/sync.h mock */

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 80) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

/* ---------------------------------------------------------------- clock / core hooks */
static uint64_t g_now = 1000u;
uint32_t time_us_32(void) { return (uint32_t)g_now; }
uint64_t time_us_64(void) { return g_now; }
void busy_wait_us_32(uint32_t us) { g_now += us; }
bool rf_dispatch_host_alarm_armed(void) { return false; }
void rf_dispatch_host_wfe(void) {}
void rf_core1_host_wfe(void) {}
void rf_core1_host_feed(void) {}
volatile bool rf_core1_host_stop;

/* ---------------------------------------------------------------- flash park stand-in */
static void (*g_park_svc)(void);
static unsigned g_park_set_calls;
static bool g_svc_before_irq;          /* the service was registered while the IRQ was still off */
void rf_flash_park_set_service(void (*svc)(void))
{
    g_park_set_calls++;
    g_park_svc = svc;
    if (svc != (void (*)(void))0) g_svc_before_irq = !mi2c_stats()->irq_en;
}

/* ---------------------------------------------------------------- RF layer / personality mocks */
static unsigned g_field_on_calls, g_xfer_calls;
static bool g_field_on;
static uint8_t g_xfer_tx[8];
static uint16_t g_xfer_tx_len;
static uint8_t g_xfer_lastbits;
static void (*g_in_xfer)(void);       /* runs inside the XFER (core1's ISR keeps serving the bus) */
void rf_reader_defer_probes(bool defer) { (void)defer; }
void rf_reader_set_cancel(bool (*cancel)(void)) { (void)cancel; }
rf_status_t rf_reader_field(rf_rd_proto_t p, bool on)
{
    (void)p;
    if (on) g_field_on_calls++;
    g_field_on = on;
    return RF_OK;
}
rf_status_t rf_reader_xfer(const rf_xfer_job_t *j, rf_xfer_out_t *o)
{
    g_xfer_calls++;
    g_xfer_tx_len = j->tx_len;
    g_xfer_lastbits = j->tx_last_bits;
    memcpy(g_xfer_tx, j->tx, j->tx_len < sizeof g_xfer_tx ? j->tx_len : sizeof g_xfer_tx);
    if (g_in_xfer) g_in_xfer();
    g_now += 3000u;
    memset(o, 0, sizeof *o);
    o->st = RF_OK;
    j->rx[0] = 0x44u;
    j->rx[1] = 0x00u;
    o->rx_len = 2u;
    o->rx_bytes = 2u;
    return RF_OK;
}
void rf_field_off(void) { g_field_on = false; }
void rf_load_off(void) {}
rf_status_t rf_pers_start(const rf_pers_desc_t *d, const uint8_t *img, uint32_t len)
{
    (void)d; (void)img; (void)len;
    return RF_OK;
}
rf_status_t rf_pers_run(uint32_t chunk_us, rf_pers_stats_t *acc) { (void)chunk_us; (void)acc; return RF_OK; }
void rf_pers_stop(void) {}
rf_status_t rf_pers_resume(void) { return RF_OK; }
uint32_t rf_pers_export(uint8_t *img, uint32_t max) { (void)img; (void)max; return 0u; }
rf_pers_kind_t rf_pers_loaded(void) { return RF_PERS_NONE; }
bool rf_pers_running(void) { return false; }
void rf_pers_set_cal_cancel(bool (*cancel)(void)) { (void)cancel; }
void rf_leds_set_speed(uint8_t percent) { (void)percent; }
void rf_leds_effect(rf_led_effect_t effect, uint8_t r, uint8_t g, uint8_t b)
{
    (void)effect; (void)r; (void)g; (void)b;
}
void rf_leds_selftest_start(void) {}
void rf_leds_brightness(uint8_t level) { (void)level; }
bool rf_leds_step(uint32_t now_us) { (void)now_us; return false; }

/* ---------------------------------------------------------------- hooks of the other slices */
static void (*g_in_flash_op)(void);   /* runs inside a flash op (core1 locked out: RF_APP_FLASH_PARK = 0) */
static unsigned g_flash_ops;
int32_t rf_hook_flash_op(const rf_req_t *rq, uint16_t *nfc_status)
{
    (void)rq;
    g_flash_ops++;
    if (g_in_flash_op) g_in_flash_op();
    *nfc_status = RM_ST_DONE;
    return (int32_t)RF_RC_OK;
}
bool rf_hook_slot_read(uint32_t tag_addr, uint8_t *dst, uint32_t len, bool *torn)
{
    (void)tag_addr;
    memset(dst, 0, len);
    *torn = false;
    return true;
}
bool rf_hook_flash_allowed(uint32_t now_ms) { (void)now_ms; return true; }
bool rf_hook_file_read(const rf_pers_desc_t *d, uint32_t tag_addr, uint8_t *dst, uint32_t len)
{
    (void)d; (void)tag_addr; (void)dst; (void)len;
    return false;
}
int32_t rf_hook_mf1_exec(rf_mf1_job_t *j, uint16_t *nfc_status, uint16_t *rx_len)
{
    (void)j; *nfc_status = RM_ST_NOTEXEC; *rx_len = 0u;
    return (int32_t)RF_RC_OK;
}
const void *rf_hook_pn532_be(void **ctx) { *ctx = (void *)0; return (const void *)0; }
int32_t rf_hook_sniff_start(const rf_req_t *rq) { (void)rq; return (int32_t)RF_RC_REJECTED; }
void rf_hook_sniff_stop(void) {}
bool rf_hook_sniff_active(void) { return false; }
void rf_hook_sniff_step(uint32_t chunk_us) { (void)chunk_us; }
uint32_t rf_hook_stats_c0(void *dst, uint32_t max) { (void)dst; (void)max; return 0u; }   /* M3-S7c /stats (rf_stats_c0.c in the app) */
void rf_hook_core1_park_init(void) {}
bool rf_hook_settings_read(void *out) { (void)out; return false; }
static unsigned g_order, g_host_init_at, g_usb_init_at;
static bool g_i2c_before_host;
void rf_hook_host_init(const void *settings)
{
    (void)settings;
    g_host_init_at = ++g_order;
    g_i2c_before_host = mi2c_stats()->init_calls != 0u;   /* host_link's pin detection must come first */
}
void rf_hook_host_poll(uint32_t now_us) { (void)now_us; }
bool rf_hook_host_rsp(const rf_rsp_t *rs) { (void)rs; return true; }
bool rf_hook_cdc_rsp(const rf_rsp_t *rs) { (void)rs; return true; }   /* M3-S5 (usb_app in the app) */
uint32_t rf_hook_log_sink(const uint8_t *b, uint32_t n) { (void)b; return n; }
bool rf_hook_log_sink_on(void) { return true; }   /* M3-S4 hook (S3 + S4 merge) */
/* M3-S4 host_link_i2c_note (host_link.c, SRAM): the driver's FR-HOST-1 I2C lock signal (S3 + S4 merge) */
static unsigned g_host_notes;
void host_link_i2c_note(void) { g_host_notes++; }
void rf_hook_usb_init(void) { g_usb_init_at = ++g_order; }
void rf_hook_usb_task(void) {}

/* ---------------------------------------------------------------- harness */
static void run(unsigned ms)
{
    for (unsigned i = 0; i < ms; i++) {
        (void)rf_dispatch_iter();
        rf_core1_tick();
        (void)rf_core1_step((uint32_t)g_now);
        g_now += 1000u;
    }
}

static void power_on(rf_board_id_t board, uint32_t clk, mi2c_isr_mode_t mode)
{
    rf_board_select(board, RF_BOARD_SRC_FORCED);
    mi2c_reset(clk);
    mi2c_cfg_isr_mode(mode);
    g_park_svc = (void (*)(void))0;
    g_in_xfer = (void (*)(void))0;
    g_in_flash_op = (void (*)(void))0;
    g_order = g_host_init_at = g_usb_init_at = 0u;
    g_host_notes = 0u;
    rf_mb_init();
    rf_status_init(-1);
    rf_log_reset();
    rf_dispatch_init();
    rf_core1_boot_args.settings = (const rf_settings_t *)0;
    rf_core1_boot_args.usb_serial = "0011223344556677";
    rf_hook_core1_park_init();
    rf_core1_init();
    run(5u);
}

static rm_t *rm(void) { return rf_core1_rm(); }
static uint32_t rm_pending(void) { return (uint8_t)(rm()->txq_head - rm()->txq_tail); }
static const rm_txn_t *rm_q(unsigned i) { return &rm()->txq[(uint8_t)(rm()->txq_tail + i) & (RM_TXQ_DEPTH - 1u)]; }

/* bus helpers: queue and run the master; return what is still queued (0 = done) */
static unsigned bus_w(uint16_t reg, const uint8_t *d, unsigned n)
{
    mi2c_q_reg_write(reg, d, n);
    return mi2c_run();
}
static unsigned bus_w16(uint16_t reg, uint16_t v)
{
    const uint8_t b[2] = { (uint8_t)v, (uint8_t)(v >> 8) };
    return bus_w(reg, b, 2u);
}
static unsigned bus_w8(uint16_t reg, uint8_t v) { return bus_w(reg, &v, 1u); }
static unsigned bus_r(uint16_t reg, uint8_t *d, unsigned n)
{
    mi2c_q_reg_read(reg, d, n);
    return mi2c_run();
}
static uint16_t bus_r16(uint16_t reg)
{
    uint8_t b[2] = { 0xEEu, 0xEEu };
    CHECK(bus_r(reg, b, 2u) == 0u, "read %04x completed", reg);
    return (uint16_t)(b[0] | (b[1] << 8));
}
static uint16_t status_bus(void) { return bus_r16(RM_A_NFCSTATUS); }

static const char *mode_name(mi2c_isr_mode_t m) { return m == MI2C_LAZY ? "lazy" : "eager"; }

/* ================================================================ 10. setup */
static void test_setup(void)
{
    static const struct { rf_board_id_t b; unsigned sda, scl; } boards[] = {
        { RF_BOARD_PICO, 10u, 27u }, { RF_BOARD_ZERO, 6u, 15u },
    };
    for (unsigned k = 0; k < 2u; k++) {
        power_on(boards[k].b, 339000000u, MI2C_EAGER);
        const mi2c_stats_t *s = mi2c_stats();
        CHECK(s->init_calls == 1u && s->init_idx == 1u && s->init_idx == rf_board_table[boards[k].b].i2c_index &&
              s->init_baud == 400000u && s->init_addr == 0x48u, "board %u: i2c1 at 400 kHz, address 0x48", k);
        CHECK(s->pin_sda == boards[k].sda && s->pin_scl == boards[k].scl && s->pins_i2c &&
              s->pin_sda == rf_board_table[boards[k].b].i2c_sda && s->pin_scl == rf_board_table[boards[k].b].i2c_scl,
              "board %u: pins GP%u / GP%u from rf_board (got %u / %u)", k, boards[k].sda, boards[k].scl,
              s->pin_sda, s->pin_scl);
        CHECK(s->isr == rf_i2c_slave_isr && s->irq_en && s->irq_prio == 0x40u, "IRQ: handler, enabled, priority 0x40");
        CHECK(g_park_svc == rf_i2c_slave_service && g_svc_before_irq, "park service registered before the IRQ");
        const uint32_t con = mi2c_reg(I2C_IC_CON_OFFSET);
        CHECK((con & I2C_IC_CON_RX_FIFO_FULL_HLD_CTRL_BITS) && !(con & I2C_IC_CON_STOP_DET_IFADDRESSED_BITS) &&
              !(con & I2C_IC_CON_MASTER_MODE_BITS) && !(con & I2C_IC_CON_IC_SLAVE_DISABLE_BITS),
              "IC_CON: slave, hold, STOP_DET_IFADDRESSED 0 (%03x)", con);
        CHECK(mi2c_reg(I2C_IC_SAR_OFFSET) == 0x48u && mi2c_reg(I2C_IC_ACK_GENERAL_CALL_OFFSET) == 0u &&
              mi2c_reg(I2C_IC_RX_TL_OFFSET) == 0u && mi2c_reg(I2C_IC_ENABLE_OFFSET) == 1u,
              "SAR 0x48, general call off, RX_TL 0, enabled");
        CHECK(mi2c_reg(I2C_IC_INTR_MASK_OFFSET) == (I2C_IC_INTR_MASK_M_RX_FULL_BITS | I2C_IC_INTR_MASK_M_RD_REQ_BITS |
              I2C_IC_INTR_MASK_M_START_DET_BITS | I2C_IC_INTR_MASK_M_RESTART_DET_BITS | I2C_IC_INTR_MASK_M_STOP_DET_BITS |
              I2C_IC_INTR_MASK_M_TX_ABRT_BITS | I2C_IC_INTR_MASK_M_RX_OVER_BITS), "interrupt mask %04x",
              mi2c_reg(I2C_IC_INTR_MASK_OFFSET));
        CHECK(mi2c_reg(I2C_IC_FS_SPKLEN_OFFSET) == 31u, "FS_SPKLEN 31 at 339 MHz (%u)", mi2c_reg(I2C_IC_FS_SPKLEN_OFFSET));
        CHECK(g_host_init_at != 0u && !g_i2c_before_host && s->init_calls == 1u && g_usb_init_at > g_host_init_at,
              "I2C init after the host init (§2.5)");
    }
    power_on(RF_BOARD_PICO, 135600000u, MI2C_EAGER);
    CHECK(mi2c_reg(I2C_IC_FS_SPKLEN_OFFSET) == 12u, "FS_SPKLEN 12 at 135.6 MHz (%u)", mi2c_reg(I2C_IC_FS_SPKLEN_OFFSET));
    rf_i2c_timing_t t;
    rf_i2c_timing(339000000u, 400000u, &t);
    CHECK(t.period == 848u && t.lcnt == 508u && t.hcnt == 340u && t.spklen == 31u && t.spike_ns == 91u &&
          t.sda_hold == 102u, "timing 339 MHz: lcnt %u spklen %u = %u ns, hold %u", t.lcnt, t.spklen, t.spike_ns,
          t.sda_hold);
    rf_i2c_timing(135600000u, 400000u, &t);
    CHECK(t.lcnt == 203u && t.spklen == 12u && t.spike_ns == 88u && t.sda_hold == 41u,
          "timing 135.6 MHz: lcnt %u spklen %u = %u ns", t.lcnt, t.spklen, t.spike_ns);
    rf_i2c_timing(12000000u, 400000u, &t);
    CHECK(t.lcnt == 18u && t.spklen == 1u, "a slow clk_sys: spklen at least 1");
    rf_i2c_timing(8000000u, 400000u, &t);
    CHECK(t.lcnt == 12u && t.spklen == 1u, "lcnt < 16: spklen 1");
}

/* ================================================================ 1. coalesced START + data + STOP */
static void test_coalesced(void)
{
    power_on(RF_BOARD_PICO, 339000000u, MI2C_LAZY);
    const unsigned isr0 = mi2c_stats()->isr_calls;
    CHECK(bus_w16(RM_A_MODE, RM_MODE_READER) == 0u, "write done");
    CHECK(mi2c_stats()->isr_calls == isr0 + 1u, "one ISR call for START + AH AL d0 d1 + STOP (%u)",
          mi2c_stats()->isr_calls - isr0);
    CHECK(rm_pending() == 1u && rm_q(0)->start == RM_A_MODE && rm_q(0)->len == 2u &&
          rm_q(0)->first_val == RM_MODE_READER, "committed: Mode 0x0100, 2 bytes");
    CHECK(rm()->phase == 0u && rf_status_host_pin == 1, "phase idle, BUSY high until decoded");
    run(3u);
    CHECK(rm_pending() == 0u && rf_status_host_pin == 0 && bus_r16(RM_A_MODE) == RM_MODE_READER, "decoded, BUSY low");
    /* data port: AH AL + 3 data bytes, one ISR call, the whole frame */
    const uint8_t d[3] = { 0x93u, 0x20u, 0x55u };
    CHECK(bus_w16(RM_A_RFCONFIG, 0x0101u) == 0u && bus_w8(RM_A_RFON, 1u) == 0u, "RFConfig, RFOn");
    run(3u);
    CHECK(g_field_on, "field on");
    const unsigned isr1 = mi2c_stats()->isr_calls;
    CHECK(bus_w(RM_A_DATA, d, 3u) == 0u && mi2c_stats()->isr_calls == isr1 + 1u, "data write, one ISR call");
    run(5u);
    CHECK(g_xfer_calls >= 1u && g_xfer_tx_len == 3u && memcmp(g_xfer_tx, d, 3) == 0, "XFER got the 3 bytes");
}

/* ================================================================ 2. RESTART / current-address reads */
static void test_reads(mi2c_isr_mode_t mode)
{
    power_on(RF_BOARD_PICO, 339000000u, mode);
    uint8_t b[6];
    memset(b, 0xEE, sizeof b);
    CHECK(bus_r(RM_A_HWVER, b, 4u) == 0u && b[0] == 0x23u && b[1] == 0x61u && b[2] == 0x30u && b[3] == 0x69u,
          "%s: RESTART read 0x0000: HW 0x6123 FW 0x6930 (%02x %02x %02x %02x)", mode_name(mode), b[0], b[1], b[2], b[3]);
    CHECK(mi2c_stats()->stretch_rd >= 4u, "%s: every read byte waited for RD_REQ", mode_name(mode));
    /* current-address read: START R without an address phase reads from the last address, index 0 */
    memset(b, 0xEE, sizeof b);
    mi2c_q_start(0x48u, true);
    mi2c_q_read(b, 2u);
    mi2c_q_stop();
    CHECK(mi2c_run() == 0u && b[0] == 0x23u && b[1] == 0x61u, "%s: current-address read restarts at index 0",
          mode_name(mode));
    /* a read of Mode after a write, then a foreign-address write and a general call: nothing changes */
    CHECK(bus_w16(RM_A_TAGADDR, 0x0123u) == 0u, "TagAddr write");
    const uint8_t foreign[4] = { 0x00u, 0x06u, 0xAAu, 0xBBu };
    mi2c_q_write(0x50u, foreign, 4u, true);
    mi2c_q_write(0x00u, foreign, 4u, true);
    CHECK(mi2c_run() == 0u, "%s: foreign + general-call writes done", mode_name(mode));
    run(2u);
    /* the foreign STOPs raise STOP_DET too (IFADDRESSED 0): they keep the read pointer (TagAddr) */
    memset(b, 0xEE, sizeof b);
    mi2c_q_start(0x48u, true);
    mi2c_q_read(b, 2u);
    mi2c_q_stop();
    CHECK(mi2c_run() == 0u && b[0] == 0x23u && b[1] == 0x01u,
          "%s: current-address read after foreign traffic: still TagAddr (%02x %02x)", mode_name(mode), b[0], b[1]);
    CHECK(bus_r16(RM_A_TAGADDR) == 0x0123u, "%s: foreign / general-call bytes never reach the register file (%04x)",
          mode_name(mode), bus_r16(RM_A_TAGADDR));
    /* a repeated START inside a read restarts the index */
    memset(b, 0xEE, sizeof b);
    mi2c_q_start(0x48u, false);
    mi2c_q_byte(0x00u);
    mi2c_q_byte(0x02u);
    mi2c_q_start(0x48u, true);
    mi2c_q_read(b, 1u);
    mi2c_q_start(0x48u, true);
    mi2c_q_read(b + 1, 2u);
    mi2c_q_stop();
    CHECK(mi2c_run() == 0u && b[0] == 0x30u && b[1] == 0x30u && b[2] == 0x69u,
          "%s: a second RESTART reads from index 0 again (%02x %02x %02x)", mode_name(mode), b[0], b[1], b[2]);
}

/* ================================================================ 3. stretch with RX full */
static void test_stretch(void)
{
    power_on(RF_BOARD_PICO, 339000000u, MI2C_EAGER);
    CHECK(bus_w16(RM_A_MODE, RM_MODE_READER) == 0u && bus_w16(RM_A_RFCONFIG, 0x0101u) == 0u && bus_w8(RM_A_RFON, 1u) == 0u,
          "reader + field");
    run(5u);
    uint8_t d[24];
    for (unsigned i = 0; i < sizeof d; i++) d[i] = (uint8_t)(0xA0u + i);
    mi2c_blackout(true);                       /* the ISR cannot run: the master fills the FIFO */
    mi2c_q_reg_write(RM_A_DATA, d, sizeof d);
    const unsigned left = mi2c_run();
    CHECK(left == sizeof d + 2u + 1u - 16u + 0u, "master stalled after 16 FIFO bytes (%u symbols left)", left);
    CHECK(mi2c_stats()->stretch_rx == 1u && mi2c_stats()->rx_lost == 0u, "SCL stretched, nothing lost");
    g_now += 5000u;
    mi2c_blackout(false);                      /* the IRQ is unmasked: the master resumes */
    CHECK(mi2c_pending() == 0u, "write finished");
    run(5u);
    CHECK(g_xfer_tx_len == sizeof d && memcmp(g_xfer_tx, d, sizeof g_xfer_tx) == 0, "XFER got all %u bytes (%u)",
          (unsigned)sizeof d, g_xfer_tx_len);
    CHECK(rf_i2c_slave_stats()->overruns == 0u, "no RX_OVER");
}

/* ================================================================ 4. 448 ms blackout */
static uint8_t g_bo_rd[2];
static unsigned g_bo_left, g_bo_pending_after;
static uint32_t g_bo_lost0;
static rm_txn_t g_bo_q[4];
static unsigned g_bo_qn;
static void blackout_op(void)
{
    /* core1 locked out (RF_APP_FLASH_PARK = 0): no ISR, no thread */
    mi2c_blackout(true);
    const uint8_t mode[2] = { (uint8_t)RM_MODE_READER, (uint8_t)(RM_MODE_READER >> 8) };
    mi2c_q_reg_write(RM_A_MODE, mode, 2u);
    mi2c_q_reg_write(RM_A_RFON, (const uint8_t[]){ 1u }, 1u);
    mi2c_q_reg_read(RM_A_MODE, g_bo_rd, 2u);
    g_bo_left = mi2c_run();
    g_now += 448000u;
    g_bo_lost0 = rm()->lost;
    /* the IRQ comes back: one coalesced ISR run commits both writes, then the read is answered */
    mi2c_blackout(false);
    g_bo_pending_after = mi2c_pending();
    g_bo_qn = rm_pending();
    for (unsigned i = 0; i < g_bo_qn && i < 4u; i++) g_bo_q[i] = *rm_q(i);
}
static void test_blackout(mi2c_isr_mode_t mode)
{
    power_on(RF_BOARD_PICO, 339000000u, mode);
    CHECK(bus_w16(RM_A_TAGADDR, 0x0000u) == 0u, "TagAddr");
    g_in_flash_op = blackout_op;
    const unsigned f0 = g_flash_ops;
    CHECK(bus_w8(RM_A_EPWRITE, 1u) == 0u, "EpWrite 1");
    run(3u);
    g_in_flash_op = (void (*)(void))0;
    CHECK(g_flash_ops == f0 + 1u, "%s: the flash op ran", mode_name(mode));
    CHECK(g_bo_left != 0u, "%s: during the blackout the master is stuck (%u symbols)", mode_name(mode), g_bo_left);
    CHECK(g_bo_pending_after == 0u, "%s: after it everything completed", mode_name(mode));
    CHECK(g_bo_lost0 == rm()->lost, "%s: nothing lost", mode_name(mode));
    CHECK(g_bo_qn >= 2u && g_bo_q[0].start == RM_A_MODE && g_bo_q[0].first_val == RM_MODE_READER &&
          g_bo_q[1].start == RM_A_RFON && g_bo_q[1].len == 1u,
          "%s: both writes committed, in bus order (%u: %04x %04x)", mode_name(mode), g_bo_qn, g_bo_q[0].start,
          g_bo_q[1].start);
    CHECK(g_bo_rd[0] == 0x00u && g_bo_rd[1] == 0x01u, "%s: the read was served after both writes (%02x %02x)",
          mode_name(mode), g_bo_rd[0], g_bo_rd[1]);
    run(10u);
    CHECK(g_field_on, "%s: decoded in order: RFOn in Mode 0x0100 turned the field on", mode_name(mode));
    CHECK(rm_pending() == 0u && (status_bus() & RM_ST_BUSY) == 0u, "%s: idle afterwards", mode_name(mode));
}

/* ================================================================ 5. BUSY at the first data byte */
static void test_busy_first_byte(void)
{
    power_on(RF_BOARD_PICO, 339000000u, MI2C_EAGER);
    CHECK(rf_status_host_pin == 0, "BUSY low at rest");
    /* a non-trigger write never raises it */
    mi2c_q_start(0x48u, false);
    mi2c_q_byte(0x00u);
    mi2c_q_byte((uint8_t)RM_A_TAGADDR);
    mi2c_q_byte(0x10u);
    CHECK(mi2c_run() == 0u && rf_status_host_pin == 0 && mi2c_bus_held(), "TagAddr data byte: BUSY low");
    mi2c_q_stop();
    (void)mi2c_run();
    /* a Mode write: AH, AL -> low; first data byte -> high, still before the STOP */
    mi2c_q_start(0x48u, false);
    mi2c_q_byte(0x00u);
    mi2c_q_byte((uint8_t)RM_A_MODE);
    (void)mi2c_run();
    CHECK(rf_status_host_pin == 0, "after AH AL: BUSY low");
    mi2c_q_byte((uint8_t)RM_MODE_READER);
    (void)mi2c_run();
    CHECK(rf_status_host_pin == 1 && mi2c_bus_held() && rm_pending() == 0u,
          "first data byte: BUSY high before the STOP, nothing committed yet");
    mi2c_q_byte((uint8_t)(RM_MODE_READER >> 8));
    mi2c_q_stop();
    (void)mi2c_run();
    CHECK(rf_status_host_pin == 1 && rm_pending() == 1u, "STOP: committed, BUSY still high");
    run(5u);
    CHECK(rf_status_host_pin == 0, "decoded (a local completion): BUSY low");
    /* in lazy mode BUSY is high when the coalesced ISR returns, before any thread step */
    power_on(RF_BOARD_PICO, 339000000u, MI2C_LAZY);
    CHECK(bus_w16(RM_A_SHORTCUT, 0x0000u) == 0u && rf_status_host_pin == 1, "lazy: Shortcut write raised BUSY");
    run(5u);
    CHECK(rf_status_host_pin == 0, "lazy: released by the thread");
}

/* ================================================================ 6. seq-based BUSY */
static unsigned g_poll_busy, g_poll_n;
static void poll_in_xfer(void)
{
    g_poll_n++;
    if (status_bus() & RM_ST_BUSY) g_poll_busy++;
}
static void test_seq_busy(mi2c_isr_mode_t mode)
{
    power_on(RF_BOARD_PICO, 339000000u, mode);
    CHECK(bus_w16(RM_A_MODE, RM_MODE_READER) == 0u && bus_w16(RM_A_RFCONFIG, 0x0101u) == 0u, "Mode / RFConfig");
    run(3u);
    /* RFOn = 1, then data at once (no poll in between) */
    const unsigned x0 = g_xfer_calls;
    CHECK(bus_w8(RM_A_RFON, 1u) == 0u && bus_w8(RM_A_TXLASTBIT, 7u) == 0u, "RFOn 1, TxLastBit 7");
    CHECK(bus_w8(RM_A_DATA, 0x26u) == 0u, "data 0x26");
    g_poll_busy = g_poll_n = 0u;
    g_in_xfer = poll_in_xfer;
    unsigned polls = 0u, busy_polls = 0u, ms = 0u;
    uint16_t st = 0u;
    while (ms < 100u) {
        st = status_bus();
        polls++;
        if (!(st & RM_ST_BUSY)) break;
        busy_polls++;
        CHECK(g_xfer_calls == x0, "%s: BUSY high only while the XFER has not completed (ms %u)", mode_name(mode), ms);
        run(1u);
        ms++;
        if (g_xfer_calls != x0) {
            /* the XFER ran in this ms: BUSY may only drop now */
        }
    }
    g_in_xfer = (void (*)(void))0;
    CHECK(g_xfer_calls == x0 + 1u && g_xfer_tx_len == 1u && g_xfer_tx[0] == 0x26u && g_xfer_lastbits == 7u,
          "%s: one XFER of 0x26 / 7 bits", mode_name(mode));
    CHECK(g_poll_n >= 1u && g_poll_busy == g_poll_n, "%s: BUSY seen from inside the XFER (%u / %u)", mode_name(mode),
          g_poll_busy, g_poll_n);
    CHECK(busy_polls >= 1u && !(st & RM_ST_BUSY) && (st & RM_ST_DONE), "%s: BUSY dropped with DONE (%04x after %u polls)",
          mode_name(mode), st, polls);
    CHECK(bus_r16(RM_A_RXLEN) == 2u, "%s: RxLen 2", mode_name(mode));
    uint8_t ans[2] = { 0, 0 };
    CHECK(bus_r(RM_A_DATA, ans, 2u) == 0u && ans[0] == 0x44u && ans[1] == 0x00u, "%s: ATQA read from the data port",
          mode_name(mode));
    /* a data write right after BUSY dropped is accepted (the data port is no longer lent) */
    const uint32_t dr0 = rm()->dropped;
    CHECK(bus_w8(RM_A_DATA, 0x52u) == 0u, "data 0x52 right after");
    CHECK(rm()->dropped == dr0 && rm()->tx_hold == 1u && rf_status_host_pin == 1, "%s: accepted, BUSY high again",
          mode_name(mode));
    run(5u);
    CHECK(g_xfer_calls == x0 + 2u && g_xfer_tx[0] == 0x52u, "%s: and it ran", mode_name(mode));
    CHECK((status_bus() & (RM_ST_BUSY | RM_ST_DONE)) == RM_ST_DONE, "%s: DONE, BUSY low", mode_name(mode));
}

/* ================================================================ 7. sticky STOP_DET */
static void test_sticky_stop(void)
{
    power_on(RF_BOARD_PICO, 339000000u, MI2C_LAZY);
    const rf_i2c_stats_t *s = rf_i2c_slave_stats();
    const uint32_t stale0 = s->stale_stops;
    /* write 1 complete, write 2 on the bus without its STOP, then the ISR (lazy) */
    const uint8_t m1[2] = { (uint8_t)RM_MODE_READER, (uint8_t)(RM_MODE_READER >> 8) };
    mi2c_q_reg_write(RM_A_MODE, m1, 2u);
    mi2c_q_start(0x48u, false);
    mi2c_q_byte(0x00u);
    mi2c_q_byte((uint8_t)RM_A_SHORTCUT);
    mi2c_q_byte(0x00u);
    CHECK(mi2c_run() == 0u, "queued");
    CHECK(rm_pending() == 1u && rm_q(0)->start == RM_A_MODE && rm()->phase == 3u,
          "write 1 committed (implicit at write 2's first byte), write 2 open (%u, phase %u)", rm_pending(), rm()->phase);
    CHECK(s->stale_stops == stale0 + 1u, "write 1's STOP_DET found the FSM active: nothing committed early");
    mi2c_q_byte(0x00u);
    mi2c_q_stop();
    CHECK(mi2c_run() == 0u && rm_pending() == 2u && rm_q(1)->start == RM_A_SHORTCUT && rm_q(1)->len == 2u,
          "write 2 committed at its own STOP with both bytes (len %u)", rm_q(1)->len);
    run(5u);
    /* a slow FSM (SLV_ACTIVITY still 1 long after the spin): the open write is committed by the next
     * transaction (here a polling read: RD_REQ) before the FSM settles */
    power_on(RF_BOARD_PICO, 339000000u, MI2C_EAGER);
    mi2c_cfg_idle_lag(100000u);
    const uint32_t st1 = s->stale_stops, lc1 = s->late_commits;
    CHECK(bus_w16(RM_A_MODE, RM_MODE_READER) == 0u, "Mode write");
    CHECK(s->stale_stops == st1 + 1u && rm_pending() == 0u && rm()->phase == 3u, "slow FSM: not committed at the STOP");
    run(2u);
    CHECK(rm()->phase == 3u && s->late_commits == lc1, "FSM still active: the thread's deferred check waits");
    mi2c_cfg_idle_lag(0u);
    const uint16_t ns = status_bus();
    CHECK((ns & RM_ST_BUSY) != 0u, "BUSY was already high (early, at the first data byte): %04x", ns);
    CHECK(s->late_commits == lc1, "the read committed it (RD_REQ), not the deferred check");
    run(5u);
    CHECK(bus_r16(RM_A_MODE) == RM_MODE_READER && (status_bus() & RM_ST_BUSY) == 0u, "decoded");
    /* slow FSM, no further traffic: the core1 thread's deferred check commits it once the FSM is idle */
    power_on(RF_BOARD_PICO, 339000000u, MI2C_EAGER);
    mi2c_cfg_idle_lag(RF_I2C_IDLE_SPIN + 12u);
    const uint32_t lc2 = s->late_commits;
    CHECK(bus_w16(RM_A_MODE, RM_MODE_READER) == 0u && rm()->phase == 3u && rf_status_host_pin == 1,
          "slow FSM: open after the STOP, BUSY pin high (early)");
    run(20u);
    CHECK(s->late_commits == lc2 + 1u && rm()->phase == 0u, "committed by the thread's deferred check (%u)",
          s->late_commits - lc2);
    CHECK(rf_status_host_pin == 0 && bus_r16(RM_A_MODE) == RM_MODE_READER && (status_bus() & RM_ST_BUSY) == 0u,
          "decoded, BUSY pin low with no transaction of the host after the write");
    /* another device's transaction starts right after our STOP and keeps the FSM active (the pessimistic
     * model): nothing of ours follows; the write commits when that transaction is over */
    for (unsigned lazy = 0; lazy < 2u; lazy++) {
        power_on(RF_BOARD_PICO, 339000000u, lazy ? MI2C_LAZY : MI2C_EAGER);
        mi2c_cfg_foreign_active(true);
        const uint32_t lc3 = s->late_commits;
        const unsigned f0 = g_field_on_calls;
        const uint8_t on = 1u;
        mi2c_blackout(true);                   /* the ISR runs late (a higher-priority section) */
        mi2c_q_reg_write(RM_A_RFCONFIG, (const uint8_t[]){ 0x01u, 0x01u }, 2u);
        mi2c_q_reg_write(RM_A_MODE, (const uint8_t[]){ 0x00u, 0x01u }, 2u);
        mi2c_q_reg_write(RM_A_RFON, &on, 1u);
        mi2c_q_start(0x50u, false);            /* an EEPROM write on the same bus, no STOP yet */
        mi2c_q_byte(0x00u);
        mi2c_q_byte(0x10u);
        mi2c_q_byte(0x5Au);
        CHECK(mi2c_run() == 0u, "%s: queued", mode_name(lazy ? MI2C_LAZY : MI2C_EAGER));
        mi2c_blackout(false);                  /* now the ISR sees the sticky STOP_DET, FSM active */
        run(3u);
        CHECK(rm()->phase == 3u && rf_status_host_pin == 1 && g_field_on_calls == f0,
              "%s: RFOn write still open while the foreign transaction holds the FSM (phase %u)",
              mode_name(lazy ? MI2C_LAZY : MI2C_EAGER), rm()->phase);
        const uint32_t sc3 = s->stop_commits;
        mi2c_q_stop();                         /* the foreign STOP: a STOP_DET (IFADDRESSED 0), FSM idle */
        CHECK(mi2c_run() == 0u, "foreign STOP");
        CHECK(s->stop_commits == sc3 + 1u && rm()->phase == 0u, "%s: committed at the foreign STOP_DET",
              mode_name(lazy ? MI2C_LAZY : MI2C_EAGER));
        run(10u);
        CHECK(s->late_commits == lc3 && g_field_on_calls == f0 + 1u && g_field_on,
              "%s: committed after the foreign transaction, RF_OP_FIELD on ran (%u)",
              mode_name(lazy ? MI2C_LAZY : MI2C_EAGER), g_field_on_calls - f0);
        CHECK(rf_status_host_pin == 0, "%s: BUSY pin low", mode_name(lazy ? MI2C_LAZY : MI2C_EAGER));
        mi2c_cfg_foreign_active(false);
    }
    /* eager mode, normal FSM: every STOP commits at once */
    power_on(RF_BOARD_PICO, 339000000u, MI2C_EAGER);
    const uint32_t c0 = s->stop_commits;
    CHECK(bus_w16(RM_A_MODE, RM_MODE_READER) == 0u && rm_pending() == 1u && s->stop_commits == c0 + 1u,
          "eager: committed at the STOP");
    /* FSM settling a few polls after the STOP: still committed at the STOP */
    mi2c_cfg_idle_lag(5u);
    CHECK(bus_w16(RM_A_RFCONFIG, 0x0101u) == 0u && bus_w8(RM_A_RFON, 0u) == 0u && rm_pending() == 2u &&
          s->stop_commits == c0 + 3u, "idle after 5 polls: committed at the STOP");
}

/* our write ended by a repeated START to ANOTHER address (W@0x48 .. Sr W/R@0x50 .. P: Linux I2C_RDWR /
 * i2ctransfer across addresses). No START / FIRST_DATA_BYTE / RD_REQ of ours follows; only the transfer's
 * STOP ends the write (review fix: with IC_CON.STOP_DET_IFADDRESSED = 1 that STOP raised no STOP_DET and
 * the write stayed open with early BUSY up until the host next addressed 0x48) */
static void test_restart_foreign(void)
{
    for (unsigned k = 0; k < 4u; k++) {
        const mi2c_isr_mode_t mode = (k & 1u) ? MI2C_LAZY : MI2C_EAGER;
        const bool rd = (k & 2u) != 0u;
        power_on(RF_BOARD_PICO, 339000000u, mode);
        const uint8_t h0 = rm()->txq_head;
        mi2c_q_start(0x48u, false);            /* Mode = 0x0100 (a trigger: early BUSY) */
        mi2c_q_byte(0x00u);
        mi2c_q_byte((uint8_t)RM_A_MODE);
        mi2c_q_byte(0x00u);
        mi2c_q_byte(0x01u);
        uint8_t eb = 0u;
        mi2c_q_start(0x50u, rd);               /* Sr to an EEPROM: a write of its address or a read */
        if (rd) mi2c_q_read(&eb, 1u);
        else mi2c_q_byte(0x00u);
        mi2c_q_stop();
        CHECK(mi2c_run() == 0u, "%s %s: bus done", mode_name(mode), rd ? "Sr R" : "Sr W");
        CHECK(rm()->phase == 0u && (uint8_t)(rm()->txq_head - h0) == 1u,
              "%s %s: the write ended by Sr to 0x50 is committed at the transfer's STOP (phase %u)",
              mode_name(mode), rd ? "Sr R" : "Sr W", rm()->phase);
        run(10u);
        CHECK(rf_status_host_pin == 0 && bus_r16(RM_A_MODE) == RM_MODE_READER && (status_bus() & RM_ST_BUSY) == 0u,
              "%s %s: Mode decoded, BUSY low", mode_name(mode), rd ? "Sr R" : "Sr W");
    }
}

/* bus events landing INSIDE a service pass (mi2c_cfg_midpass; review fix: the model otherwise moves the
 * bus only between ISR calls, so the paths below were never exercised). Eager mode: the ISR runs at the
 * symbol that raises the event, and the injection puts the next symbols between two of its register
 * reads. TagAddr is the write target (a plain register: the committed bytes are read back). */
static void q_tagaddr_write_(uint8_t lo, uint8_t hi, bool stop)
{
    mi2c_q_start(0x48u, false);
    mi2c_q_byte((uint8_t)(RM_A_TAGADDR >> 8));
    mi2c_q_byte((uint8_t)RM_A_TAGADDR);
    mi2c_q_byte(lo);
    mi2c_q_byte(hi);
    if (stop) mi2c_q_stop();
}

static void test_midpass(void)
{
    const rf_i2c_stats_t *s = rf_i2c_slave_stats();
    /* A: a STOP_DET of another device's write (IFADDRESSED 0) is pending when our write starts: START,
     * AH, AL and the first data byte land between IC_INTR_STAT and the step 1 drain, so the STOP rule
     * finds our write open (phase 3) with the FSM active; its last data byte and STOP land during the
     * IC_STATUS idle spin. The FSM is then idle, so the STOP_DET is taken as the write's own: the
     * SECOND drain must collect the late byte before the commit (without it the commit has one byte and
     * the late one is dropped as a stray) */
    power_on(RF_BOARD_PICO, 339000000u, MI2C_EAGER);
    CHECK(bus_w16(RM_A_TAGADDR, 0x0000u) == 0u, "midpass A: TagAddr 0");
    run(2u);
    mi2c_q_start(0x50u, false);                /* an EEPROM write, open */
    mi2c_q_byte(0x00u);
    CHECK(mi2c_run() == 0u, "midpass A: foreign write open");
    uint32_t sc = s->stop_commits, ss = s->stale_stops, lc = s->late_commits, dr = rm()->dropped;
    mi2c_cfg_midpass(0u, I2C_IC_INTR_STAT_OFFSET, 1u, 4u);   /* START 0x48 W, AH, AL, 0x34 */
    mi2c_cfg_midpass(1u, I2C_IC_STATUS_OFFSET, 1u, 2u);      /* 0x12, STOP */
    mi2c_q_stop();
    q_tagaddr_write_(0x34u, 0x12u, true);
    CHECK(mi2c_run() == 0u, "midpass A: bus done");
    CHECK(mi2c_midpass_fired(0u) == 4u && mi2c_midpass_fired(1u) == 2u, "midpass A: both injections ran (%u, %u)",
          mi2c_midpass_fired(0u), mi2c_midpass_fired(1u));
    CHECK(s->stop_commits == sc + 1u && s->stale_stops == ss && s->late_commits == lc && rm()->phase == 0u,
          "midpass A: committed at the STOP rule after the spin (commits +%u, stale +%u, late +%u)",
          s->stop_commits - sc, s->stale_stops - ss, s->late_commits - lc);
    run(2u);
    CHECK(rm()->dropped == dr && bus_r16(RM_A_TAGADDR) == 0x1234u,
          "midpass A: the late byte is in the write (TagAddr %04x, dropped +%u)", bus_r16(RM_A_TAGADDR),
          rm()->dropped - dr);
}

static void test_deferred_stop(unsigned fifo_read)
{
    const rf_i2c_stats_t *s = rf_i2c_slave_stats();
    /* B: as A, but the FSM stays active through the spin (stale STOP: s_stop_pend). The last data byte
     * and the write's STOP land right after the loop's final IC_RXFLR read, i.e. just before the deferred
     * check, or just after the deferred check samples the FIFO. The check must NOT commit (it
     * would commit one byte and drop the other); the write's own STOP_DET commits it whole */
    power_on(RF_BOARD_PICO, 339000000u, MI2C_EAGER);
    CHECK(bus_w16(RM_A_TAGADDR, 0x0000u) == 0u, "midpass B: TagAddr 0");
    run(2u);
    mi2c_q_start(0x50u, false);
    mi2c_q_byte(0x00u);
    CHECK(mi2c_run() == 0u, "midpass B: foreign write open");
    uint32_t sc = s->stop_commits, ss = s->stale_stops, lc = s->late_commits, dr = rm()->dropped;
    /* IC_RXFLR reads of that ISR call: #1 / #2 pass 0 drain (3, then 0), #3 pass 1 drain (START_DET
     * pass), #4 the pass 2 break test, #5 the deferred check */
    mi2c_cfg_midpass(0u, I2C_IC_INTR_STAT_OFFSET, 1u, 4u);   /* START 0x48 W, AH, AL, 0x34 */
    mi2c_cfg_midpass(1u, I2C_IC_RXFLR_OFFSET, fifo_read, 2u); /* 0x12, STOP */
    mi2c_q_stop();
    q_tagaddr_write_(0x34u, 0x12u, true);
    CHECK(mi2c_run() == 0u, "midpass B: bus done");
    CHECK(mi2c_midpass_fired(0u) == 4u && mi2c_midpass_fired(1u) == 2u, "midpass B: both injections ran (%u, %u)",
          mi2c_midpass_fired(0u), mi2c_midpass_fired(1u));
    CHECK(s->stale_stops == ss + 1u && s->late_commits == lc && s->stop_commits == sc + 1u && rm()->phase == 0u,
          "midpass B: stale STOP deferred, no late commit with a byte in the FIFO, committed at its own STOP "
          "(stale +%u, late +%u, commits +%u)", s->stale_stops - ss, s->late_commits - lc, s->stop_commits - sc);
    run(2u);
    CHECK(rm()->dropped == dr && bus_r16(RM_A_TAGADDR) == 0x1234u,
          "midpass B: the write is whole (TagAddr %04x, dropped +%u)", bus_r16(RM_A_TAGADDR), rm()->dropped - dr);
}

static void test_read_stop(bool coalesced)
{
    const rf_i2c_stats_t *s = rf_i2c_slave_stats();
    /* C: a read's STOP_DET is being handled while the next write's START and AH arrive (between
     * IC_INTR_STAT and the step 1 drain): the drain takes AH (phase 1), so the read-STOP branch must see
     * the FSM active and keep the phase -- resetting it would turn AL and the data into stray bytes */
    power_on(RF_BOARD_PICO, 339000000u, MI2C_EAGER);
    CHECK(bus_w16(RM_A_TAGADDR, 0x0000u) == 0u, "midpass C: TagAddr 0");
    run(2u);
    uint8_t b[2];
    mi2c_q_start(0x48u, true);                 /* a current-address read, no STOP yet */
    mi2c_q_read(b, 2u);
    CHECK(mi2c_run() == 0u && rm()->phase == 4u, "midpass C: read served (phase %u)", rm()->phase);
    uint32_t sc = s->stop_commits, dr = rm()->dropped;
    mi2c_cfg_midpass(0u, I2C_IC_INTR_STAT_OFFSET, 1u, 2u);   /* START 0x48 W, AH */
    /* If the write also finishes after the first drain but before CLR_STOP_DET, the two STOPs
     * share a single sticky bit. AL and both data bytes must be drained before resetting phase 1. */
    if (coalesced) mi2c_cfg_midpass(1u, I2C_IC_RXFLR_OFFSET, 2u, 4u);
    mi2c_q_stop();
    q_tagaddr_write_(0x78u, 0x56u, true);
    CHECK(mi2c_run() == 0u && mi2c_midpass_fired(0u) == 2u, "midpass C: bus done, injection ran (%u)",
          mi2c_midpass_fired(0u));
    CHECK(!coalesced || mi2c_midpass_fired(1u) == 4u, "midpass C: second STOP arrived before clear");
    run(2u);
    CHECK(s->stop_commits == sc + 1u && rm()->dropped == dr && bus_r16(RM_A_TAGADDR) == 0x5678u,
          "midpass C: the write after the read is whole (TagAddr %04x, commits +%u, dropped +%u)",
          bus_r16(RM_A_TAGADDR), s->stop_commits - sc, rm()->dropped - dr);
}

/* ================================================================ 8. TX_ABRT before RD_REQ */
static void test_tx_abrt(void)
{
    power_on(RF_BOARD_PICO, 339000000u, MI2C_LAZY);
    const uint32_t a0 = rf_i2c_slave_stats()->aborts;
    mi2c_raise_tx_abrt();
    uint8_t b[2] = { 0xEEu, 0xEEu };
    CHECK(bus_r(RM_A_HWVER, b, 2u) == 0u && b[0] == 0x23u && b[1] == 0x61u,
          "read completes with TX_ABRT pending at its RD_REQ (%02x %02x, %u left)", b[0], b[1], mi2c_pending());
    CHECK(rf_i2c_slave_stats()->aborts == a0 + 1u, "abort counted");
    rf_log_service();
    uint8_t txt[256];
    const uint32_t n = rf_log_drain(txt, sizeof txt - 1u);
    txt[n] = 0;
    CHECK(strstr((const char *)txt, "!n 21 8000") != (char *)0, "noted in the log (code 0x21, source "
          "ABRT_SLVFLUSH_TXFIFO): %s", (const char *)txt);
}

/* ================================================================ 9. park service, disable */
static void test_park_disable(void)
{
    power_on(RF_BOARD_ZERO, 339000000u, MI2C_EAGER);
    CHECK(g_park_svc == rf_i2c_slave_service, "service registered");
    mi2c_blackout(true);                       /* core1 parked: PRIMASK set, only the service runs */
    const uint8_t m1[2] = { 0x00u, 0x02u };
    uint8_t rd[2] = { 0xEEu, 0xEEu };
    mi2c_q_reg_write(RM_A_TAGADDR, m1, 2u);
    mi2c_q_reg_read(RM_A_TAGADDR, rd, 2u);
    unsigned left = mi2c_run(), k = 0;
    CHECK(left != 0u, "blacked out: the master waits");
    while (left != 0u && k < 50u && g_park_svc != (void (*)(void))0) {   /* none registered: a CHECK fails */
        g_park_svc();                          /* the park loop's call */
        left = mi2c_run();
        k++;
    }
    CHECK(left == 0u && rd[0] == 0x00u && rd[1] == 0x02u, "the park service served the write and the read (%u calls)", k);
    mi2c_blackout(false);
    rf_i2c_slave_disable();
    const mi2c_stats_t *s = mi2c_stats();
    CHECK(!s->irq_en && !s->pins_i2c && s->pin_sda == 6u && s->pin_scl == 15u && g_park_svc == (void (*)(void))0 &&
          mi2c_reg(I2C_IC_ENABLE_OFFSET) == 0u, "disabled: IRQ off, pins SIO, park service removed, IC_ENABLE 0");
    const unsigned c0 = rf_i2c_slave_stats()->calls;
    rf_i2c_slave_service();
    rf_i2c_slave_isr();
    CHECK(rf_i2c_slave_stats()->calls == c0, "service / ISR after disable: no-ops");
    const unsigned nack0 = s->nacked;
    CHECK(bus_w16(RM_A_TAGADDR, 0x0001u) == 0u && s->nacked == nack0 + 1u, "the block no longer ACKs 0x48");
    CHECK(rf_i2c_slave_init(rm()) && mi2c_reg(I2C_IC_ENABLE_OFFSET) == 1u && s->irq_en && s->pins_i2c &&
          g_park_svc == rf_i2c_slave_service, "re-init works");
    CHECK(bus_r16(RM_A_TAGADDR) == 0x0200u, "and serves again");
    CHECK(!rf_i2c_slave_init((rm_t *)0), "init without a regmap: false");
}

/* ================================================================ 13. FR-HOST-1 I2C lock signal */
static void test_host_note(void)
{
    for (unsigned lazy = 0; lazy < 2u; lazy++) {
        const mi2c_isr_mode_t mode = lazy ? MI2C_LAZY : MI2C_EAGER;
        const char *mn = mode_name(mode);
        const rf_i2c_stats_t *s = rf_i2c_slave_stats();
        power_on(RF_BOARD_PICO, 339000000u, mode);
        const unsigned n0 = g_host_notes;
        CHECK(n0 == 0u, "%s: nothing noted at boot (the boot Mode is no I2C proof) (%u)", mn, n0);
        const uint32_t hn0 = s->host_notes;
        /* no proof: a TagAddr write (not actionable), reads, an NFCStatus clear */
        CHECK(bus_w16(RM_A_TAGADDR, 0x0100u) == 0u, "%s: TagAddr", mn);
        (void)bus_r16(RM_A_TAGADDR);
        (void)status_bus();
        CHECK(bus_w16(RM_A_NFCSTATUS, 0u) == 0u, "%s: NFCStatus clear", mn);
        run(3u);
        CHECK(g_host_notes == n0 && s->host_notes == hn0, "%s: TagAddr / reads / NFCStatus clear note nothing (%u)",
              mn, g_host_notes - n0);
        /* a tunnel commit (the PN532 path's WriteRegister, core1 thread) followed by bus reads: not I2C */
        rm_cursor_t c = { RM_A_MODE, 0u, 0u };
        rm_write_at(rm(), &c, (uint8_t)RM_MODE_READER);
        rm_write_at(rm(), &c, (uint8_t)(RM_MODE_READER >> 8));
        rm_commit_at(rm(), &c, RM_A_MODE, 2u);
        (void)status_bus();
        run(3u);
        (void)status_bus();
        CHECK(g_host_notes == n0, "%s: a tunnel commit is not taken for I2C traffic (%u)", mn, g_host_notes - n0);
        /* a trigger: Mode write -> exactly one note */
        CHECK(bus_w16(RM_A_MODE, RM_MODE_READER) == 0u, "%s: Mode", mn);
        CHECK(g_host_notes == n0 + 1u && s->host_notes == hn0 + 1u, "%s: Mode write noted once (%u)", mn,
              g_host_notes - n0);
        run(3u);
        /* RFOn and SettingsCtl-free triggers: RFOn, Shortcut, data port */
        CHECK(bus_w8(RM_A_RFON, 0u) == 0u && g_host_notes == n0 + 2u, "%s: RFOn noted", mn);
        run(3u);
        CHECK(bus_w16(RM_A_SHORTCUT, 0x0000u) == 0u && g_host_notes == n0 + 3u, "%s: Shortcut noted", mn);
        run(5u);
        /* an EpWrite-covering block (TagAddr .. EpWrite, §5.10: a trigger too) */
        const uint8_t blk[2] = { 0x00u, 0x00u };
        CHECK(bus_w((uint16_t)(RM_A_EPWRITE - 1u), blk, 2u) == 0u, "%s: block over EpWrite", mn);
        CHECK(g_host_notes == n0 + 4u, "%s: EpWrite-covering block noted (%u)", mn, g_host_notes - n0);
        run(5u);
        /* implicit commit: write 2 on the bus right behind write 1 (lazy: one service call -> one note) */
        const unsigned n1 = g_host_notes;
        const uint8_t m1[2] = { (uint8_t)RM_MODE_READER, (uint8_t)(RM_MODE_READER >> 8) };
        mi2c_q_reg_write(RM_A_MODE, m1, 2u);
        mi2c_q_reg_write(RM_A_RFON, (const uint8_t[]){ 0u }, 1u);
        CHECK(mi2c_run() == 0u, "%s: two writes", mn);
        CHECK(g_host_notes >= n1 + 1u && g_host_notes <= n1 + 2u, "%s: two triggers: noted per call (%u)", mn,
              g_host_notes - n1);
        run(5u);
        /* deferred STOP (slow FSM): noted when the core1 thread's check commits it */
        mi2c_cfg_idle_lag(RF_I2C_IDLE_SPIN + 12u);
        const unsigned n2 = g_host_notes;
        const uint32_t lc = s->late_commits;
        CHECK(bus_w16(RM_A_MODE, RM_MODE_READER) == 0u && rm()->phase == 3u && g_host_notes == n2,
              "%s: slow FSM: open after the STOP, nothing noted yet", mn);
        run(20u);
        CHECK(s->late_commits == lc + 1u && g_host_notes == n2 + 1u, "%s: noted at the deferred commit (%u)", mn,
              g_host_notes - n2);
        mi2c_cfg_idle_lag(0u);
        run(5u);
        /* a data-port write refused while the previous frame is not decoded (tx_hold): no proof */
        if (lazy) {
            mi2c_blackout(true);
            const uint8_t d1[2] = { 0x26u, 0x00u };
            mi2c_q_reg_write(RM_A_DATA, d1, 2u);
            (void)mi2c_run();
            mi2c_blackout(false);
            const unsigned n3 = g_host_notes;
            CHECK(rm()->tx_hold != 0u && n3 >= 1u, "lazy: data frame committed, held");
            CHECK(bus_w(RM_A_DATA, d1, 2u) == 0u && g_host_notes == n3, "lazy: refused data write noted nothing (%u)",
                  g_host_notes - n3);
            run(10u);
        }
        /* a park pass (IRQ blacked out, the park loop calls the service): noted */
        if (!lazy) {
            mi2c_blackout(true);
            const unsigned n4 = g_host_notes;
            mi2c_q_reg_write(RM_A_RFON, (const uint8_t[]){ 0u }, 1u);
            unsigned left = mi2c_run(), k = 0u;
            while (left != 0u && k < 20u && g_park_svc != (void (*)(void))0) { g_park_svc(); left = mi2c_run(); k++; }
            if (g_park_svc != (void (*)(void))0) g_park_svc();
            CHECK(left == 0u && g_host_notes == n4 + 1u, "eager: a park pass noted the trigger (%u)", g_host_notes - n4);
            mi2c_blackout(false);
            run(3u);
        }
        /* the host lock goes to another transport while a trigger write is open (first data byte seen,
         * early BUSY up, no STOP yet): the disable abandons it and the thread releases BUSY */
        mi2c_q_start(0x48u, false);
        mi2c_q_byte(0x00u);
        mi2c_q_byte((uint8_t)RM_A_MODE);
        mi2c_q_byte((uint8_t)RM_MODE_READER);
        (void)mi2c_run();
        CHECK(rm()->phase == 3u && rm()->wr_trig && rf_status_host_pin == 1, "%s: Mode write open, early BUSY", mn);
        const unsigned n6 = g_host_notes;
        rf_hook_i2c_disable();
        run(3u);
        CHECK(rm()->phase == 0u && rf_status_host_pin == 0 && (rf_core1_rm()->early == 0u) && g_host_notes == n6,
              "%s: disabled mid-write: write abandoned, BUSY released, nothing noted (phase %u pin %d)", mn,
              rm()->phase, rf_status_host_pin);
        mi2c_q_byte((uint8_t)(RM_MODE_READER >> 8));
        mi2c_q_stop();
        (void)mi2c_run();
        run(3u);
        CHECK(rf_status_host_pin == 0 && rm_pending() == 0u, "%s: the rest of the abandoned write changes nothing", mn);
        CHECK(rf_i2c_slave_init(rm()), "%s: re-init", mn);
        /* the host lock lost to another transport: rf_hook_i2c_disable -> no more notes, the block NACKs */
        rf_hook_i2c_disable();
        const unsigned n5 = g_host_notes, nack0 = mi2c_stats()->nacked;
        CHECK(!mi2c_stats()->irq_en && !mi2c_stats()->pins_i2c && g_park_svc == (void (*)(void))0,
              "%s: rf_hook_i2c_disable = rf_i2c_slave_disable", mn);
        CHECK(bus_w16(RM_A_MODE, RM_MODE_READER) == 0u && mi2c_stats()->nacked == nack0 + 1u && g_host_notes == n5,
              "%s: after the disable: NACKed, nothing noted", mn);
    }
}

int main(void)
{
    test_setup();
    test_coalesced();
    test_reads(MI2C_EAGER);
    test_reads(MI2C_LAZY);
    test_stretch();
    test_blackout(MI2C_EAGER);
    test_blackout(MI2C_LAZY);
    test_busy_first_byte();
    test_seq_busy(MI2C_EAGER);
    test_seq_busy(MI2C_LAZY);
    test_sticky_stop();
    test_restart_foreign();
    test_midpass();
    test_deferred_stop(4u);
    test_deferred_stop(5u);
    test_read_stop(false);
    test_read_stop(true);
    test_tx_abrt();
    test_park_disable();
    test_host_note();
    printf("fwtest_i2c_slave: %d checks, %d failures\n", g_checks, g_fail);
    return g_fail != 0;
}

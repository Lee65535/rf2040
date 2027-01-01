// SPDX-License-Identifier: MIT
/* BEH-CAP-1/2, FR-CAP-1/2: PIO + DMA edge capture (docs/m1-design.md §3.2).
 *
 * Clean-room: fresh implementation; PIO programs in src/pio/ (D10).
 *
 * start/stop run from SRAM (FR-ARCH-2) and use only static-inline SDK
 * helpers (pio_sm_set_enabled / _clear_fifos / _restart / _exec,
 * pio_encode_jmp, dma_channel_configure + inline setters) or direct
 * register access. dma_channel_abort() is NOT used: its BUSY poll is
 * unbounded; a bounded equivalent lives here (NFR-4).
 *
 * Board (docs/board-design.md §3): the PIO in/jmp pins come from rf_board
 * (reader_rx, tag_rx) at rf_capture_init(), after rf_board_init(); they are
 * PIO configuration only, so start/stop never read them. */
#include "pico/stdlib.h"
#include "hardware/pio.h"
#include "hardware/dma.h"

#include "rf2040_pins.h"
#include "rf_board.h"           /* rf_board.reader_rx / .tag_rx (init only) */
#include "rf_capture.h"
#if RF2040_CARRIER_V1_0_0
#include "carrier/v1_0_0_frontend.h"
#endif
#include "rf_ratio.h"           /* RF_RX_PERIOD_CLKDIV, RF_RX_PAUSE_CLKDIV */

#include "rf_rx_period.pio.h"   /* generated (pioasm / pioasm_lite) */
#include "rf_rx_pause.pio.h"
#include "rf_rx_env.pio.h"      /* Reader envelope RX (docs/m2c-felica-design.md §5) */

/* PIO/SM assignment (architecture.md §4.5). FR-ARCH-4 wants these in
 * config/rf2040_pins.h; until the lead moves them there, the defaults
 * live here and yield to the config header if it defines them. */
#ifndef RF_READER_RX_PIO
#define RF_READER_RX_PIO pio0
#endif
#ifndef RF_READER_RX_SM
#define RF_READER_RX_SM  0u
#endif
#ifndef RF_READER_ENV_SM
#define RF_READER_ENV_SM 1u    /* m2c-felica-design.md §1: PIO0 SM1 */
#endif
#ifndef RF_TAG_RX_PIO
#define RF_TAG_RX_PIO    pio1
#endif
#ifndef RF_TAG_RX_SM
#define RF_TAG_RX_SM     0u
#endif

/* Bounds for the stop path (NFR-4). Each spin is a handful of cycles;
 * draining <= 8 FIFO words or retiring one in-flight DMA transfer takes
 * well under 100 cycles, so these never limit a healthy system. Counted in
 * iterations, so valid at every clock ratio (DMA and PIO scale with
 * clk_sys); in time 512 x ~10 clk_sys = 15 us at 339 MHz, 38 us at
 * 135.6 MHz. */
#define DRAIN_SPINS 512u
#define ABORT_SPINS 512u

_Static_assert(RF_RX_PERIOD_COUNT_CYCLES == 2u, "rf_rx_period: 2 cycles per count (BEH-CAP-1)");
/* The reader meter counts clk_sys cycles (RF_SYS_PER_FC per 1/fc: callers
 * of rf_capture_reader_count_cycles() convert with RF_SYS_PER_FC, never a
 * literal 25); the pause meter runs at 67.8 MHz = 5 ticks per 1/fc at
 * every ratio (rf_rx_pause.pio, rf_ratio.h). */
_Static_assert(RF_RX_PERIOD_CLKDIV == 1u, "rf_rx_period counts must be clk_sys cycles");
_Static_assert(RF_RX_ENV_CLKDIV == 1u && RF_RX_ENV_COUNT_CYCLES == 4u,
               "rf_rx_env counts must be clk_sys cycles (4 per count)");
_Static_assert(RF_READER_ENV_SM != RF_READER_RX_SM, "env meter needs its own SM");
_Static_assert(RF_RX_PAUSE_CLKDIV * RF_TAG_TICKS_PER_FC_RATIO == (uint32_t)RF_SYS_PER_FC,
               "pause meter: 5 ticks per 1/fc (integer divider)");

static int s_rd_off = -1;    /* reader program offset in PIO0 */
static int s_tag_off = -1;   /* tag program offset in PIO1 */
static int s_dma = -1;
static dma_channel_config s_dma_cfg;
static uint32_t s_max;       /* words armed for the running capture */
static uintptr_t s_base;
static bool s_armed;
/* Env meter (PIO0 SM1) + its own DMA channel (DREQ_PIO0_RX1). */
static int s_env_off = -1;
static int s_env_dma = -1;
static dma_channel_config s_env_dma_cfg;
static uint32_t s_env_max;
static uintptr_t s_env_base;
static bool s_env_armed;
static uint32_t s_env_pull;      /* pull block */
static uint32_t s_env_mov_x;     /* mov x, osr */
static uint32_t s_env_jmp;       /* jmp idle */

bool rf_capture_init(void)
{
    if (s_rd_off >= 0 && s_dma >= 0 && s_env_off >= 0 && s_env_dma >= 0) {
        return true;   /* already initialised */
    }

#if RF2040_CARRIER_V1_0_0
    if (!rf_v1_0_0_module_valid()) return false;   /* no claims on a strap mismatch */
#endif

    /* ---- reader RX: PIO0 SM0 + DMA (BEH-CAP-1) ---- */
    const uint rd_pin = rf_board.reader_rx;
    const uint tag_pin = rf_board.tag_rx;
    if (rd_pin >= NUM_BANK0_GPIOS || tag_pin >= NUM_BANK0_GPIOS || rd_pin == tag_pin) {
        return false;   /* rf_board_init() first */
    }
    PIO rp = RF_READER_RX_PIO;
    if (pio_sm_is_claimed(rp, RF_READER_RX_SM) ||
        !pio_can_add_program(rp, &rf_rx_period_program)) {
        return false;
    }
    int off = pio_add_program(rp, &rf_rx_period_program);
    if (off < 0) {
        return false;
    }
    pio_sm_claim(rp, RF_READER_RX_SM);
    if (!rf_rx_period_program_init(rp, RF_READER_RX_SM, (uint)off, rd_pin,
                                   RF_RX_PERIOD_CLKDIV)) {
        return false;
    }
    s_rd_off = off;

    int ch = dma_claim_unused_channel(false);
    if (ch < 0) {
        return false;
    }
    s_dma = ch;
    s_dma_cfg = dma_channel_get_default_config((uint)ch);
    channel_config_set_transfer_data_size(&s_dma_cfg, DMA_SIZE_32);
    channel_config_set_read_increment(&s_dma_cfg, false);    /* rxf[sm] */
    channel_config_set_write_increment(&s_dma_cfg, true);    /* buffer */
    channel_config_set_dreq(&s_dma_cfg, pio_get_dreq(rp, RF_READER_RX_SM, false));
    channel_config_set_high_priority(&s_dma_cfg, true);      /* never lose words */

    /* ---- tag RX: PIO1 SM0, configured but not started (BEH-CAP-2, M2) ---- */
    PIO tp = RF_TAG_RX_PIO;
    if (pio_sm_is_claimed(tp, RF_TAG_RX_SM) ||
        !pio_can_add_program(tp, &rf_rx_pause_program)) {
        return false;
    }
    off = pio_add_program(tp, &rf_rx_pause_program);
    if (off < 0) {
        return false;
    }
    pio_sm_claim(tp, RF_TAG_RX_SM);
    if (!rf_rx_pause_program_init(tp, RF_TAG_RX_SM, (uint)off, tag_pin,
                                  RF_RX_PAUSE_CLKDIV)) {
        return false;
    }
    s_tag_off = off;
    s_armed = false;
    s_max = 0;

    /* ---- reader env meter: PIO0 SM1 + a second DMA channel (FeliCa,
     * docs/m2c-felica-design.md §5.1/§5.2), same pin as the period meter
     * (only one of the two SMs is ever enabled) ---- */
    if (pio_sm_is_claimed(rp, RF_READER_ENV_SM) ||
        !pio_can_add_program(rp, &rf_rx_env_program)) {
        return false;
    }
    off = pio_add_program(rp, &rf_rx_env_program);
    if (off < 0) {
        return false;
    }
    pio_sm_claim(rp, RF_READER_ENV_SM);
    if (!rf_rx_env_program_init(rp, RF_READER_ENV_SM, (uint)off, rd_pin, RF_RX_ENV_CLKDIV)) {
        return false;
    }
    s_env_off = off;
    s_env_pull = pio_encode_pull(false, true);
    s_env_mov_x = pio_encode_mov(pio_x, pio_osr);
    s_env_jmp = pio_encode_jmp((uint)off + rf_rx_env_offset_idle);
    ch = dma_claim_unused_channel(false);
    if (ch < 0) {
        return false;
    }
    s_env_dma = ch;
    s_env_dma_cfg = dma_channel_get_default_config((uint)ch);
    channel_config_set_transfer_data_size(&s_env_dma_cfg, DMA_SIZE_32);
    channel_config_set_read_increment(&s_env_dma_cfg, false);
    channel_config_set_write_increment(&s_env_dma_cfg, true);
    channel_config_set_dreq(&s_env_dma_cfg, pio_get_dreq(rp, RF_READER_ENV_SM, false));
    channel_config_set_high_priority(&s_env_dma_cfg, true);
    s_env_armed = false;
    s_env_max = 0;
#if RF2040_CARRIER_V1_0_0
    return rf_v1_0_0_frontend_init();
#else
    return true;
#endif
}

static inline bool __attribute__((always_inline)) dma_channel_idle(uint ch)
{
    return !(dma_hw->abort & (1u << ch)) &&
           !(dma_hw->ch[ch].ctrl_trig & DMA_CH0_CTRL_TRIG_BUSY_BITS);
}

/* Bounded DMA abort (NFR-4): wait for the abort bit and BUSY to clear. */
static inline void __attribute__((always_inline)) dma_abort_bounded(uint ch)
{
    dma_hw->abort = 1u << ch;
    for (uint32_t i = 0; i < ABORT_SPINS; i++) {
        if (dma_channel_idle(ch)) {
            break;
        }
    }
}

static inline uint32_t __attribute__((always_inline))
dma_linear_stop(uint ch, uintptr_t base, uint32_t max)
{
    dma_abort_bounded(ch);
    /* RP2040 can clear TRANS_COUNT on abort. WRITE_ADDR still points
     * one word past the last completed write once the channel is idle. */
    const bool idle = dma_channel_idle(ch);
    return capture_dma_words(base, dma_hw->ch[ch].write_addr, max, idle);
}

uint32_t __time_critical_func(rf_capture_reader_stop)(void)
{
    PIO rp = RF_READER_RX_PIO;
    if (s_rd_off >= 0) {
        pio_sm_set_enabled(rp, RF_READER_RX_SM, false);   /* no more pushes */
    }
    if (!s_armed) {
        return 0;
    }
    s_armed = false;
    const uint ch = (uint)s_dma;

    /* Let DMA move what the SM already pushed: until the FIFO is empty or
     * the channel finished (buffer full, rest of the FIFO is dropped). */
    for (uint32_t i = 0; i < DRAIN_SPINS; i++) {
        if (pio_sm_is_rx_fifo_empty(rp, RF_READER_RX_SM) ||
            !(dma_hw->ch[ch].ctrl_trig & DMA_CH0_CTRL_TRIG_BUSY_BITS)) {
            break;
        }
    }
    return dma_linear_stop(ch, s_base, s_max);
}

bool __time_critical_func(rf_capture_reader_start)(uint32_t *buf, uint32_t max)
{
    if (s_armed) {
        (void)rf_capture_reader_stop();
    }
    const uintptr_t base = (uintptr_t)buf;
    if (s_rd_off < 0 || s_dma < 0 || !capture_dma_range_valid(base, max) ||
        !dma_channel_idle((uint)s_dma)) {
        return false;
    }
    PIO rp = RF_READER_RX_PIO;
    const uint sm = RF_READER_RX_SM;

    /* Known state: SM stopped, PC = entry, ISR/delay/shift counters
     * cleared, FIFO empty. X is (re)initialised by the program itself. */
    pio_sm_set_enabled(rp, sm, false);
    pio_sm_restart(rp, sm);
    pio_sm_exec(rp, sm, pio_encode_jmp((uint)s_rd_off + rf_rx_period_offset_entry));
    pio_sm_clear_fifos(rp, sm);

    /* DMA armed first; it waits on DREQ_PIO0_RX0. */
    dma_channel_configure((uint)s_dma, &s_dma_cfg, buf, &rp->rxf[sm],
                          dma_encode_transfer_count(max), true);
    s_max = max;
    s_base = base;
    s_armed = true;

    /* Time base of word 0 (BEH-CAP-1): the entry instruction executes on
     * the first SM clock after this write. */
    pio_sm_set_enabled(rp, sm, true);
    return true;
}

#if RF2040_CARRIER_V1_0_0
void rf_capture_period_clear_loss(void)
{
    RF_READER_RX_PIO->fdebug = 1u << (PIO_FDEBUG_RXSTALL_LSB + RF_READER_RX_SM);
}

bool rf_capture_period_loss(void)
{
    return (RF_READER_RX_PIO->fdebug & (1u << (PIO_FDEBUG_RXSTALL_LSB + RF_READER_RX_SM))) ||
           !pio_sm_is_rx_fifo_empty(RF_READER_RX_PIO, RF_READER_RX_SM);
}
#endif

uint32_t rf_capture_reader_count_cycles(void)
{
    return RF_RX_PERIOD_COUNT_CYCLES;
}

uint32_t rf_capture_reader_count_offset(void)
{
    return RF_RX_PERIOD_COUNT_OFFSET;
}

int rf_capture_reader_offset(void)
{
    return s_rd_off;
}

int rf_capture_tag_offset(void)
{
    return s_tag_off;
}

int rf_capture_env_offset(void)
{
    return s_env_off;
}

/* ---------------- env meter (14A, 14B, FeliCa, 15693 reader RX) ---------------- */

uint32_t __time_critical_func(rf_capture_env_stop)(void)
{
    PIO rp = RF_READER_RX_PIO;
    if (s_env_off >= 0) {
        pio_sm_set_enabled(rp, RF_READER_ENV_SM, false);   /* no more pushes */
    }
    if (!s_env_armed) {
        return 0;
    }
    s_env_armed = false;
    const uint ch = (uint)s_env_dma;
    for (uint32_t i = 0; i < DRAIN_SPINS; i++) {
        if (pio_sm_is_rx_fifo_empty(rp, RF_READER_ENV_SM) ||
            !(dma_hw->ch[ch].ctrl_trig & DMA_CH0_CTRL_TRIG_BUSY_BITS)) {
            break;
        }
    }
    return dma_linear_stop(ch, s_env_base, s_env_max);
}

/* Arm sequence (rf_rx_env.pio c-sdk notes): the joined RX FIFO leaves the
 * TX FIFO without storage, so SHIFTCTRL is written once without FJOIN_RX
 * (TX FIFO usable; the write flushes both FIFOs), X0 and g are put and
 * pulled (X = RF_RX_ENV_X0, OSR = g), and the configured SHIFTCTRL is
 * restored (joined again, flushed again). Then PC = idle, DMA, enable: the
 * enable is the time base of the first word (word 0 = START). */
bool __time_critical_func(rf_capture_env_start)(uint32_t *buf, uint32_t max, uint32_t gap_cyc)
{
    if (s_env_armed) {
        (void)rf_capture_env_stop();
    }
    const uintptr_t base = (uintptr_t)buf;
    if (s_env_off < 0 || s_env_dma < 0 || !capture_dma_range_valid(base, max) ||
        !dma_channel_idle((uint)s_env_dma)) {
        return false;
    }
    PIO rp = RF_READER_RX_PIO;
    const uint sm = RF_READER_ENV_SM;

    pio_sm_set_enabled(rp, sm, false);
    pio_sm_restart(rp, sm);
    const uint32_t sc = rp->sm[sm].shiftctrl;
    rp->sm[sm].shiftctrl = sc & ~PIO_SM0_SHIFTCTRL_FJOIN_RX_BITS;
    rp->txf[sm] = RF_RX_ENV_X0;
    rp->txf[sm] = rf_rx_env_gap_counts(gap_cyc);   /* constant divisor: shifts only */
    pio_sm_exec(rp, sm, s_env_pull);
    pio_sm_exec(rp, sm, s_env_mov_x);
    pio_sm_exec(rp, sm, s_env_pull);
    rp->sm[sm].shiftctrl = sc;
    pio_sm_exec(rp, sm, s_env_jmp);

    dma_channel_configure((uint)s_env_dma, &s_env_dma_cfg, buf, &rp->rxf[sm],
                          dma_encode_transfer_count(max), true);
    s_env_max = max;
    s_env_base = base;
    s_env_armed = true;
    pio_sm_set_enabled(rp, sm, true);
    return true;
}

uint32_t rf_capture_env_count_cycles(void)
{
    return RF_RX_ENV_COUNT_CYCLES;
}

uint32_t rf_capture_env_offset_start(void)
{
    return RF_RX_ENV_OFFSET_START;
}

uint32_t rf_capture_env_offset_end(void)
{
    return RF_RX_ENV_OFFSET_END;
}

uint32_t rf_capture_env_gap_eff_cycles(uint32_t gap_cyc)
{
    return RF_RX_ENV_GAP_BASE_CYCLES + RF_RX_ENV_GAP_STEP_CYCLES * rf_rx_env_gap_counts(gap_cyc);
}

/* ---------------- tag-on sniff meters (docs/m3-design.md §8.2, M3-S6) ----------------
 * App images only (#if RF2040_APP, D-S6.8): in a demo image even gc'd functions renumber the linker's input
 * sections, which permutes the flash veneer block and breaks the demo images' byte identity.
 * Flash, not timed: none of the functions above changes (codegen gate, §12.3). The env channel is
 * re-armed in write-ring mode; the pause meter (PIO1 SM0) gets a DMA write ring of its own on a channel
 * claimed here and released at stop (D-S6.1: the CPU cannot pop an 8-deep FIFO while it decodes a card
 * burst in one rf_rx14a_decode call). Both SMs are enabled back to back by rf_sniff_meters_start. */

#if RF2040_APP
static bool s_env_ring_on;        /* env channel armed in write-ring mode */
static int s_pw_dma = -1;         /* pause ring channel (claimed by rf_capture_pause_ring_start) */
static bool s_pw_ring_on;

bool rf_capture_env_ring_start(uint32_t *ring, uint32_t ring_log2_bytes, uint32_t gap_cyc)
{
    if (s_env_off < 0 || s_env_dma < 0 || ring == NULL || ring_log2_bytes < 4u || ring_log2_bytes > 15u ||
        ((uintptr_t)ring & ((1u << ring_log2_bytes) - 1u)) != 0u) {
        return false;
    }
    if (s_env_armed) {
        (void)rf_capture_env_stop();
    }
    rf_capture_env_ring_stop();
    if (!dma_channel_idle((uint)s_env_dma)) {
        return false;
    }
    PIO rp = RF_READER_RX_PIO;
    const uint sm = RF_READER_ENV_SM;
    /* the arm sequence of rf_capture_env_start: X = X0, OSR = g, PC = idle */
    pio_sm_set_enabled(rp, sm, false);
    pio_sm_restart(rp, sm);
    const uint32_t sc = rp->sm[sm].shiftctrl;
    rp->sm[sm].shiftctrl = sc & ~PIO_SM0_SHIFTCTRL_FJOIN_RX_BITS;
    rp->txf[sm] = RF_RX_ENV_X0;
    rp->txf[sm] = rf_rx_env_gap_counts(gap_cyc);
    pio_sm_exec(rp, sm, s_env_pull);
    pio_sm_exec(rp, sm, s_env_mov_x);
    pio_sm_exec(rp, sm, s_env_pull);
    rp->sm[sm].shiftctrl = sc;
    pio_sm_exec(rp, sm, s_env_jmp);
    rp->fdebug = 1u << (PIO_FDEBUG_RXSTALL_LSB + sm);
    dma_channel_config c = s_env_dma_cfg;
    channel_config_set_ring(&c, true, ring_log2_bytes);
    dma_channel_configure((uint)s_env_dma, &c, ring, &rp->rxf[sm], 0xFFFFFFFFu, true);
    s_env_ring_on = true;
    return true;   /* SM still disabled: rf_sniff_meters_start enables it */
}

uint32_t rf_capture_env_ring_pos(void)
{
    return s_env_ring_on ? 0xFFFFFFFFu - dma_hw->ch[(uint)s_env_dma].transfer_count : 0u;
}

void rf_capture_env_ring_stop(void)
{
    if (s_env_off >= 0) {
        pio_sm_set_enabled(RF_READER_RX_PIO, RF_READER_ENV_SM, false);
    }
    if (!s_env_ring_on) {
        return;
    }
    s_env_ring_on = false;
    dma_abort_bounded((uint)s_env_dma);
}

bool rf_capture_pause_ring_start(uint32_t *ring, uint32_t ring_log2_bytes)
{
    if (s_tag_off < 0 || ring == NULL || ring_log2_bytes < 4u || ring_log2_bytes > 15u ||
        ((uintptr_t)ring & ((1u << ring_log2_bytes) - 1u)) != 0u) {
        return false;
    }
    rf_capture_pause_ring_stop();
    if (s_pw_dma < 0) {
        s_pw_dma = dma_claim_unused_channel(false);
        if (s_pw_dma < 0) {
            return false;
        }
    }
    PIO tp = RF_TAG_RX_PIO;
    const uint sm = RF_TAG_RX_SM;
    /* rf_tag_rx_start's SM preparation: stopped, PC = entry, FIFO and the RXSTALL flag cleared */
    pio_sm_set_enabled(tp, sm, false);
    pio_sm_restart(tp, sm);
    pio_sm_clear_fifos(tp, sm);
    pio_sm_exec(tp, sm, pio_encode_jmp((uint)s_tag_off + rf_rx_pause_offset_entry));
    tp->fdebug = 1u << (PIO_FDEBUG_RXSTALL_LSB + sm);
    dma_channel_config c = dma_channel_get_default_config((uint)s_pw_dma);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
    channel_config_set_read_increment(&c, false);
    channel_config_set_write_increment(&c, true);
    channel_config_set_dreq(&c, pio_get_dreq(tp, sm, false));
    channel_config_set_high_priority(&c, true);
    channel_config_set_ring(&c, true, ring_log2_bytes);
    dma_channel_configure((uint)s_pw_dma, &c, ring, &tp->rxf[sm], 0xFFFFFFFFu, true);
    s_pw_ring_on = true;
    return true;
}

uint32_t rf_capture_pause_ring_pos(void)
{
    return s_pw_ring_on ? 0xFFFFFFFFu - dma_hw->ch[(uint)s_pw_dma].transfer_count : 0u;
}

void rf_capture_pause_ring_stop(void)
{
    if (s_tag_off >= 0) {
        pio_sm_set_enabled(RF_TAG_RX_PIO, RF_TAG_RX_SM, false);
    }
    if (!s_pw_ring_on) {
        return;
    }
    s_pw_ring_on = false;
    dma_abort_bounded((uint)s_pw_dma);
}

void rf_capture_pause_ring_release(void)
{
    rf_capture_pause_ring_stop();
    if (s_pw_dma >= 0) {
        dma_channel_unclaim((uint)s_pw_dma);
        s_pw_dma = -1;
    }
}

/* SRAM (M3-S6 review fix): from flash, GCC loaded the PIO1 address from a literal pool after the first
 * store, so an XIP miss (or two, with core1's fetches) fell between the enables: ~246 clk = 9.8/fc of
 * cross-channel skew at ratio 25 on a cold cache (m0sim). Here the code and its literals are in SRAM and
 * both addresses and values are in registers before CPSID; the two STRs are adjacent in one asm block, so
 * the skew is the first STR's bus cycle (check_sniff.py gate G5: <= 8 clk with every flash fetch missing;
 * build.sh: check_ramfunc root, no flash literal). Not a timed codegen root (not in the baseline). */
bool __not_in_flash_func(rf_sniff_meters_start)(void)
{
    if (!s_env_ring_on || !s_pw_ring_on) {
        return false;
    }
    /* back to back: PIO0 SM1 enable, then PIO1 SM0 enable + its divider phase reset (÷RF_RX_PAUSE_CLKDIV) */
    io_rw_32 *const env_set = hw_set_alias(&RF_READER_RX_PIO->ctrl);
    io_rw_32 *const pw_set = hw_set_alias(&RF_TAG_RX_PIO->ctrl);
    const uint32_t env_en = 1u << (PIO_CTRL_SM_ENABLE_LSB + RF_READER_ENV_SM);
    const uint32_t pw_en = (1u << (PIO_CTRL_SM_ENABLE_LSB + RF_TAG_RX_SM)) |
                           (1u << (PIO_CTRL_CLKDIV_RESTART_LSB + RF_TAG_RX_SM));
    uint32_t pm;
    __asm volatile(
        "mrs   %[pm], primask\n\t"
        "cpsid i\n\t"
        "str   %[ev], [%[ea]]\n\t"
        "str   %[pv], [%[pa]]\n\t"
        "msr   primask, %[pm]\n\t"
        : [pm] "=&l"(pm)
        : [ev] "l"(env_en), [ea] "l"(env_set), [pv] "l"(pw_en), [pa] "l"(pw_set)
        : "memory");
    return true;
}

bool rf_capture_pause_overrun(void)
{
    return (RF_TAG_RX_PIO->fdebug & (1u << (PIO_FDEBUG_RXSTALL_LSB + RF_TAG_RX_SM))) != 0u;
}

bool rf_capture_env_overrun(void)
{
    return (RF_READER_RX_PIO->fdebug & (1u << (PIO_FDEBUG_RXSTALL_LSB + RF_READER_ENV_SM))) != 0u;
}
#endif /* RF2040_APP */

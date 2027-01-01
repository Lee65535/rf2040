// SPDX-License-Identifier: MIT
/* Tag front end (docs/m2a-design.md §2, §9; rf_tag.h has the contract).
 * FR-14A-2, BEH-CAP-2, BEH-RF-4, FR-ARCH-2 (SRAM), NFR-4 (bounded waits).
 *
 * Clean-room: fresh implementation from the RP2040 register model (PIO
 * CTRL/FSTAT/FDEBUG/SMx_INSTR, PWM CSR/DIV/TOP/CTR, IO_BANK0 FUNCSEL) and
 * the rf2040 PIO programs (src/pio/rf_rx_pause.pio, rf_tx_manchester.pio).
 *
 * Everything that runs during a session is __time_critical_func and uses
 * only static-inline SDK helpers (pio_sm_exec, pio_sm_clear_fifos,
 * hw_set_bits/hw_clear_bits, save_and_disable_interrupts, pio_encode_*) or
 * direct register access; the MOD pin (rf_board.modulate) is switched
 * between SIO and PIO1 with direct IO_BANK0/SIO writes
 * (pio_gpio_init()/rf_modulate_init() live in flash).
 *
 * Board (docs/board-design.md §3): every pin number comes from rf_board at
 * rf_tag_init(); the session code never reads rf_board or a flash table,
 * it uses the masks/pointers/shift cached in s_hw (RAM) there, so the hot
 * paths cost the same cycles on the Pico and on the RP2040-Zero.
 *
 * TX re-arm (no reliance on the OSR state after SM_RESTART): restart, then
 * exec `set pins|pindirs, 0` (load off), `mov osr, null` (OSR full, count
 * 0), `out null, 32` (OSR empty, count 32: never stalls because the OSR was
 * full, and the FIFO is empty so autopull cannot refill it) and `jmp
 * <start>`. The next enable therefore autopulls word 0 at the first OUT,
 * exactly the state rf_tx_manchester.pio's LEAD_CYCLES = 3 was simulated
 * from. */
#include <stddef.h>                  /* offsetof */

#include "pico/stdlib.h"
#include "hardware/pio.h"
#include "hardware/pwm.h"
#include "hardware/sync.h"
#include "hardware/structs/io_bank0.h"
#include "hardware/gpio.h"            /* GPIO_IRQ_* (enum values only) */
#include "hardware/structs/sio.h"
#include "hardware/structs/timer.h"

#include "rf2040_pins.h"
#include "rf_board.h"               /* rf_board.tag_rx / .modulate (init only) */
#include "rf_board_derive.h"        /* rf_tag_pins_derive (init only) */
#include "rp2040_gpio_fn.h"         /* RP2040_INTR_REG / _SHIFT, RP2040_PWM_SLICE */
#include "rf_tag.h"
#include "rf_capture.h"

#include "rf_ratio.h"                /* RF_SYS_PER_FC, dividers, cycle -> tick */
#include "rf_rx_pause.pio.h"        /* generated: rf_rx_pause_offset_entry, COUNT_* */
#include "rf_tx_manchester.pio.h"   /* generated: add/program_init, LEAD/HALF */
#include "rf_tx_felica.pio.h"       /* generated: FeliCa TX (SM2), LEAD/HALF */
#include "rf_tx_chip.pio.h"         /* generated: ISO 14443B chip TX (SM2), LEAD/CYCLES */
#include "rf_rx_env.pio.h"          /* generated: env meter (14B tag RX on PIO0 SM2) */

/* Same defaults as capture.c (which loads and configures the pause SM). */
#ifndef RF_TAG_RX_PIO
#define RF_TAG_RX_PIO pio1
#endif
#ifndef RF_TAG_RX_SM
#define RF_TAG_RX_SM  0u
#endif
#define RF_TAG_TX_SM  1u            /* m2a-design §1: PIO1 SM1 */

#define TAG_PIO RF_TAG_RX_PIO
#define RX_SM   RF_TAG_RX_SM
#define TX_SM   RF_TAG_TX_SM
#define TB      RF_TAG_TIMEBASE_SLICE

/* ---- contract cross-checks: clock ratio (rf_ratio.h) and the generated
 * PIO headers. The dividers are passed to the *_program_init() helpers
 * (rf_rx_pause: capture.c, rf_tx_manchester: below); the tag tick stays
 * 67.8 MHz = 5 ticks per 1/fc at every ratio, so every tick constant is
 * ratio-independent and only CPU work (clk_sys) converts. ---- */
_Static_assert(RF_SYS_PER_FC % RF_TAG_TICKS_PER_FC == 0,
               "integer tick divider: RF_SYS_PER_FC must be a multiple of 5");
_Static_assert(RF_TAG_TICKS_PER_FC == RF_TAG_TICKS_PER_FC_RATIO,
               "tag_rx_decode.h and rf_ratio.h agree on 5 ticks per 1/fc");
_Static_assert(RF_RX_PAUSE_CLKDIV == RF_TAG_TIMEBASE_DIV,
               "time base must tick with the pause meter");
_Static_assert(RF_TAG_TIMEBASE_DIV == RF_SYS_PER_TAG_TICK &&
               RF_RX_PAUSE_CLKDIV * RF_TAG_TICKS_PER_FC == (uint32_t)RF_SYS_PER_FC,
               "pause meter and time base: 5 ticks per 1/fc");
_Static_assert(RF_TAG_TIMEBASE_DIV >= 1u && RF_TAG_TIMEBASE_DIV <= 255u,
               "PWM DIV_INT is 8 bits");
_Static_assert(RF_RX_PAUSE_COUNT_CYCLES == 2u && RF_RX_PAUSE_COUNT_OFFSET == 5u,
               "rf_tag_interval_ticks() hard-codes 2*w + 5");
_Static_assert(RF_TX_MANCHESTER_CLKDIV == (uint32_t)RF_SYS_PER_FC &&
               RF_TX_MANCHESTER_CLKDIV <= 0xFFFFu,
               "TX SM: 1 cycle per 1/fc (16-bit integer divider)");
_Static_assert(RF_SYSCLK_KHZ_NOMINAL / RF_TAG_TIMEBASE_DIV >= 64000u,
               "rf_tag_tx_at(): ticks >> 6 must not under-estimate us (>= 64 ticks per us)");
_Static_assert(RF_TAG_TX_LEAD_TICKS == RF_TX_MANCHESTER_LEAD_CYCLES * RF_TAG_TICKS_PER_FC,
               "RF_TAG_TX_LEAD_TICKS = LEAD_CYCLES (1/fc) * 5 ticks");
_Static_assert(RF_TAG_HALF_TICKS == RF_TX_MANCHESTER_HALF_CYCLES * RF_TAG_TICKS_PER_FC,
               "half-bit = 64/fc = 320 ticks");
_Static_assert(TX_SM != RX_SM, "TX and RX need their own SMs");
_Static_assert(RF_TAG_PAUSE_END_QUAL_TICKS >= RF_RX_PAUSE_QUAL_TICKS,
               "a pause end must stay high at least as long as a pause must stay low");
/* Pause-end slack in the QUAL rule of rf_tag_engine.h ("W_MAX - W_MIN_MEAS +
 * latency + start lag - truncation", formerly a literal + 5): the rise -> E
 * latency is CPU time, PE_LATENCY_CYC = RF_TAG_PAUSE_END_LAT_MAX_CYC (13
 * clk_sys, to the END of the counter's APB load: it already includes the
 * load, no extra term; from the phase-A asm below, measured by tools/m0sim),
 * converted at RF_SYS_PER_TAG_TICK clk_sys per tick; the start lag (2-tick
 * PIO sampling) and the truncation are in ticks: 3 + 2 - 1 = 4 ticks at
 * ÷5, 7 + 2 - 1 = 8 at ÷2. W_MIN_MEAS carries the same latency
 * (plausibility bounds the pin's pause), so the rule is 140 - 3 + 4 = 141
 * | 140 - 7 + 8 = 141 <= 150 at both ratios: the latency no longer eats
 * the QUAL margin (the FDT budget in rf_tag_engine.h bounds it instead). */
#define PE_LATENCY_CYC     RF_TAG_PAUSE_END_LAT_MAX_CYC
#define PE_START_LAG_TICKS 2u
#define PE_SLACK_TICKS (RF_TICKS_CEIL_OF_CYC(PE_LATENCY_CYC) + PE_START_LAG_TICKS - 1u)
_Static_assert(RF_TAG_PAUSE_END_QUAL_TICKS >= RF_TAG_PAUSE_W_MAX_TICKS - RF_TAG_PAUSE_W_MIN_MEAS_TICKS +
                                              PE_SLACK_TICKS,
               "no non-final rise of a plausible pause may give a plausible width (rf_tag_engine.h)");
_Static_assert(RF_TAG_PAUSE_END_QUAL_TICKS < 0x8000u, "16-bit counter difference");
_Static_assert(RF_TAG_PAUSE_END_TMAX_TICKS < 0x8000u, "16-bit counter difference (probe wall-clock bound)");
_Static_assert(TB < NUM_PWM_SLICES && TB != RF_METRONOME_SLICE &&
               TB != RP2040_PWM_SLICE(RF_PICO_CARRIER_A) && TB != RP2040_PWM_SLICE(RF_PICO_DAC) &&
               TB != RP2040_PWM_SLICE(RF_ZERO_CARRIER_A) && TB != RP2040_PWM_SLICE(RF_ZERO_DAC),
               "time base needs its own PWM slice on both boards");

_Static_assert(RF_IRQ_LEVEL_LOW == GPIO_IRQ_LEVEL_LOW && RF_IRQ_LEVEL_HIGH == GPIO_IRQ_LEVEL_HIGH &&
                   RF_IRQ_EDGE_LOW == GPIO_IRQ_EDGE_FALL && RF_IRQ_EDGE_HIGH == GPIO_IRQ_EDGE_RISE &&
                   RP2040_NUM_GPIO == NUM_BANK0_GPIOS,
               "rf_board_derive.h INTR nibble / GPIO count must match the SDK");

#define TX_FIFO_DEPTH      8u      /* joined TX FIFO */
#define MAX_HALVES     65535u      /* keeps every bound below in 32 bits */
/* Last stretch before the TX enable (rf_tag_tx_at() step 3): no FIFO
 * draining, only a tight counter poll. Sized in CPU time: it must exceed
 * one iteration of the far loop (tb_now + drain_pauses + timer check:
 * ~30 clk_sys empty, ~12 more per drained word), else that loop can step
 * past e16 and the enable is late with no tight phase at all. 120 clk_sys
 * = 24 ticks at ÷5, 60 ticks at ÷2. */
#define TIGHT_SPIN_CYC   120u
#define TIGHT_SPIN_TICKS ((int32_t)RF_TICKS_CEIL_OF_CYC(TIGHT_SPIN_CYC))
/* Bound of the tight poll (NFR-4), in iterations of >= TIGHT_ITER_MIN_CYC
 * clk_sys (APB counter load + compare + branches). The window is fixed in
 * clk_sys, so the iterations it needs (<= 120 / 5 = 24) are the same at
 * every ratio; 256 leaves > 8x margin (a stopped time base costs
 * >= 1280 clk_sys: 3.8 us at 339 MHz, 9.4 us at 135.6 MHz). */
#define TIGHT_ITER_MIN_CYC 5u
#define TIGHT_SPIN_MAX   256u
#define END_MARGIN_TICKS   4u      /* past the end of the last half before disabling */
#define TX_MARGIN_US     100u
/* Worst-case CPU time from rf_tag_tx_at() entry to the late check's
 * counter read (IRQ mask, timer read, preload of 8 FIFO words, e16): the
 * caller's minimum lead RF_TAG_TX_MIN_AHEAD_TICKS (rf_tag_engine.h) must
 * cover it in ticks, else an answer scheduled at the minimum is
 * RF_TIMEOUT (late) by construction. Counted on the disassembly of the
 * 10 fc tag build (pico-sdk 2.3.1, -O3): ~90 instructions, ~130 clk_sys
 * plus bus waits of the 8 PIO stores and 2 APB loads and the masked-tail
 * detour, ~160 clk_sys; 300 leaves margin for code generation. 60 ticks at
 * ÷5, 150 at ÷2 (RF_TAG_TX_MIN_AHEAD_TICKS = RF_TICKS_CEIL_OF_CYC(1356 clk)
 * = 272 | 678 ticks covers both). */
#define TX_SETUP_MAX_CYC 300u

_Static_assert(TIGHT_SPIN_TICKS >= 1 && (uint32_t)TIGHT_SPIN_TICKS < 0x8000u, "tight window");
_Static_assert(TIGHT_SPIN_MAX * TIGHT_ITER_MIN_CYC >=
               8u * (uint32_t)TIGHT_SPIN_TICKS * RF_SYS_PER_TAG_TICK,
               "tight poll bound covers the tight window (>= 8x) at this ratio");
_Static_assert(RF_TAG_TX_MIN_AHEAD_TICKS >= RF_TICKS_CEIL_OF_CYC(TX_SETUP_MAX_CYC),
               "RF_TAG_TX_MIN_AHEAD_TICKS must cover rf_tag_tx_at()'s setup (CPU cycles)");

#define RXEMPTY_BIT  (1u << (PIO_FSTAT_RXEMPTY_LSB + RX_SM))
#define TXFULL_BIT   (1u << (PIO_FSTAT_TXFULL_LSB + TX_SM))
#define TXEMPTY_BIT  (1u << (PIO_FSTAT_TXEMPTY_LSB + TX_SM))
#define RXSTALL_BIT  (1u << (PIO_FDEBUG_RXSTALL_LSB + RX_SM))
#define TXSTALL_BIT  (1u << (PIO_FDEBUG_TXSTALL_LSB + TX_SM))
#define FDEBUG_SM(sm) ((1u << (PIO_FDEBUG_TXSTALL_LSB + (sm))) | \
                       (1u << (PIO_FDEBUG_TXOVER_LSB + (sm))) |  \
                       (1u << (PIO_FDEBUG_RXUNDER_LSB + (sm))) | \
                       (1u << (PIO_FDEBUG_RXSTALL_LSB + (sm))))

#define TAG_INLINE static inline __attribute__((always_inline))

static bool     s_ready;
static uint32_t s_rx_jmp;     /* jmp rf_rx_pause entry */
static uint32_t s_tx_jmp;     /* jmp rf_tx_manchester start */
static uint32_t s_tx_off_ins; /* set pins, 0 | set pindirs, 0 (load off) */
static uint32_t s_tx_mov_osr; /* mov osr, null */
static uint32_t s_tx_out32;   /* out null, 32 */
static uint32_t s_skipped;    /* rf_tag_rx_take_skipped() */

/* Board-derived hot-path state (RAM), filled by rf_tag_init() from
 * rf_board (docs/board-design.md §3). One struct, so the probe and the MOD
 * pin switches reach every field from one base register (ldr #imm). */
static struct {
    uint32_t  pe_sh;       /* 31 - tag_rx: pin bit -> sign bit (lsls t, sh) */
    io_rw_32 *pe_intr;     /* &io_bank0_hw->intr[RP2040_INTR_REG(tag_rx)] */
    uint32_t  pe_fell;     /* EDGE_LOW of tag_rx in that register */
    uint32_t  pe_dip;      /* EDGE_LOW | LEVEL_LOW of tag_rx */
    uint32_t  mod_mask;    /* 1u << modulate (SIO) */
    io_rw_32 *mod_ctrl;    /* &io_bank0_hw->io[modulate].ctrl */
} s_hw;

/* ---------------- inline helpers (SRAM-safe) ---------------- */

TAG_INLINE uint16_t tb_now(void)
{
    return (uint16_t)pwm_hw->slice[TB].ctr;
}

TAG_INLINE uint32_t now_us(void)
{
    return timer_hw->timerawl;
}

/* Pause words that arrive while TX runs are summed (time base) and
 * dropped. Bounded: the FIFO holds at most 8 words, plus what arrives
 * meanwhile (>= 20 ticks apart). */
TAG_INLINE void drain_pauses(void)
{
    for (uint32_t k = 0; k < 2u * TX_FIFO_DEPTH; k++) {
        if (TAG_PIO->fstat & RXEMPTY_BIT) {
            break;
        }
        s_skipped += rf_tag_interval_ticks(TAG_PIO->rxf[RX_SM]);
    }
}

/* TX SM: stopped, FIFO empty, flags clear, load off, PC = start, OSR empty. */
TAG_INLINE void tx_rearm(void)
{
    PIO pio = TAG_PIO;
    hw_clear_bits(&pio->ctrl, 1u << (PIO_CTRL_SM_ENABLE_LSB + TX_SM));
    pio_sm_clear_fifos(pio, TX_SM);
    hw_set_bits(&pio->ctrl, 1u << (PIO_CTRL_SM_RESTART_LSB + TX_SM));
    pio_sm_exec(pio, TX_SM, s_tx_off_ins);
    pio_sm_exec(pio, TX_SM, s_tx_mov_osr);
    pio_sm_exec(pio, TX_SM, s_tx_out32);
    pio_sm_exec(pio, TX_SM, s_tx_jmp);
    pio->fdebug = FDEBUG_SM(TX_SM);   /* write-1-to-clear */
}

/* MOD pin -> PIO1 with load off on both sides of the switch: SIO first
 * (the pin is SIO-driven until the FUNCSEL write), PIO's own pin state is
 * load off since tx_rearm(). Pad settings (drive, IE) stay as
 * rf_modulate_init() left them. Mask and CTRL pointer: s_hw (RAM). */
TAG_INLINE void mod_to_pio(void)
{
    const uint32_t m = s_hw.mod_mask;
#if RF_MODULATE_HIZ_OFF
    sio_hw->gpio_oe_clr = m;   /* Hi-Z = load off */
#else
    sio_hw->gpio_clr = m;      /* low = load off */
#endif
    *s_hw.mod_ctrl = (uint32_t)GPIO_FUNC_PIO1 << IO_BANK0_GPIO0_CTRL_FUNCSEL_LSB;
}

/* MOD pin back to SIO in the rf_modulate_init() state: OUT = 0, OE = 1
 * (push-pull, load off) or OE = 0 (HIZ variant, load off). */
TAG_INLINE void mod_to_sio(void)
{
    const uint32_t m = s_hw.mod_mask;
    sio_hw->gpio_clr = m;
#if RF_MODULATE_HIZ_OFF
    sio_hw->gpio_oe_clr = m;
#else
    sio_hw->gpio_oe_set = m;
#endif
    *s_hw.mod_ctrl = (uint32_t)GPIO_FUNC_SIO << IO_BANK0_GPIO0_CTRL_FUNCSEL_LSB;
}

/* ---------------- init (flash) ---------------- */

bool rf_tag_init(void)
{
    if (s_ready) {
        return true;
    }
    const int rx_off = rf_capture_tag_offset();
    if (rx_off < 0) {
        return false;   /* rf_capture_init() first */
    }
    PIO pio = TAG_PIO;
    const bool oe_mode = (RF_MODULATE_HIZ_OFF != 0);
    /* Board-derived values: the pure derivation the host tests link too
     * (src/board/rf_board_derive.c). */
    rf_tag_pins_t d;
    if (!rf_tag_pins_derive(&rf_board, &d) || pio_sm_is_claimed(pio, TX_SM)) {
        return false;   /* rf_board_init() first (table pins are < 30) */
    }
    const uint32_t mod = d.mod_pin;
    const int off = rf_tx_manchester_add(pio, oe_mode);
    if (off < 0) {
        return false;
    }
    pio_sm_claim(pio, TX_SM);
    if (!rf_tx_manchester_program_init(pio, TX_SM, (uint)off, (uint)mod, oe_mode,
                                       RF_TX_MANCHESTER_CLKDIV)) {
        return false;
    }

    /* Board-derived hot-path state (the session never reads rf_board). */
    s_hw.pe_sh = d.pe_sh;
    s_hw.pe_intr = &io_bank0_hw->intr[d.pe_intr_reg];
    s_hw.pe_fell = d.pe_fell;
    s_hw.pe_dip = d.pe_dip;
    s_hw.mod_mask = d.mod_mask;
    s_hw.mod_ctrl = &io_bank0_hw->io[mod].ctrl;

    s_rx_jmp = pio_encode_jmp((uint)rx_off + rf_rx_pause_offset_entry);
    s_tx_jmp = pio_encode_jmp((uint)off);
    s_tx_off_ins = oe_mode ? pio_encode_set(pio_pindirs, 0u) : pio_encode_set(pio_pins, 0u);
    s_tx_mov_osr = pio_encode_mov(pio_osr, pio_null);
    s_tx_out32 = pio_encode_out(pio_null, 32u);

    /* Time base: headless, free-running, ÷RF_TAG_TIMEBASE_DIV (67.8 MHz),
     * TOP 0xFFFF, stopped. */
    pwm_config c = pwm_get_default_config();
    pwm_config_set_clkdiv_int(&c, RF_TAG_TIMEBASE_DIV);
    pwm_config_set_wrap(&c, 0xFFFFu);
    pwm_init(TB, &c, false);
    pwm_set_irq_enabled(TB, false);

    tx_rearm();
    s_skipped = 0;
    s_ready = true;
    return true;
}

/* ---------------- session (SRAM) ---------------- */

void __time_critical_func(rf_tag_rx_start)(void)
{
    if (!s_ready) {
        return;
    }
    PIO pio = TAG_PIO;
    const uint32_t irq = save_and_disable_interrupts();

    /* Everything stopped, TX re-armed (load off at the PIO), MOD -> PIO. */
    hw_clear_bits(&pio->ctrl, (1u << (PIO_CTRL_SM_ENABLE_LSB + RX_SM)) |
                              (1u << (PIO_CTRL_SM_ENABLE_LSB + TX_SM)));
    pwm_hw->slice[TB].csr = 0u;   /* disabled, free-running, no invert */
    tx_rearm();
    mod_to_pio();

    /* Pause SM: PC = entry, shift/delay state and FIFO cleared, flags clear. */
    hw_set_bits(&pio->ctrl, 1u << (PIO_CTRL_SM_RESTART_LSB + RX_SM));
    pio_sm_clear_fifos(pio, RX_SM);
    pio_sm_exec(pio, RX_SM, s_rx_jmp);
    pio->fdebug = FDEBUG_SM(RX_SM);

    /* Time base: ÷RF_TAG_TIMEBASE_DIV, TOP 0xFFFF, counter 0. */
    pwm_hw->slice[TB].div = RF_TAG_TIMEBASE_DIV << PWM_CH0_DIV_INT_LSB;
    pwm_hw->slice[TB].top = 0xFFFFu;
    pwm_hw->slice[TB].ctr = 0u;
    s_skipped = 0;

    /* Back to back (RF_TAG_TB_OFFSET): SM0 enable + divider phase reset in
     * one PIO write, then the PWM enable. Addresses and values are formed
     * before the first store. */
    io_rw_32 *const pio_ctrl_set = hw_set_alias(&pio->ctrl);
    io_rw_32 *const tb_csr = &pwm_hw->slice[TB].csr;
    const uint32_t pio_en = (1u << (PIO_CTRL_SM_ENABLE_LSB + RX_SM)) |
                            (1u << (PIO_CTRL_CLKDIV_RESTART_LSB + RX_SM));
    const uint32_t tb_en = PWM_CH0_CSR_EN_BITS;
    __compiler_memory_barrier();
    *pio_ctrl_set = pio_en;
    *tb_csr = tb_en;

    restore_interrupts(irq);
}

void __time_critical_func(rf_tag_rx_stop)(void)
{
    if (!s_ready) {
        return;
    }
    PIO pio = TAG_PIO;
    const uint32_t irq = save_and_disable_interrupts();
    hw_clear_bits(&pio->ctrl, (1u << (PIO_CTRL_SM_ENABLE_LSB + RX_SM)) |
                              (1u << (PIO_CTRL_SM_ENABLE_LSB + TX_SM)));
    pwm_hw->slice[TB].csr = 0u;
    tx_rearm();     /* PIO-side load off */
    mod_to_sio();   /* SIO-side load off, FUNCSEL SIO */
    restore_interrupts(irq);
}

bool __time_critical_func(rf_tag_rx_pop)(uint32_t *word)
{
    if (word == NULL || (TAG_PIO->fstat & RXEMPTY_BIT)) {
        return false;
    }
    *word = TAG_PIO->rxf[RX_SM];
    return true;
}

/* Pause-end probe: the loop is shared with the host mock (rf_tag_pe.h, rise
 * qualification and bound documented there). Phase A is pin-only (SIO is
 * single-cycle IOPORT, no APB access per poll) so its period, and with it
 * the end latency, is as short as possible. Phase B watches the IO_BANK0
 * raw INTR bits of the pin (APB): EDGE_LOW is latched on every falling
 * transition of the synchronised input whatever the FUNCSEL (PIO1 here)
 * and whether or not the IRQ is enabled (host_detect.c relies on the same
 * latches), LEVEL_LOW is the current level; nothing else uses the tag-RX
 * pin's GPIO interrupt. The ARM is a write-1-to-clear of EDGE_LOW only,
 * followed by a read-back from the same APB slave so that the clear has
 * taken effect before the next pin sample matters (no reliance on how the
 * bus orders a store against later IOPORT loads). */
/* Board-derived operands, loaded from s_hw (RAM) once per probe call into
 * locals (RF_TAG_PE_DECL): INTR register pointer, FELL bit, DIP mask and
 * the pin's shift into the sign bit. */
#define RF_TAG_PE_DECL                                                          \
    io_rw_32 *const pe_ctr = &pwm_hw->slice[TB].ctr;                            \
    io_rw_32 *const pe_intr = s_hw.pe_intr;                                     \
    const uint32_t pe_fell = s_hw.pe_fell;                                      \
    const uint32_t pe_dip = s_hw.pe_dip;                                        \
    const uint32_t pe_sh = s_hw.pe_sh;
#define RF_TAG_PE_QUEUED() ((TAG_PIO->fstat & RXEMPTY_BIT) == 0u)
/* pin bit shifted into the sign bit: lsls (by register) + bmi/bpl */
#define RF_TAG_PE_HIGH()   ((int32_t)(sio_hw->gpio_in << pe_sh) < 0)
#define RF_TAG_PE_CTR()    ((uint16_t)*pe_ctr)
/* Phase A + c0 (rf_tag_pe.h RF_TAG_PE_POLL_A) in a fixed instruction order:
 * the end latency RF_TAG_PAUSE_END_LAT_MIN/MAX_CYC (rf_tag_engine.h) is
 * derived from THIS code. In C, GCC kept the loop counter twice (8-cycle
 * loop) and scheduled register moves between the high sample's branch and
 * the counter load (14..21 clk_sys rise -> counter read, measured on the
 * M0+ cycle model, against the documented 14). M0+ cycles:
 *   1: subs k,#1 (1) | beq 2f (1) | ldr t,[sio,#gpio_in] (1, IOPORT) |
 *      lsls t,sh (1, register shift) | bpl 1b (2 taken) -> 6-cycle poll
 *      ldr c,[ctr] (APB: 2 + 2 wait states)              -> exit 1 + 1 + 4
 * The pin bit is shifted into N by a REGISTER shift (sh = 31 - tag_rx,
 * preloaded from s_hw before the loop: the pin is a run-time board
 * parameter, 15 on the Pico, 0 on the RP2040-Zero), same 1 cycle as the
 * former immediate form; no mask register. Every operand is a low register
 * (Thumb-1 lsls Rdn, Rm needs both low). tools/m0sim/check_budget.py
 * measures the loop period, the high sample -> counter read distance and
 * the rise -> counter read latency on the built ELF, for both boards
 * (--board pico|zero), and fails if they exceed the documented values. */
_Static_assert(offsetof(sio_hw_t, gpio_in) == 4u, "SIO GPIO_IN at +4 (ldr immediate)");
_Static_assert(RF_PICO_TAG_RX <= 31u && RF_ZERO_TAG_RX <= 31u,
               "pin bit -> sign bit: lsls by (31 - pin)");
#define RF_TAG_PE_POLL_A(k, c0w)                                                \
    do {                                                                        \
        uint32_t pe_t_;                                                         \
        __asm__ volatile(".syntax unified\n\t"                                 \
                         "1: subs %[kk], %[kk], #1\n\t"                         \
                         "beq 2f\n\t"                                           \
                         "ldr %[t], [%[sio], #4]\n\t"                           \
                         "lsls %[t], %[t], %[sh]\n\t"                           \
                         "bpl 1b\n\t"                                           \
                         "ldr %[c], [%[ctr]]\n"                                 \
                         "2:"                                                   \
                         : [kk] "+l"(k), [t] "=&l"(pe_t_), [c] "=l"(c0w)         \
                         : [sio] "l"(sio_hw), [ctr] "l"(pe_ctr), [sh] "l"(pe_sh)  \
                         : "cc", "memory");                                     \
    } while (0)
#define RF_TAG_PE_ARM()    do { *pe_intr = pe_fell; (void)*pe_intr; } while (0)
#define RF_TAG_PE_FELL()   ((*pe_intr & pe_fell) != 0u)
#define RF_TAG_PE_DIPPED() ((*pe_intr & pe_dip) != 0u)
#include "rf_tag_pe.h"

bool __time_critical_func(rf_tag_rx_pause_end)(uint16_t *end16)
{
    if (!s_ready || end16 == NULL) {
        return false;
    }
    return rf_tag_pe_probe(end16) == RF_TAG_PE_OK;
}

bool __time_critical_func(rf_tag_rx_overrun)(void)
{
    return (TAG_PIO->fdebug & RXSTALL_BIT) != 0u;
}

uint16_t __time_critical_func(rf_tag_now16)(void)
{
    return tb_now();
}

bool __time_critical_func(rf_tag_rx_level)(void)
{
    return s_ready && (int32_t)(sio_hw->gpio_in << s_hw.pe_sh) < 0;
}

uint32_t __time_critical_func(rf_tag_rx_take_skipped)(void)
{
    const uint32_t s = s_skipped;
    s_skipped = 0;
    return s;
}

rf_status_t __time_critical_func(rf_tag_tx_at)(uint16_t start16, const uint32_t *words,
                                               uint32_t nhalves)
{
    if (!s_ready || words == NULL || nhalves == 0u || nhalves > MAX_HALVES) {
        return RF_PARAM;
    }
    PIO pio = TAG_PIO;
    const uint32_t nwords = (nhalves + 31u) >> 5;
    const uint32_t last = nwords - 1u;
    /* Unused tail bits of the last word are queued as 0 symbols (load off):
     * the SM may run a cycle or two into them before it is disabled. */
    const uint32_t last_mask = (nhalves & 31u) ? ((1u << (nhalves & 31u)) - 1u) : 0xFFFFFFFFu;
    const uint32_t irq = save_and_disable_interrupts();
    const uint32_t t0 = now_us();
    rf_status_t st = RF_OK;

    /* 1. preload (the SM is re-armed: stopped, FIFO empty, OSR empty) */
    uint32_t i = 0;
    for (; i < nwords && i < TX_FIFO_DEPTH; i++) {
        pio->txf[TX_SM] = (i == last) ? (words[i] & last_mask) : words[i];
    }

    /* 2. late check against the enable instant e16 */
    const uint16_t e16 = (uint16_t)(start16 - (uint16_t)RF_TAG_TX_LEAD_TICKS);
    const int32_t ahead = (int16_t)(uint16_t)(e16 - tb_now());
    if (ahead < -1) {
        tx_rearm();
        restore_interrupts(irq);
        return RF_TIMEOUT;
    }
    /* Bound for every wait below: start distance (ticks / 64 >= us, as
     * 67.8 ticks = 1 us at every clock ratio: the tick is clk_sys /
     * RF_TAG_TIMEBASE_DIV = 67.8 MHz, static-asserted above) + 5 us per
     * half (64/fc = 4.72 us) + margin. */
    const uint32_t limit_us = ((uint32_t)(ahead > 0 ? ahead : 0) >> 6) + nhalves * 5u + TX_MARGIN_US;

    /* 3. wait for e16: drain the pause FIFO while far, tight poll at the
     * end. One tight iteration (~5-6 clk_sys) is ~1 tick at ÷5 but ~3 ticks
     * at ÷2, so the enable lands within ~1 tick (0.2/fc) of e16 at 25 fc and
     * within ~3 ticks (0.6/fc, ~44 ns) at 10 fc, always at or after it
     * (inside the +0.4 us PICC FDT tolerance; hardware-timed start is the
     * next step if T3 shows the jitter matters). */
    while ((int16_t)(uint16_t)(e16 - tb_now()) > TIGHT_SPIN_TICKS) {
        drain_pauses();
        if (now_us() - t0 > limit_us) {
            tx_rearm();
            restore_interrupts(irq);
            return RF_TIMEOUT;   /* time base not running */
        }
    }
    for (uint32_t k = 0; k < TIGHT_SPIN_MAX; k++) {
        if ((int16_t)(uint16_t)(e16 - tb_now()) <= 0) {
            break;
        }
    }
    hw_set_bits(&pio->ctrl, (1u << (PIO_CTRL_SM_ENABLE_LSB + TX_SM)) |
                            (1u << (PIO_CTRL_CLKDIV_RESTART_LSB + TX_SM)));

    /* Unwrapped ticks since e16 (polled far more often than every 2^16). */
    uint16_t prev = e16;
    uint32_t el = 0;
    const uint32_t end_el = RF_TAG_TX_LEAD_TICKS + nhalves * RF_TAG_HALF_TICKS + END_MARGIN_TICKS;

    /* 4. feed the rest */
    while (i < nwords) {
        if (!(pio->fstat & TXFULL_BIT)) {
            pio->txf[TX_SM] = (i == last) ? (words[i] & last_mask) : words[i];
            i++;
            continue;
        }
        drain_pauses();
        const uint16_t cur = tb_now();
        el += (uint16_t)(cur - prev);
        prev = cur;
        if (now_us() - t0 > limit_us) {
            st = RF_TIMEOUT;
            break;
        }
    }

    /* 5. completion. Normally time-based: all real halves out (the EOF
     * halves are load-off) and the FIFO empty, so the SM holds the last
     * word in its OSR (its masked tail symbols are not waited for). If the FIFO
     * ran dry while words were still being fed (TXSTALL already set: the
     * frame was stretched), wait for the true end instead: FIFO empty and
     * the SM stalled again at the OUT after the last word. */
    const bool underrun = (pio->fdebug & TXSTALL_BIT) != 0u;
    if (underrun) {
        pio->fdebug = TXSTALL_BIT;
        st = RF_TIMEOUT;
    }
    while (st == RF_OK || underrun) {
        const uint16_t cur = tb_now();
        el += (uint16_t)(cur - prev);
        prev = cur;
        const bool empty = (pio->fstat & TXEMPTY_BIT) != 0u;
        if (underrun ? (empty && (pio->fdebug & TXSTALL_BIT)) : (empty && el >= end_el)) {
            break;
        }
        drain_pauses();
        if (now_us() - t0 > limit_us) {
            st = RF_TIMEOUT;
            break;
        }
    }

    hw_clear_bits(&pio->ctrl, 1u << (PIO_CTRL_SM_ENABLE_LSB + TX_SM));
    tx_rearm();   /* forces load off, ready for the next frame */
    drain_pauses();
    restore_interrupts(irq);
    return st;
}

/* ======================================================================
 * FeliCa tag TX on PIO1 SM2 (docs/m2c-felica-design.md §7.2, rf_tag.h).
 * Separate helpers and a separate copy of the rf_tag_tx_at() sequence, so
 * the 14A functions above (rf_tag_tx_at() in particular, whose m0sim budget
 * proof must keep holding) are untouched. The re-arm reuses the 14A
 * encodings (`set pins|pindirs, 0`, `mov osr, null`, `out null, 32`): SM2's
 * SET pins = its OUT pin = the MOD pin, so `set ..., 0` forces load off.
 * ====================================================================== */
#define FEL_SM RF_TAG_FELICA_TX_SM
#define FEL_TXFULL_BIT  (1u << (PIO_FSTAT_TXFULL_LSB + FEL_SM))
#define FEL_TXEMPTY_BIT (1u << (PIO_FSTAT_TXEMPTY_LSB + FEL_SM))
#define FEL_TXSTALL_BIT (1u << (PIO_FDEBUG_TXSTALL_LSB + FEL_SM))

_Static_assert(FEL_SM != TX_SM && FEL_SM != RX_SM && FEL_SM != 3u,
               "FeliCa TX needs its own PIO1 SM (SM3 = LEDs)");
_Static_assert(RF_TX_FELICA_CLKDIV == (uint32_t)RF_SYS_PER_FC && RF_TX_FELICA_CLKDIV <= 0xFFFFu,
               "FeliCa TX SM: 1 cycle per 1/fc (16-bit integer divider)");
_Static_assert(RF_TAG_FELICA_HALF_TICKS == RF_TX_FELICA_HALF_CYCLES * RF_TAG_TICKS_PER_FC &&
                   RF_TAG_FELICA_HALF_TICKS == 160u,
               "FeliCa half-bit = 32/fc = 160 ticks");
_Static_assert(RF_TAG_FELICA_LEAD_TICKS == RF_TX_FELICA_LEAD_CYCLES * RF_TAG_TICKS_PER_FC,
               "RF_TAG_FELICA_LEAD_TICKS = LEAD_CYCLES (1/fc) * 5 ticks");

static bool     s_fel_ready;
#if RF2040_APP
static uint32_t s_fel_ticks = RF_TAG_FELICA_HALF_TICKS;

void __time_critical_func(rf_tag_felica_rate)(bool fast)
{
    if (!s_fel_ready) return;
    /* SM2 emits one half per 32 instructions. CLKDIV is 16.8 fixed
     * point left-aligned: r25 needs 12.5, r10 needs 5 for 424. */
    TAG_PIO->sm[FEL_SM].clkdiv = (uint32_t)RF_TX_FELICA_CLKDIV << (fast ? 15u : 16u);
    s_fel_ticks = RF_TAG_FELICA_HALF_TICKS >> (fast ? 1u : 0u);
}
#else
#define s_fel_ticks RF_TAG_FELICA_HALF_TICKS
#endif
static uint32_t s_fel_jmp;    /* jmp rf_tx_felica start */
/* PIO1 offset of rf_tx_felica once loaded (rf_tag_sm2_preload() or the first rf_tag_felica_init()),
 * -1 before: the program is added once and never removed, so a re-claim after
 * rf_tag_sm2_release() reuses it (docs/m3-design.md §3.6, no PIO instruction-memory growth). */
static int      s_fel_off = -1;

/* SM2: stopped, FIFO empty, flags clear, load off, PC = start, OSR empty. */
TAG_INLINE void fel_rearm(void)
{
    PIO pio = TAG_PIO;
    hw_clear_bits(&pio->ctrl, 1u << (PIO_CTRL_SM_ENABLE_LSB + FEL_SM));
    pio_sm_clear_fifos(pio, FEL_SM);
    hw_set_bits(&pio->ctrl, 1u << (PIO_CTRL_SM_RESTART_LSB + FEL_SM));
    pio_sm_exec(pio, FEL_SM, s_tx_off_ins);
    pio_sm_exec(pio, FEL_SM, s_tx_mov_osr);
    pio_sm_exec(pio, FEL_SM, s_tx_out32);
    pio_sm_exec(pio, FEL_SM, s_fel_jmp);
    pio->fdebug = FDEBUG_SM(FEL_SM);   /* write-1-to-clear */
}

bool rf_tag_felica_init(void)
{
    if (s_fel_ready) {
        return true;
    }
    if (!s_ready) {
        return false;   /* rf_tag_init() first (encodings, MOD pin, time base) */
    }
    PIO pio = TAG_PIO;
    const bool oe_mode = (RF_MODULATE_HIZ_OFF != 0);
    rf_tag_pins_t d;
    if (!rf_tag_pins_derive(&rf_board, &d) || pio_sm_is_claimed(pio, FEL_SM)) {
        return false;
    }
    const int off = (s_fel_off >= 0) ? s_fel_off : rf_tx_felica_add(pio, oe_mode);
    if (off < 0) {
        return false;
    }
    s_fel_off = off;
    pio_sm_claim(pio, FEL_SM);
    if (!rf_tx_felica_program_init(pio, FEL_SM, (uint)off, (uint)d.mod_pin, oe_mode,
                                   RF_TX_FELICA_CLKDIV)) {
        return false;
    }
    s_fel_jmp = pio_encode_jmp((uint)off);
    fel_rearm();
#if RF2040_APP
    s_fel_ticks = RF_TAG_FELICA_HALF_TICKS;
#endif
    s_fel_ready = true;
    return true;
}

rf_status_t __time_critical_func(rf_tag_tx_felica_at)(uint16_t start16, const uint32_t *words,
                                                     uint32_t nhalves)
{
    if (!s_fel_ready || words == NULL || nhalves == 0u || nhalves > MAX_HALVES) {
        return RF_PARAM;
    }
    PIO pio = TAG_PIO;
    const uint32_t nwords = (nhalves + 31u) >> 5;
    const uint32_t last = nwords - 1u;
    /* Unused tail bits of the last word are queued as 0 (load off). */
    const uint32_t last_mask = (nhalves & 31u) ? ((1u << (nhalves & 31u)) - 1u) : 0xFFFFFFFFu;
    const uint32_t irq = save_and_disable_interrupts();
    const uint32_t t0 = now_us();
    rf_status_t st = RF_OK;

    /* 1. preload (SM2 is re-armed: stopped, FIFO empty, OSR empty) */
    uint32_t i = 0;
    for (; i < nwords && i < TX_FIFO_DEPTH; i++) {
        pio->txf[FEL_SM] = (i == last) ? (words[i] & last_mask) : words[i];
    }

    /* 2. late check against the enable instant e16 */
    const uint16_t e16 = (uint16_t)(start16 - (uint16_t)RF_TAG_FELICA_LEAD_TICKS);
    const int32_t ahead = (int16_t)(uint16_t)(e16 - tb_now());
    if (ahead < -1) {
        fel_rearm();
        restore_interrupts(irq);
        return RF_TIMEOUT;
    }
    /* Bound for every wait below (as rf_tag_tx_at(): ticks / 64 >= us, 5 us
     * per half is > 2x the 32/fc = 2.36 us FeliCa half). */
    const uint32_t limit_us = ((uint32_t)(ahead > 0 ? ahead : 0) >> 6) + nhalves * 5u + TX_MARGIN_US;

    /* 3. wait for e16: drain the pause FIFO while far, tight poll at the end */
    while ((int16_t)(uint16_t)(e16 - tb_now()) > TIGHT_SPIN_TICKS) {
        drain_pauses();
        if (now_us() - t0 > limit_us) {
            fel_rearm();
            restore_interrupts(irq);
            return RF_TIMEOUT;   /* time base not running */
        }
    }
    for (uint32_t k = 0; k < TIGHT_SPIN_MAX; k++) {
        if ((int16_t)(uint16_t)(e16 - tb_now()) <= 0) {
            break;
        }
    }
    hw_set_bits(&pio->ctrl, (1u << (PIO_CTRL_SM_ENABLE_LSB + FEL_SM)) |
                            (1u << (PIO_CTRL_CLKDIV_RESTART_LSB + FEL_SM)));

    uint16_t prev = e16;
    uint32_t el = 0;
    const uint32_t end_el = RF_TAG_FELICA_LEAD_TICKS + nhalves * s_fel_ticks +
                            END_MARGIN_TICKS;

    /* 4. feed the rest */
    while (i < nwords) {
        if (!(pio->fstat & FEL_TXFULL_BIT)) {
            pio->txf[FEL_SM] = (i == last) ? (words[i] & last_mask) : words[i];
            i++;
            continue;
        }
        drain_pauses();
        const uint16_t cur = tb_now();
        el += (uint16_t)(cur - prev);
        prev = cur;
        if (now_us() - t0 > limit_us) {
            st = RF_TIMEOUT;
            break;
        }
    }

    /* 5. completion: time-based (all real halves out, FIFO empty); after an
     * underrun (TXSTALL while words were still being fed: the frame was
     * stretched) wait for the SM's stall after the last word instead. */
    const bool underrun = (pio->fdebug & FEL_TXSTALL_BIT) != 0u;
    if (underrun) {
        pio->fdebug = FEL_TXSTALL_BIT;
        st = RF_TIMEOUT;
    }
    while (st == RF_OK || underrun) {
        const uint16_t cur = tb_now();
        el += (uint16_t)(cur - prev);
        prev = cur;
        const bool empty = (pio->fstat & FEL_TXEMPTY_BIT) != 0u;
        if (underrun ? (empty && (pio->fdebug & FEL_TXSTALL_BIT)) : (empty && el >= end_el)) {
            break;
        }
        drain_pauses();
        if (now_us() - t0 > limit_us) {
            st = RF_TIMEOUT;
            break;
        }
    }

    hw_clear_bits(&pio->ctrl, 1u << (PIO_CTRL_SM_ENABLE_LSB + FEL_SM));
    fel_rearm();   /* forces load off, ready for the next frame */
    drain_pauses();
    restore_interrupts(irq);
    return st;
}

/* ======================================================================
 * ISO 14443B tag (docs/m2c-iso14b-design.md §6.2, §7.2, rf_tag.h):
 *   - chip TX on PIO1 SM2 (rf_tx_chip, 8/fc chips), the SM FeliCa would
 *     use: one personality per image, the SM2 claim decides;
 *   - env RX on PIO0 SM2: a second instance of the rf_rx_env program that
 *     rf_capture_init() loaded for the FeliCa reader (PIO0 SM1), on the
 *     tag-RX pin at one SM cycle per tag tick;
 *   - a session start without the pause meter.
 * Separate helpers and a separate copy of the TX sequence: the 14A and
 * FeliCa functions above are untouched (their m0sim proofs keep holding).
 * ====================================================================== */
#define CHIP_SM RF_TAG_CHIP_TX_SM
#define CHIP_TXFULL_BIT  (1u << (PIO_FSTAT_TXFULL_LSB + CHIP_SM))
#define CHIP_TXEMPTY_BIT (1u << (PIO_FSTAT_TXEMPTY_LSB + CHIP_SM))
#define CHIP_TXSTALL_BIT (1u << (PIO_FDEBUG_TXSTALL_LSB + CHIP_SM))
#define MAX_CHIPS    65535u      /* keeps every bound below in 32 bits */

#define ENV_PIO pio0
#define ENV_SM  RF_TAG_ENV_SM
#define ENV_RXEMPTY_BIT (1u << (PIO_FSTAT_RXEMPTY_LSB + ENV_SM))
#define ENV_RXSTALL_BIT (1u << (PIO_FDEBUG_RXSTALL_LSB + ENV_SM))

_Static_assert(CHIP_SM == FEL_SM, "chip TX and FeliCa TX share PIO1 SM2 (one personality at a time)");
_Static_assert(CHIP_SM != TX_SM && CHIP_SM != RX_SM && CHIP_SM != 3u,
               "chip TX needs its own PIO1 SM (SM3 = LEDs)");
_Static_assert(RF_TX_CHIP_CLKDIV == (uint32_t)RF_SYS_PER_FC && RF_TX_CHIP_CLKDIV <= 0xFFFFu,
               "chip TX SM: 1 cycle per 1/fc (16-bit integer divider)");
_Static_assert(RF_TAG_CHIP_TICKS == RF_TX_CHIP_CYCLES * RF_TAG_TICKS_PER_FC && RF_TAG_CHIP_TICKS == 40u,
               "chip = 8/fc = 40 ticks");
_Static_assert(RF_TAG_CHIP_LEAD_TICKS == RF_TX_CHIP_LEAD_CYCLES * RF_TAG_TICKS_PER_FC,
               "RF_TAG_CHIP_LEAD_TICKS = LEAD_CYCLES (1/fc) * 5 ticks");
_Static_assert(MAX_CHIPS * RF_TAG_CHIP_TICKS + RF_TAG_CHIP_LEAD_TICKS + END_MARGIN_TICKS < 0x80000000u,
               "end_el fits");
/* limit_us: 1 us per chip is > 1.6x the 8/fc = 0.59 us chip. */
_Static_assert(RF_TAG_CHIP_TICKS * 1000u <= RF_SYSCLK_KHZ_NOMINAL / RF_TAG_TIMEBASE_DIV,
               "rf_tag_tx_chip_at(): 1 us per chip covers a chip");
/* ISO 15693 (docs/m2c-iso15693-design.md §7.2): the same program at
 * RF_TX_CHIP16_CLKDIV, 80-tick chips; limit_us adds nchips / 4: 1.25 us per
 * chip covers the 16/fc = 1.18 us chip (4 * 80 * 1000 <= 5 * 67800). */
_Static_assert(RF_TAG_CHIP16_TICKS == RF_TX_CHIP_CYCLES * RF_TX_CHIP16_CLKDIV / RF_SYS_PER_TAG_TICK &&
                   RF_TAG_CHIP16_TICKS == 80u && RF_TAG_CHIP16_TICKS == 2u * RF_TAG_CHIP_TICKS,
               "15693 chip = 8 SM cycles at RF_TX_CHIP16_CLKDIV = 16/fc = 80 ticks");
_Static_assert(MAX_CHIPS * RF_TAG_CHIP16_TICKS + RF_TAG_CHIP_LEAD_TICKS + END_MARGIN_TICKS < 0x80000000u,
               "end_el fits (16/fc chips)");
_Static_assert(4u * RF_TAG_CHIP16_TICKS * 1000u <= 5u * (RF_SYSCLK_KHZ_NOMINAL / RF_TAG_TIMEBASE_DIV),
               "rf_tag_tx_chip16_at(): 1.25 us per chip covers a 16/fc chip");
_Static_assert(RF_TX_CHIP16_CLKDIV <= (PIO_SM0_CLKDIV_INT_BITS >> PIO_SM0_CLKDIV_INT_LSB),
               "RF_TX_CHIP16_CLKDIV fits SMx_CLKDIV.INT");
_Static_assert(RF_TAG_ENV_CLKDIV == RF_TAG_TIMEBASE_DIV,
               "env meter SM cycle = time-base count = 1 tag tick");
_Static_assert(RF_TAG_ENV_CLKDIV >= 1u && RF_TAG_ENV_CLKDIV <= 0xFFFFu, "16-bit integer divider");
_Static_assert(ENV_SM == 2u, "PIO0: SM0 period meter, SM1 reader env meter (capture.c), SM2 tag env meter");

static bool     s_chip_ready;
static uint32_t s_chip_jmp;   /* jmp rf_tx_chip start */
static uint32_t s_chip_nfc;   /* chip length fixed by rf_tag_chip_init_ex(): 0 = none, 8, 16 */
static int      s_chip_off = -1;   /* PIO1 offset of rf_tx_chip once loaded, -1 before (as s_fel_off) */
static bool     s_env_ready;
static uint32_t s_env_pull;   /* pull block */
static uint32_t s_env_mov_x;  /* mov x, osr */
static uint32_t s_env_jmp;    /* jmp idle (PIO0 offset of rf_rx_env) */

/* SM2: stopped, FIFO empty, flags clear, load off, PC = start, OSR empty
 * (fel_rearm with the chip program's jmp). */
TAG_INLINE void chip_rearm(void)
{
    PIO pio = TAG_PIO;
    hw_clear_bits(&pio->ctrl, 1u << (PIO_CTRL_SM_ENABLE_LSB + CHIP_SM));
    pio_sm_clear_fifos(pio, CHIP_SM);
    hw_set_bits(&pio->ctrl, 1u << (PIO_CTRL_SM_RESTART_LSB + CHIP_SM));
    pio_sm_exec(pio, CHIP_SM, s_tx_off_ins);
    pio_sm_exec(pio, CHIP_SM, s_tx_mov_osr);
    pio_sm_exec(pio, CHIP_SM, s_tx_out32);
    pio_sm_exec(pio, CHIP_SM, s_chip_jmp);
    pio->fdebug = FDEBUG_SM(CHIP_SM);   /* write-1-to-clear */
}

bool rf_tag_chip_init(void)
{
    if (s_chip_ready) {
        return true;
    }
    if (!s_ready) {
        return false;   /* rf_tag_init() first (encodings, MOD pin, time base) */
    }
    PIO pio = TAG_PIO;
    const bool oe_mode = (RF_MODULATE_HIZ_OFF != 0);
    rf_tag_pins_t d;
    /* SM2 claimed (by rf_tag_felica_init(): one SM2 owner at a time, until
     * rf_tag_sm2_release()) -> false before anything is loaded. */
    if (!rf_tag_pins_derive(&rf_board, &d) || pio_sm_is_claimed(pio, CHIP_SM)) {
        return false;
    }
    const int off = (s_chip_off >= 0) ? s_chip_off : rf_tx_chip_add(pio, oe_mode);
    if (off < 0) {
        return false;
    }
    s_chip_off = off;
    pio_sm_claim(pio, CHIP_SM);
    if (!rf_tx_chip_program_init(pio, CHIP_SM, (uint)off, (uint)d.mod_pin, oe_mode,
                                 RF_TX_CHIP_CLKDIV)) {
        return false;
    }
    s_chip_jmp = pio_encode_jmp((uint)off);
    chip_rearm();
    s_chip_ready = true;
    return true;
}

void __time_critical_func(rf_tag_chip_session_start)(void)
{
    if (!s_chip_ready) {
        return;
    }
    PIO pio = TAG_PIO;
    const uint32_t irq = save_and_disable_interrupts();

    /* Pause SM and both TX SMs stopped and re-armed (load off at the PIO),
     * MOD -> PIO1. The pause SM is NOT restarted. */
    hw_clear_bits(&pio->ctrl, (1u << (PIO_CTRL_SM_ENABLE_LSB + RX_SM)) |
                              (1u << (PIO_CTRL_SM_ENABLE_LSB + TX_SM)) |
                              (1u << (PIO_CTRL_SM_ENABLE_LSB + CHIP_SM)));
    pwm_hw->slice[TB].csr = 0u;   /* disabled, free-running, no invert */
    tx_rearm();
    chip_rearm();
    mod_to_pio();

    /* Time base: ÷RF_TAG_TIMEBASE_DIV, TOP 0xFFFF, counter 0, running. */
    pwm_hw->slice[TB].div = RF_TAG_TIMEBASE_DIV << PWM_CH0_DIV_INT_LSB;
    pwm_hw->slice[TB].top = 0xFFFFu;
    pwm_hw->slice[TB].ctr = 0u;
    s_skipped = 0;
    pwm_hw->slice[TB].csr = PWM_CH0_CSR_EN_BITS;

    restore_interrupts(irq);
}

rf_status_t __time_critical_func(rf_tag_tx_chip_at)(uint16_t start16, const uint32_t *words,
                                                   uint32_t nchips)
{
    if (!s_chip_ready || words == NULL || nchips == 0u || nchips > MAX_CHIPS) {
        return RF_PARAM;
    }
    PIO pio = TAG_PIO;
    const uint32_t nwords = (nchips + 31u) >> 5;
    const uint32_t last = nwords - 1u;
    /* Unused tail bits of the last word are queued as 0 (load off). */
    const uint32_t last_mask = (nchips & 31u) ? ((1u << (nchips & 31u)) - 1u) : 0xFFFFFFFFu;
    const uint32_t irq = save_and_disable_interrupts();
    const uint32_t t0 = now_us();
    rf_status_t st = RF_OK;

    /* 1. preload (SM2 is re-armed: stopped, FIFO empty, OSR empty) */
    uint32_t i = 0;
    for (; i < nwords && i < TX_FIFO_DEPTH; i++) {
        pio->txf[CHIP_SM] = (i == last) ? (words[i] & last_mask) : words[i];
    }

    /* 2. late check against the enable instant e16 */
    const uint16_t e16 = (uint16_t)(start16 - (uint16_t)RF_TAG_CHIP_LEAD_TICKS);
    const int32_t ahead = (int16_t)(uint16_t)(e16 - tb_now());
    if (ahead < -1) {
        chip_rearm();
        restore_interrupts(irq);
        return RF_TIMEOUT;
    }
    /* Bound for every wait below (as rf_tag_tx_at(): ticks / 64 >= us; 1 us
     * per chip is > 1.6x the 8/fc = 0.59 us chip). */
    const uint32_t limit_us = ((uint32_t)(ahead > 0 ? ahead : 0) >> 6) + nchips + TX_MARGIN_US;

    /* 3. wait for e16 (no pause FIFO to drain: the pause SM does not run in
     * 14B mode), tight poll at the end */
    while ((int16_t)(uint16_t)(e16 - tb_now()) > TIGHT_SPIN_TICKS) {
        if (now_us() - t0 > limit_us) {
            chip_rearm();
            restore_interrupts(irq);
            return RF_TIMEOUT;   /* time base not running */
        }
    }
    for (uint32_t k = 0; k < TIGHT_SPIN_MAX; k++) {
        if ((int16_t)(uint16_t)(e16 - tb_now()) <= 0) {
            break;
        }
    }
    hw_set_bits(&pio->ctrl, (1u << (PIO_CTRL_SM_ENABLE_LSB + CHIP_SM)) |
                            (1u << (PIO_CTRL_CLKDIV_RESTART_LSB + CHIP_SM)));

    uint16_t prev = e16;
    uint32_t el = 0;
    const uint32_t end_el = RF_TAG_CHIP_LEAD_TICKS + nchips * RF_TAG_CHIP_TICKS + END_MARGIN_TICKS;

    /* 4. feed the rest */
    while (i < nwords) {
        if (!(pio->fstat & CHIP_TXFULL_BIT)) {
            pio->txf[CHIP_SM] = (i == last) ? (words[i] & last_mask) : words[i];
            i++;
            continue;
        }
        const uint16_t cur = tb_now();
        el += (uint16_t)(cur - prev);
        prev = cur;
        if (now_us() - t0 > limit_us) {
            st = RF_TIMEOUT;
            break;
        }
    }

    /* 5. completion: time-based (all real chips out, FIFO empty); after an
     * underrun (TXSTALL while words were still being fed: the frame was
     * stretched) wait for the SM's stall after the last word instead. */
    const bool underrun = (pio->fdebug & CHIP_TXSTALL_BIT) != 0u;
    if (underrun) {
        pio->fdebug = CHIP_TXSTALL_BIT;
        st = RF_TIMEOUT;
    }
    while (st == RF_OK || underrun) {
        const uint16_t cur = tb_now();
        el += (uint16_t)(cur - prev);
        prev = cur;
        const bool empty = (pio->fstat & CHIP_TXEMPTY_BIT) != 0u;
        if (underrun ? (empty && (pio->fdebug & CHIP_TXSTALL_BIT)) : (empty && el >= end_el)) {
            break;
        }
        if (now_us() - t0 > limit_us) {
            st = RF_TIMEOUT;
            break;
        }
    }

    hw_clear_bits(&pio->ctrl, 1u << (PIO_CTRL_SM_ENABLE_LSB + CHIP_SM));
    chip_rearm();   /* forces load off, ready for the next frame */
    restore_interrupts(irq);
    return st;
}

/* ---------------- ISO 15693 chip TX: 16/fc chips (docs/m2c-iso15693-design.md §7.2, C7) ----------------
 * rf_tag_chip_init_ex() sets the chip length once per image; 16/fc = the same
 * rf_tx_chip program on SM2 at RF_TX_CHIP16_CLKDIV. rf_tag_tx_chip16_at() is a
 * SOURCE COPY of rf_tag_tx_chip_at() above (80-tick chips, limit_us + nchips / 4,
 * the s_chip_nfc check): the contract's always_inline template changed three
 * compare operand orders in rf_tag_tx_chip_at()'s code ([D-S3.1], §15 S3), so
 * the 14B function text and code stay as they were. Keep the two in step. */

bool rf_tag_chip_init_ex(uint32_t chip_nfc)
{
    if (chip_nfc != 8u && chip_nfc != 16u) {
        return false;
    }
    /* One chip length per claim: the first successful init fixes it (a direct
     * rf_tag_chip_init() fixed 8/fc chips) [O-S3.1]; rf_tag_sm2_release() clears
     * it (s_chip_nfc = 0, s_chip_ready = false), so the next call is a fresh
     * claim (docs/m3-design.md §3.6, O-7; supersedes the 15693 contract's
     * "one chip length per image"). */
    const uint32_t cur = (s_chip_nfc != 0u) ? s_chip_nfc : (s_chip_ready ? 8u : 0u);
    if (cur != 0u) {
        return cur == chip_nfc;
    }
    if (!rf_tag_chip_init()) {
        return false;
    }
    if (chip_nfc == 16u) {
        /* SM2 is disabled and re-armed (rf_tag_chip_init()'s chip_rearm()):
         * the doubled divider (integer, fraction 0). A CLKDIV write changes
         * no SM state, so no second re-arm; every enable restarts the
         * divider (CLKDIV_RESTART) [O-S3.2]. */
        PIO pio = TAG_PIO;
        pio->sm[CHIP_SM].clkdiv = RF_TX_CHIP16_CLKDIV << PIO_SM0_CLKDIV_INT_LSB;
    }
    s_chip_nfc = chip_nfc;
    return true;
}

rf_status_t __time_critical_func(rf_tag_tx_chip16_at)(uint16_t start16, const uint32_t *words,
                                                     uint32_t nchips)
{
    if (s_chip_nfc != 16u || words == NULL || nchips == 0u || nchips > MAX_CHIPS) {
        return RF_PARAM;
    }
    PIO pio = TAG_PIO;
    const uint32_t nwords = (nchips + 31u) >> 5;
    const uint32_t last = nwords - 1u;
    /* Unused tail bits of the last word are queued as 0 (load off). */
    const uint32_t last_mask = (nchips & 31u) ? ((1u << (nchips & 31u)) - 1u) : 0xFFFFFFFFu;
    const uint32_t irq = save_and_disable_interrupts();
    const uint32_t t0 = now_us();
    rf_status_t st = RF_OK;

    /* 1. preload (SM2 is re-armed: stopped, FIFO empty, OSR empty) */
    uint32_t i = 0;
    for (; i < nwords && i < TX_FIFO_DEPTH; i++) {
        pio->txf[CHIP_SM] = (i == last) ? (words[i] & last_mask) : words[i];
    }

    /* 2. late check against the enable instant e16 */
    const uint16_t e16 = (uint16_t)(start16 - (uint16_t)RF_TAG_CHIP_LEAD_TICKS);
    const int32_t ahead = (int16_t)(uint16_t)(e16 - tb_now());
    if (ahead < -1) {
        chip_rearm();
        restore_interrupts(irq);
        return RF_TIMEOUT;
    }
    /* Bound for every wait below (as rf_tag_tx_at(): ticks / 64 >= us; 1.25
     * us per chip is > 1.05x the 16/fc = 1.18 us chip; 52.85 ms at the 15693
     * cap of 41794 chips). */
    const uint32_t limit_us = ((uint32_t)(ahead > 0 ? ahead : 0) >> 6) + nchips + nchips / 4u + TX_MARGIN_US;

    /* 3. wait for e16 (no pause FIFO to drain: the pause SM does not run in
     * 14B / 15693 mode), tight poll at the end */
    while ((int16_t)(uint16_t)(e16 - tb_now()) > TIGHT_SPIN_TICKS) {
        if (now_us() - t0 > limit_us) {
            chip_rearm();
            restore_interrupts(irq);
            return RF_TIMEOUT;   /* time base not running */
        }
    }
    for (uint32_t k = 0; k < TIGHT_SPIN_MAX; k++) {
        if ((int16_t)(uint16_t)(e16 - tb_now()) <= 0) {
            break;
        }
    }
    hw_set_bits(&pio->ctrl, (1u << (PIO_CTRL_SM_ENABLE_LSB + CHIP_SM)) |
                            (1u << (PIO_CTRL_CLKDIV_RESTART_LSB + CHIP_SM)));

    uint16_t prev = e16;
    uint32_t el = 0;
    const uint32_t end_el = RF_TAG_CHIP_LEAD_TICKS + nchips * RF_TAG_CHIP16_TICKS + END_MARGIN_TICKS;

    /* 4. feed the rest */
    while (i < nwords) {
        if (!(pio->fstat & CHIP_TXFULL_BIT)) {
            pio->txf[CHIP_SM] = (i == last) ? (words[i] & last_mask) : words[i];
            i++;
            continue;
        }
        const uint16_t cur = tb_now();
        el += (uint16_t)(cur - prev);
        prev = cur;
        if (now_us() - t0 > limit_us) {
            st = RF_TIMEOUT;
            break;
        }
    }

    /* 5. completion: time-based (all real chips out, FIFO empty); after an
     * underrun (TXSTALL while words were still being fed: the frame was
     * stretched) wait for the SM's stall after the last word instead. */
    const bool underrun = (pio->fdebug & CHIP_TXSTALL_BIT) != 0u;
    if (underrun) {
        pio->fdebug = CHIP_TXSTALL_BIT;
        st = RF_TIMEOUT;
    }
    while (st == RF_OK || underrun) {
        const uint16_t cur = tb_now();
        el += (uint16_t)(cur - prev);
        prev = cur;
        const bool empty = (pio->fstat & CHIP_TXEMPTY_BIT) != 0u;
        if (underrun ? (empty && (pio->fdebug & CHIP_TXSTALL_BIT)) : (empty && el >= end_el)) {
            break;
        }
        if (now_us() - t0 > limit_us) {
            st = RF_TIMEOUT;
            break;
        }
    }

    hw_clear_bits(&pio->ctrl, 1u << (PIO_CTRL_SM_ENABLE_LSB + CHIP_SM));
    chip_rearm();   /* forces load off, ready for the next frame */
    restore_interrupts(irq);
    return st;
}

/* ---------------- 14B tag env RX (PIO0 SM2) ---------------- */

bool rf_tag_env_rx_init(void)
{
    if (s_env_ready) {
        return true;
    }
    if (!s_ready) {
        return false;   /* rf_tag_init() first (board pins, time base) */
    }
    const int off = rf_capture_env_offset();
    if (off < 0 || pio_sm_is_claimed(ENV_PIO, ENV_SM)) {
        return false;   /* rf_capture_init() first / SM2 taken */
    }
    /* The tag-RX pin, from the state rf_tag_init() cached from rf_board. */
    const uint pin = 31u - (uint)s_hw.pe_sh;
    pio_sm_claim(ENV_PIO, ENV_SM);
    if (!rf_rx_env_program_init_nopad(ENV_PIO, ENV_SM, (uint)off, pin, RF_TAG_ENV_CLKDIV)) {
        return false;
    }
    s_env_pull = pio_encode_pull(false, true);
    s_env_mov_x = pio_encode_mov(pio_x, pio_osr);
    s_env_jmp = pio_encode_jmp((uint)off + rf_rx_env_offset_idle);
    s_env_ready = true;
    return true;
}

/* Counter read and SM enable as two back-to-back instructions (fixed order,
 * no compiler scheduling in between): the RF_TAG_ENV_TB_OFFSET derivation
 * (rf_tag.h) counts from THIS sequence. M0+: ldr (APB, 2 + 2 wait states)
 * then str (AHB-Lite PIO, 2). */
TAG_INLINE uint32_t env_read_enable(io_rw_32 *ctr, io_rw_32 *set, uint32_t en)
{
    uint32_t c;
    __asm__ volatile(".syntax unified\n\t"
                     "ldr %[c], [%[ctr]]\n\t"
                     "str %[en], [%[set]]"
                     : [c] "=&l"(c)
                     : [ctr] "l"(ctr), [set] "l"(set), [en] "l"(en)
                     : "memory");
    return c;
}

uint16_t __time_critical_func(rf_tag_env_rx_start)(uint32_t gap_ticks)
{
    if (!s_env_ready) {
        return 0u;
    }
    PIO pio = ENV_PIO;
    const uint32_t g = rf_rx_env_gap_counts(gap_ticks);   /* constant divisor: shifts only */
    io_rw_32 *const ctr = &pwm_hw->slice[TB].ctr;
    io_rw_32 *const ctrl_set = hw_set_alias(&pio->ctrl);
    const uint32_t en = (1u << (PIO_CTRL_SM_ENABLE_LSB + ENV_SM)) |
                        (1u << (PIO_CTRL_CLKDIV_RESTART_LSB + ENV_SM));
    const uint32_t irq = save_and_disable_interrupts();

    /* Re-arm (rf_capture_env_start's sequence, §15 D-S3-3 of the FeliCa
     * contract): stopped, restarted; the joined RX FIFO leaves the TX FIFO
     * without storage, so SHIFTCTRL is written once without FJOIN_RX (flushes
     * both FIFOs), X0 and g are put and pulled (X = RF_RX_ENV_X0, OSR = g),
     * SHIFTCTRL is restored (joined, flushed again), PC = idle. */
    hw_clear_bits(&pio->ctrl, 1u << (PIO_CTRL_SM_ENABLE_LSB + ENV_SM));
    hw_set_bits(&pio->ctrl, 1u << (PIO_CTRL_SM_RESTART_LSB + ENV_SM));
    const uint32_t sc = pio->sm[ENV_SM].shiftctrl;
    pio->sm[ENV_SM].shiftctrl = sc & ~PIO_SM0_SHIFTCTRL_FJOIN_RX_BITS;
    pio->txf[ENV_SM] = RF_RX_ENV_X0;
    pio->txf[ENV_SM] = g;
    pio_sm_exec(pio, ENV_SM, s_env_pull);
    pio_sm_exec(pio, ENV_SM, s_env_mov_x);
    pio_sm_exec(pio, ENV_SM, s_env_pull);
    pio->sm[ENV_SM].shiftctrl = sc;
    pio_sm_exec(pio, ENV_SM, s_env_jmp);
    pio->fdebug = FDEBUG_SM(ENV_SM);   /* RXSTALL (overrun) cleared */

    /* Tick 0 = the first `idle` after this enable (CLKDIV_RESTART). */
    __compiler_memory_barrier();
    const uint32_t c = env_read_enable(ctr, ctrl_set, en);

    restore_interrupts(irq);
    return (uint16_t)(c + (uint32_t)RF_TAG_ENV_TB_OFFSET);
}

void __time_critical_func(rf_tag_env_rx_stop)(void)
{
    if (!s_env_ready) {
        return;
    }
    hw_clear_bits(&ENV_PIO->ctrl, 1u << (PIO_CTRL_SM_ENABLE_LSB + ENV_SM));
}

bool __time_critical_func(rf_tag_env_rx_pop)(uint32_t *word)
{
    if (word == NULL || (ENV_PIO->fstat & ENV_RXEMPTY_BIT)) {
        return false;
    }
    *word = ENV_PIO->rxf[ENV_SM];
    return true;
}

bool __time_critical_func(rf_tag_env_rx_overrun)(void)
{
    return (ENV_PIO->fdebug & ENV_RXSTALL_BIT) != 0u;
}

/* ======================================================================
 * SM2 release and re-claim (docs/m3-design.md §3.6, L2; flash only).
 * One runtime image switches tag personalities: PIO1 SM2 (FeliCa TX,
 * chip8 TX or chip16 TX) and PIO0 SM2 (tag env RX) are released here and
 * claimed again by the existing init functions. Both TX programs stay
 * loaded (rf_tag_sm2_preload(), or the first init's add, cached in
 * s_fel_off / s_chip_off). The SRAM functions above are not edited: their
 * ready-flag reads (s_fel_ready, s_chip_ready, s_chip_nfc, s_env_ready)
 * make a stale call after a release return RF_PARAM / do nothing.
 * ====================================================================== */

bool rf_tag_sm2_preload(void)
{
    if (!s_ready) {
        return false;   /* rf_tag_init() first */
    }
    PIO pio = TAG_PIO;
    const bool oe_mode = (RF_MODULATE_HIZ_OFF != 0);
    if (s_fel_off < 0) {
        const int off = rf_tx_felica_add(pio, oe_mode);
        if (off < 0) {
            return false;
        }
        s_fel_off = off;
    }
    if (s_chip_off < 0) {
        const int off = rf_tx_chip_add(pio, oe_mode);
        if (off < 0) {
            return false;
        }
        s_chip_off = off;
    }
    return true;
}

rf_tag_sm2_t rf_tag_sm2_owner(void)
{
    if (s_fel_ready) {
        return RF_TAG_SM2_FELICA;
    }
    if (s_chip_ready) {
        return s_chip_nfc == 16u ? RF_TAG_SM2_CHIP16 : RF_TAG_SM2_CHIP8;
    }
    return RF_TAG_SM2_NONE;
}

int rf_tag_sm2_offset(rf_tag_sm2_t which)
{
    return which == RF_TAG_SM2_FELICA ? s_fel_off
         : (which == RF_TAG_SM2_CHIP8 || which == RF_TAG_SM2_CHIP16) ? s_chip_off : -1;
}

void rf_tag_sm2_release(void)
{
    if (!s_fel_ready && !s_chip_ready) {
        return;
    }
    PIO pio = TAG_PIO;
    /* disabled and re-armed with the owner's program: load off at the PIO,
     * PC = its start, FIFO empty, flags clear */
    if (s_fel_ready) {
        fel_rearm();
    } else {
        chip_rearm();
    }
    pio_sm_unclaim(pio, FEL_SM);
    s_fel_ready = false;
    s_chip_ready = false;
    s_chip_nfc = 0u;
}

void rf_tag_env_rx_release(void)
{
    if (!s_env_ready) {
        return;
    }
    PIO pio = ENV_PIO;
    hw_clear_bits(&pio->ctrl, 1u << (PIO_CTRL_SM_ENABLE_LSB + ENV_SM));
    pio_sm_clear_fifos(pio, ENV_SM);
    pio->fdebug = FDEBUG_SM(ENV_SM);
    pio_sm_unclaim(pio, ENV_SM);
    s_env_ready = false;
}
